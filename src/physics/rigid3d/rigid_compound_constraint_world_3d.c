#include "physics/rigid3d/rigid_compound_queries_validated_3d.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"
#include "physics/rigid3d/rigid_compound_gravity_support_3d.h"
#include "physics/rigid3d/rigid_support_patch_3d.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct PreparedConstraint {
    size_t result_index;
    BallRigid3DConvexPreparedManifold prepared;
} PreparedConstraint;

/* Transaction-local workspace is owned by the step wrapper. Capacity growth
 * must not turn solver preparation/cache copies into a thread-stack limit. */
typedef struct CompoundStepWorkspace {
    BallRigid3DCompoundBody bodies[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
    BallRigid3DContactCache caches[BALL_RIGID3D_COMPOUND_MAX_MANIFOLDS_PER_PAIR];
    PreparedConstraint prepared[BALL_RIGID3D_COMPOUND_WORLD_MAX_CONSTRAINTS];
} CompoundStepWorkspace;

static bool config_valid(const BallRigid3DCompoundWorldConfig* config) {
    const double support_up_length = config == NULL ? 0.0 :
        ball_collision_geometry_vec3_length(config->support_up);
    return config != NULL && isfinite(support_up_length) &&
        fabs(support_up_length - 1.0) <= 1.0e-12 &&
        config->solve_passes >= 1 &&
        config->solve_passes <= 64 && isfinite(config->child_aabb_padding_m) &&
        config->child_aabb_padding_m >= 0.0 &&
        config->child_aabb_padding_m <= 1.0 &&
        isfinite(config->minimum_normal_alignment) &&
        config->minimum_normal_alignment >= -1.0 &&
        config->minimum_normal_alignment <= 1.0 &&
        isfinite(config->contact_anchor_scale) &&
        config->contact_anchor_scale > 0.0 &&
        isfinite(config->max_static_overlap_angular_delta_radps) &&
        config->max_static_overlap_angular_delta_radps >= 0.0 &&
        config->max_static_overlap_angular_delta_radps <= 1.0 &&
        isfinite(config->deep_overlap_threshold_m) &&
        config->deep_overlap_threshold_m > 0.0 &&
        config->deep_overlap_threshold_m <= 0.5 &&
        isfinite(config->deep_overlap_correction_fraction) &&
        config->deep_overlap_correction_fraction > 0.0 &&
        config->deep_overlap_correction_fraction <= 1.0 &&
        config->split_refresh_passes >= 0 &&
        config->split_refresh_passes <= 16 &&
        isfinite(config->split_correction_fraction) &&
        config->split_correction_fraction > 0.0 &&
        config->split_correction_fraction <= 1.0 &&
        isfinite(config->split_max_correction_m) &&
        config->split_max_correction_m > 0.0 &&
        config->split_max_correction_m <= 0.5 &&
        config->pair_solver.velocity_iterations == config->solve_passes &&
        ball_rigid3d_convex_manifold_solver_config_validate(&config->pair_solver);
}

BallRigid3DCompoundWorldConfig ball_rigid3d_compound_world_default_config(void) {
    BallRigid3DCompoundWorldConfig config = {
        .support_up = {0.0, 0.0, 1.0},
        .solve_passes = 16,
        .child_aabb_padding_m = 1.0e-8,
        .minimum_normal_alignment = 0.90,
        .contact_anchor_scale = 1.0,
        .orient_static_support_normal = true,
        .bound_static_support_to_contact_depth = false,
        .combine_body_materials = true,
        .finalize_static_overlap_velocity = true,
        .max_static_overlap_angular_delta_radps = 0.002,
        .deep_overlap_threshold_m = 0.25,
        .deep_overlap_correction_fraction = 1.0,
        .split_refresh_passes = 8,
        .split_correction_fraction = 0.80,
        .split_max_correction_m = 0.05,
        .pair_solver = ball_rigid3d_convex_manifold_solver_default_config()};
    config.pair_solver.velocity_iterations = config.solve_passes;
    config.pair_solver.enable_friction = true;
    config.pair_solver.friction_coefficient = 0.55;
    config.pair_solver.position_slop_m = 0.0005;
    /* Ordinary shallow and medium contacts use damped recovery. Only contacts
     * at the focused deep-overlap threshold use full recovery under the finite
     * half-meter validation guard. */
    config.pair_solver.position_correction_fraction = 0.06;
    config.pair_solver.max_position_correction_m = 0.5;
    config.pair_solver.enable_angular_position_correction = false;
    config.pair_solver.max_angular_position_correction_rad = 0.05;
    return config;
}

BallRigid3DCompoundWorldConfig
ball_rigid3d_compound_world_legacy_y_up_config(void) {
    BallRigid3DCompoundWorldConfig config =
        ball_rigid3d_compound_world_default_config();
    config.support_up = ball_collision_vec3(0.0, 1.0, 0.0);
    config.orient_static_support_normal = false;
    return config;
}

void ball_rigid3d_compound_constraint_world_init(
    BallRigid3DCompoundConstraintWorld* world) {
    if (world == NULL) return;
    memset(world, 0, sizeof(*world));
    world->last_result.failure_body_a_id = -1;
    world->last_result.failure_body_b_id = -1;
    for (size_t i = 0;
         i < BALL_RIGID3D_COMPOUND_MAX_MANIFOLDS_PER_PAIR; ++i)
        ball_rigid3d_contact_cache_init(&world->manifold_caches[i]);
}

bool ball_rigid3d_compound_constraint_world_add_body(
    BallRigid3DCompoundConstraintWorld* world, BallRigid3DCompoundBody* body) {
    if (world == NULL || body == NULL || world->frame_initialized ||
        world->body_count >= BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES ||
        !ball_rigid3d_compound_body_validate(body)) return false;
    size_t insertion = world->body_count;
    for (size_t i = 0; i < world->body_count; ++i) {
        if (world->bodies[i] == body || world->bodies[i]->body.id == body->body.id)
            return false;
        if (body->body.id < world->bodies[i]->body.id &&
            insertion == world->body_count) insertion = i;
    }
    for (size_t i = world->body_count; i > insertion; --i)
        world->bodies[i] = world->bodies[i - 1];
    world->bodies[insertion] = body;
    ++world->body_count;
    return true;
}

bool ball_rigid3d_compound_constraint_world_validate(
    const BallRigid3DCompoundConstraintWorld* world) {
    if (world == NULL || world->body_count > BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES)
        return false;
    for (size_t i = 0; i < world->body_count; ++i) {
        if (!ball_rigid3d_compound_body_validate(world->bodies[i]) ||
            (i > 0 && world->bodies[i - 1]->body.id >= world->bodies[i]->body.id))
            return false;
    }
    for (size_t i = 0;
         i < BALL_RIGID3D_COMPOUND_MAX_MANIFOLDS_PER_PAIR; ++i)
        if (!ball_rigid3d_contact_cache_validate(&world->manifold_caches[i]))
            return false;
    return true;
}

static BallRigid3DConvexManifoldSolverConfig pair_config(
    const BallRigid3DCompoundWorldConfig* world_config,
    const BallRigidBody3D* a, const BallRigidBody3D* b,
    const BallConvexSupportManifold3D* manifold) {
    BallRigid3DConvexManifoldSolverConfig config = world_config->pair_solver;
    double maximum_depth_m = 0.0;
    for (int i = 0; i < manifold->point_count; ++i)
        maximum_depth_m = fmax(
            maximum_depth_m, manifold->points[i].penetration_depth_m);
    if (maximum_depth_m >= world_config->deep_overlap_threshold_m)
        config.position_correction_fraction =
            world_config->deep_overlap_correction_fraction;
    config.contact_anchor_scale = world_config->contact_anchor_scale;
    if (world_config->combine_body_materials) {
        config.restitution = fmin(a->material.restitution, b->material.restitution);
        config.friction_coefficient = sqrt(
            fmax(0.0, a->material.friction * b->material.friction));
        config.enable_friction = config.friction_coefficient > 0.0;
    }
    return config;
}

static bool stabilize_cached_normal(
    const BallRigid3DContactCache* cache,
    const BallRigidBody3D* body_a, const BallRigidBody3D* body_b,
    BallConvexSupportManifold3D* manifold) {
    if (cache == NULL || manifold == NULL) return false;
    for (int i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS; ++i) {
        const BallRigid3DContactCachePair* pair = &cache->pairs[i];
        if (!pair->active) continue;
        const int low = body_a->id < body_b->id ? body_a->id : body_b->id;
        const int high = body_a->id < body_b->id ? body_b->id : body_a->id;
        if (pair->body_id_low != low || pair->body_id_high != high) continue;
        BallCollisionVec3 previous = pair->canonical_normal_low_to_high;
        if (body_a->id > body_b->id)
            previous = ball_collision_geometry_vec3_scale(previous, -1.0);
        if (ball_collision_geometry_vec3_dot(
                previous, manifold->normal_from_a_to_b) >= 0.0) return false;
        manifold->normal_from_a_to_b = ball_collision_geometry_vec3_scale(
            manifold->normal_from_a_to_b, -1.0);
        return true;
    }
    return false;
}

static bool fail(BallRigid3DCompoundConstraintWorld* world,
                 BallRigid3DCompoundWorldStepResult* result,
                 BallRigid3DCompoundWorldFailure failure, int a, int b,
                 BallRigid3DCompoundWorldStepResult* out_result) {
    result->failure = failure;
    result->failure_body_a_id = a;
    result->failure_body_b_id = b;
    world->last_result = *result;
    if (out_result != NULL) *out_result = *result;
    return false;
}

static double finalize_static_overlap_velocity(
    BallRigidBody3D* body_a, BallRigidBody3D* body_b,
    const BallConvexSupportManifold3D* manifold,
    double maximum_angular_delta_radps) {
    (void)maximum_angular_delta_radps;
    if (body_a == NULL || body_b == NULL || body_a->is_static == body_b->is_static)
        return 0.0;
    const BallCollisionVec3 normal_from_a_to_b = manifold->normal_from_a_to_b;
    const double closing = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(
            body_a->velocity_mps, body_b->velocity_mps),
        normal_from_a_to_b);
    if (!(closing > 1.0e-9)) return 0.0;
    if (!body_a->is_static) {
        body_a->velocity_mps = ball_collision_geometry_vec3_sub(
            body_a->velocity_mps,
            ball_collision_geometry_vec3_scale(normal_from_a_to_b, closing));
    } else {
        body_b->velocity_mps = ball_collision_geometry_vec3_add(
            body_b->velocity_mps,
            ball_collision_geometry_vec3_scale(normal_from_a_to_b, closing));
    }
    return closing;
}

static bool step_with_workspace(
    BallRigid3DCompoundConstraintWorld* world, unsigned long frame,
    const BallRigid3DCompoundWorldConfig* config,
    BallRigid3DCompoundWorldStepResult* out_result,
    CompoundStepWorkspace* workspace) {
    if (out_result == NULL) return false;
    memset(out_result, 0, sizeof(*out_result));
    out_result->frame = frame;
    out_result->failure_body_a_id = -1;
    out_result->failure_body_b_id = -1;
    BallRigid3DCompoundWorldStepResult* result = out_result;
    if (world == NULL || world->body_count < 2 ||
        !config_valid(config) || !ball_rigid3d_compound_constraint_world_validate(world))
        return world == NULL ? false : fail(world, result,
            BALL_RIGID3D_COMPOUND_WORLD_FAILURE_INVALID_STATE, -1, -1, out_result);
    if (world->frame_initialized && frame <= world->current_frame)
        return fail(world, result,
            BALL_RIGID3D_COMPOUND_WORLD_FAILURE_FRAME_ORDER, -1, -1, out_result);

    BallRigid3DCompoundBody* scratch = workspace->bodies;
    for (size_t i = 0; i < world->body_count; ++i) scratch[i] = *world->bodies[i];
    BallRigid3DContactCache* scratch_caches = workspace->caches;
    memcpy(scratch_caches, world->manifold_caches, sizeof(workspace->caches));
    for (size_t i = 0;
         i < BALL_RIGID3D_COMPOUND_MAX_MANIFOLDS_PER_PAIR; ++i)
        if (!ball_rigid3d_contact_cache_advance(&scratch_caches[i], frame))
            return fail(world, result,
                BALL_RIGID3D_COMPOUND_WORLD_FAILURE_CACHE,
                -1, -1, out_result);

    /* Preflight the ENTIRE batch before any contact query. The caller's
     * transaction discards refusal; no candidate truncation is permitted. */
    BallRigid3DCompoundBody *posed[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
    for (size_t i = 0; i < world->body_count; ++i) posed[i] = &scratch[i];
    BallRigidCompoundCandidateWork3D work;
    if (config->candidate_pair_limit &&
        !ball_rigid3d_compound_candidate_work_3d(posed, world->body_count, NULL,
            config->child_aabb_padding_m, config->candidate_pair_limit, &work)) {
        result->capacity_pressure = work.capacity_pressure;
        return fail(world, result, BALL_RIGID3D_COMPOUND_WORLD_FAILURE_PAIR_CAPACITY,
                    -1, -1, out_result);
    }

    /* Full world validation and optional candidate preflight above cover the
     * immutable scratch poses. Warm starts/velocity solves begin only AFTER
     * this query-collection loop; public entries still validate independently. */
    PreparedConstraint* prepared = workspace->prepared;
    size_t prepared_count = 0;
    for (size_t i = 0; i < world->body_count; ++i) {
        for (size_t j = i + 1; j < world->body_count; ++j) {
            ++result->tested_body_pairs;
            if (scratch[i].body.is_static && scratch[j].body.is_static) {
                ++result->static_static_skips;
                continue;
            }
            BallRigidCompoundCandidateSet3D candidates;
            if (!ball_rigid3d_compound_candidates_3d_after_validation(
                    &scratch[i], &scratch[j], config->child_aabb_padding_m,
                    &candidates))
                return fail(world, result,
                    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_CANDIDATES,
                    scratch[i].body.id, scratch[j].body.id, out_result);
            result->possible_child_pairs += candidates.possible_pairs;
            result->aabb_rejected_child_pairs += candidates.rejected_pairs;
            if (candidates.pair_count == 0) {
                ++result->separated_body_pairs;
                continue;
            }
            BallRigidCompoundContactSet3D contacts;
            if (!ball_rigid3d_compound_contacts_3d_after_validation(
                    &scratch[i], &scratch[j], &candidates, &contacts))
                return fail(world, result,
                    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_CONTACTS,
                    scratch[i].body.id, scratch[j].body.id, out_result);
            result->tested_child_pairs += contacts.child_pairs_tested;
            result->raw_contacts += contacts.raw_points;
            result->merged_contacts += contacts.merged_points;
            result->retained_contacts += contacts.contact_count;
            result->dropped_contacts += contacts.dropped_points;
            if (contacts.capacity_pressure) {
                result->capacity_pressure = true;
                return fail(world, result,
                    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_CONTACT_CAPACITY,
                    scratch[i].body.id, scratch[j].body.id, out_result);
            }
            if (contacts.contact_count == 0) {
                ++result->separated_body_pairs;
                continue;
            }
            BallRigid3DCompoundContactClusters clusters;
            if (!ball_rigid3d_compound_contact_clusters(
                    &contacts, config->minimum_normal_alignment, &clusters))
                return fail(world, result,
                    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_MANIFOLD,
                    scratch[i].body.id, scratch[j].body.id, out_result);
            if (clusters.capacity_pressure) {
                result->capacity_pressure = true;
                return fail(world, result,
                    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_CONTACT_CAPACITY,
                    scratch[i].body.id, scratch[j].body.id, out_result);
            }
            for (size_t cluster_index = 0;
                 cluster_index < clusters.cluster_count; ++cluster_index) {
                if (prepared_count >=
                        BALL_RIGID3D_COMPOUND_WORLD_MAX_CONSTRAINTS)
                    return fail(world, result,
                        BALL_RIGID3D_COMPOUND_WORLD_FAILURE_PAIR_CAPACITY,
                        scratch[i].body.id, scratch[j].body.id, out_result);
                const size_t index = prepared_count++;
                BallRigid3DCompoundWorldConstraintResult* constraint =
                    &result->constraints[index];
                constraint->body_a_id = scratch[i].body.id;
                constraint->body_b_id = scratch[j].body.id;
                constraint->manifold_cluster_index = cluster_index;
                constraint->candidates = candidates;
                constraint->contacts = clusters.clusters[cluster_index];
                if (!ball_rigid3d_compound_contacts_to_manifold(
                        &constraint->contacts,
                        config->minimum_normal_alignment,
                        &constraint->manifold, &constraint->adapter))
                    return fail(world, result,
                        BALL_RIGID3D_COMPOUND_WORLD_FAILURE_MANIFOLD,
                        scratch[i].body.id, scratch[j].body.id, out_result);
                const bool a_static = scratch[i].body.is_static;
                const bool b_static = scratch[j].body.is_static;
                if (scratch[i].analytic_sphere_radius_m==0 && scratch[j].analytic_sphere_radius_m==0 && a_static != b_static && fabs(
                    ball_collision_geometry_vec3_dot(
                        constraint->manifold.normal_from_a_to_b,
                        config->support_up)) >= 0.8) {
                    BallRigid3DCompoundBody* dynamic =
                        a_static ? &scratch[j] : &scratch[i];
                    const BallRigid3DCompoundBody* static_body =
                        a_static ? &scratch[i] : &scratch[j];
                    const bool static_below = ball_collision_geometry_vec3_dot(
                            static_body->body.position_m,
                            config->support_up) <
                        ball_collision_geometry_vec3_dot(
                            dynamic->body.position_m,
                            config->support_up);
                    if (static_below && config->orient_static_support_normal) {
                        const BallCollisionVec3 expected = a_static
                            ? config->support_up
                            : ball_collision_geometry_vec3_scale(
                                config->support_up, -1.0);
                        if (ball_collision_geometry_vec3_dot(
                                constraint->manifold.normal_from_a_to_b,
                                expected) < 0.0) {
                            constraint->manifold.normal_from_a_to_b =
                                ball_collision_geometry_vec3_scale(
                                    constraint->manifold.normal_from_a_to_b,
                                    -1.0);
                            ++result->stabilized_normal_flips;
                        }
                    }
                    /* The physical profile already has a child-pair collision
                     * manifold. A gravity support-band reduction can replace
                     * its deepest witness with a raised corner or an interior
                     * point that does not constrain the closing feature. Keep
                     * that measured manifold; the legacy display/support
                     * heuristic remains explicit for gravity-room callers. */
                    if (static_below && !config->bound_static_support_to_contact_depth) {
                        double maximum_depth_m = 0.0;
                        for (int point = 0; point < constraint->manifold.point_count; ++point)
                            maximum_depth_m = fmax(maximum_depth_m,
                                constraint->manifold.points[point].penetration_depth_m);
                        const double support_band_m = 0.025;
                        BallConvexSupportManifold3D refreshed;
                        BallRigid3DSupportPatch refreshed_patch;
                        if (ball_rigid3d_compound_supporting_face_manifold(
                                dynamic, config->support_up,
                                constraint->manifold.normal_from_a_to_b,
                                support_band_m, maximum_depth_m,
                                &refreshed, &refreshed_patch)) {
                            constraint->manifold = refreshed;
                            ++result->support_face_manifold_refreshes;
                        } else {
                            BallRigid3DCompoundGravitySupportResult boundary;
                            if (ball_rigid3d_compound_gravity_boundary_manifold(
                                    dynamic,
                                    config->support_up,
                                    constraint->manifold.normal_from_a_to_b,
                                    support_band_m, maximum_depth_m,
                                    &refreshed, &boundary)) {
                                constraint->manifold = refreshed;
                                ++result->support_boundary_manifold_refreshes;
                                if (boundary.mode ==
                                    BALL_RIGID3D_COMPOUND_GRAVITY_SUPPORT_POINT)
                                    ++result->support_point_manifold_refreshes;
                                else if (boundary.mode ==
                                    BALL_RIGID3D_COMPOUND_GRAVITY_SUPPORT_EDGE)
                                    ++result->support_edge_manifold_refreshes;
                            }
                        }
                    }
                }
                result->manifold_points +=
                    (size_t)constraint->manifold.point_count;
                BallRigid3DContactCache* cache =
                    &scratch_caches[cluster_index];
                /* Cache slots follow cluster order. On a dynamic compound
                 * pair a prior slot can describe a different child feature,
                 * including a surface with an opposing normal. Keep the
                 * measured direction in the velocity-only scene profile and
                 * let cache binding retire mismatched points. */
                const bool preserve_dynamic_normal =
                    config->preserve_dynamic_contact_normals && !a_static && !b_static;
                if (!preserve_dynamic_normal &&
                    scratch[i].analytic_sphere_radius_m == 0.0 &&
                    scratch[j].analytic_sphere_radius_m == 0.0 &&
                    stabilize_cached_normal(cache, &scratch[i].body,
                        &scratch[j].body, &constraint->manifold))
                    ++result->stabilized_normal_flips;
                if (scratch[i].analytic_sphere_radius_m==0 && scratch[j].analytic_sphere_radius_m==0 && config->orient_static_support_normal && a_static != b_static) {
                    const BallRigid3DCompoundBody* static_body =
                        a_static ? &scratch[i] : &scratch[j];
                    const BallRigid3DCompoundBody* dynamic_body =
                        a_static ? &scratch[j] : &scratch[i];
                    const bool static_below = ball_collision_geometry_vec3_dot(
                            static_body->body.position_m, config->support_up) <
                        ball_collision_geometry_vec3_dot(
                            dynamic_body->body.position_m, config->support_up);
                    const BallCollisionVec3 expected = a_static
                        ? config->support_up
                        : ball_collision_geometry_vec3_scale(
                            config->support_up, -1.0);
                    if (static_below && fabs(ball_collision_geometry_vec3_dot(
                            constraint->manifold.normal_from_a_to_b,
                            config->support_up)) >= 0.8 &&
                        ball_collision_geometry_vec3_dot(
                            constraint->manifold.normal_from_a_to_b,
                            expected) < 0.0) {
                        constraint->manifold.normal_from_a_to_b =
                            ball_collision_geometry_vec3_scale(
                                constraint->manifold.normal_from_a_to_b, -1.0);
                        ++result->stabilized_normal_flips;
                    }
                }
                const BallRigid3DConvexManifoldSolverConfig solver_config =
                    pair_config(config, &scratch[i].body, &scratch[j].body,
                        &constraint->manifold);
                prepared[index].result_index = index;
                if (!ball_rigid3d_convex_manifold_solver_prepare_diagnostic(
                        &scratch[i].body, &scratch[j].body,
                        &constraint->manifold, cache, frame, &solver_config,
                        &prepared[index].prepared, &result->prepare_failure))
                    return fail(world, result,
                        BALL_RIGID3D_COMPOUND_WORLD_FAILURE_SOLVER_PREPARE,
                        scratch[i].body.id, scratch[j].body.id, out_result);
            }
        }
    }
    result->constraints_prepared = prepared_count;
    const bool elastic_pair = config->enable_elastic_patch_pair && prepared_count == 2 &&
        ball_rigid3d_convex_manifold_solver_elastic_patch_pair(
            &prepared[0].prepared, &prepared[1].prepared);
    for (size_t i = 0; !elastic_pair && i < prepared_count; ++i)
        if (!ball_rigid3d_convex_manifold_solver_apply_warm_start(
                &prepared[i].prepared))
            return fail(world, result,
                BALL_RIGID3D_COMPOUND_WORLD_FAILURE_SOLVER_WARM_START,
                result->constraints[i].body_a_id,
                result->constraints[i].body_b_id, out_result);
    for (int pass = 0; !elastic_pair && pass < config->solve_passes; ++pass) {
        for (size_t offset = 0; offset < prepared_count; ++offset) {
            const size_t i = (pass & 1) == 0 ? offset : prepared_count - 1 - offset;
            if (!ball_rigid3d_convex_manifold_solver_iterate(&prepared[i].prepared))
                return fail(world, result,
                    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_SOLVER_ITERATE,
                    result->constraints[i].body_a_id,
                    result->constraints[i].body_b_id, out_result);
        }
    }
    for (size_t i = 0; i < prepared_count; ++i) {
        BallRigid3DCompoundWorldConstraintResult* constraint =
            &result->constraints[prepared[i].result_index];
        for (int point = 0; point < prepared[i].prepared.result.point_count; point++)
            constraint->normal_load_impulse_kg_mps += prepared[i].prepared.points[point].accumulated_impulse;
        if (!ball_rigid3d_convex_manifold_solver_finish(
                &prepared[i].prepared, &constraint->solver))
            return fail(world, result,
                BALL_RIGID3D_COMPOUND_WORLD_FAILURE_SOLVER_FINISH,
                constraint->body_a_id, constraint->body_b_id, out_result);
        ++result->constraints_solved;
        result->solved_impulse_kg_mps += constraint->solver.solved_impulse_kg_mps;
        result->solved_tangent_impulse_kg_mps +=
            constraint->solver.solved_tangent_impulse_kg_mps;
        result->maximum_penetration_m = fmax(
            result->maximum_penetration_m,
            constraint->solver.max_penetration_depth_m);
        if (config->finalize_static_overlap_velocity &&
            constraint->solver.correction_applied) {
            const double removed = finalize_static_overlap_velocity(
                prepared[i].prepared.body_a, prepared[i].prepared.body_b,
                &constraint->manifold,
                config->max_static_overlap_angular_delta_radps);
            if (removed > 0.0) {
                ++result->static_overlap_velocity_finalizers;
                result->static_overlap_closing_speed_removed_mps += removed;
            }
        }
    }
    const BallRigid3DCompoundSplitCorrectionConfig split_config = {
        .refresh_passes = config->candidate_pair_limit ? 1 : config->split_refresh_passes,
        .child_aabb_padding_m = config->child_aabb_padding_m,
        .minimum_normal_alignment = config->minimum_normal_alignment,
        .position_slop_m = config->pair_solver.position_slop_m,
        .correction_fraction = config->split_correction_fraction,
        .maximum_correction_m = config->split_max_correction_m,
    };
    for (size_t i = 0; i < world->body_count; ++i) {
        if (scratch[i].body.is_static) continue;
        for (size_t j = i + 1; j < world->body_count; ++j) {
            if (scratch[j].body.is_static) continue;
            /* Native work admission is repeated at each refreshed pose,
             * including positions changed by solver/split corrections. */
            int passes = config->candidate_pair_limit ? config->split_refresh_passes : 1;
            for (int pass = 0; pass < passes; ++pass) {
                if (config->candidate_pair_limit &&
                    !ball_rigid3d_compound_candidate_work_3d(posed, world->body_count, NULL,
                        config->child_aabb_padding_m, config->candidate_pair_limit, &work)) {
                    result->capacity_pressure = work.capacity_pressure;
                    return fail(world, result, BALL_RIGID3D_COMPOUND_WORLD_FAILURE_PAIR_CAPACITY,
                                scratch[i].body.id, scratch[j].body.id, out_result);
                }
                BallRigid3DCompoundSplitCorrectionResult split_result;
                if (!ball_rigid3d_compound_split_correct(
                        &scratch[i], &scratch[j], &split_config, &split_result))
                    return fail(world, result,
                        BALL_RIGID3D_COMPOUND_WORLD_FAILURE_SOLVER_FINISH,
                        scratch[i].body.id, scratch[j].body.id, out_result);
                if (split_result.capacity_pressure) {
                    result->capacity_pressure = true;
                    return fail(world, result,
                        BALL_RIGID3D_COMPOUND_WORLD_FAILURE_CONTACT_CAPACITY,
                        scratch[i].body.id, scratch[j].body.id, out_result);
                }
                result->split_refresh_passes += split_result.refresh_passes;
                result->split_corrections += split_result.corrections;
                result->maximum_split_correction_m = fmax(
                    result->maximum_split_correction_m,
                    split_result.maximum_correction_m);
                if (!split_result.refresh_passes) break;
            }
        }
    }
    for (size_t i = 0; i < world->body_count; ++i)
        world->bodies[i]->body = scratch[i].body;
    memcpy(world->manifold_caches, scratch_caches, sizeof(workspace->caches));
    world->frame_initialized = true;
    world->current_frame = frame;
    world->last_result = *result;
    return ball_rigid3d_compound_constraint_world_validate(world);
}

bool ball_rigid3d_compound_constraint_world_step(
    BallRigid3DCompoundConstraintWorld* world, unsigned long frame,
    const BallRigid3DCompoundWorldConfig* config,
    BallRigid3DCompoundWorldStepResult* out_result) {
    if (!out_result) return false;
    if (!world) return step_with_workspace(world,frame,config,out_result,NULL);
    CompoundStepWorkspace* workspace = calloc(1,sizeof(*workspace));
    if (!workspace) {
        memset(out_result,0,sizeof(*out_result));
        out_result->frame=frame;
        return fail(world,out_result,BALL_RIGID3D_COMPOUND_WORLD_FAILURE_ALLOCATION,
                    -1,-1,out_result);
    }
    bool ok=step_with_workspace(world,frame,config,out_result,workspace);
    free(workspace);
    return ok;
}

const char* ball_rigid3d_compound_world_failure_name(
    BallRigid3DCompoundWorldFailure failure) {
    static const char* names[] = {
        "none", "invalid_state", "frame_order", "pair_capacity", "candidates",
        "contacts", "contact_capacity", "manifold", "cache", "solver_prepare",
        "solver_warm_start", "solver_iterate", "solver_finish", "allocation"};
    return failure >= BALL_RIGID3D_COMPOUND_WORLD_FAILURE_NONE &&
        failure <= BALL_RIGID3D_COMPOUND_WORLD_FAILURE_ALLOCATION
        ? names[failure] : "unknown";
}
