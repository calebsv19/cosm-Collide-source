#include "physics/rigid3d/rigid_convex_constraint_world_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_convex_body_3d.h"

#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

typedef struct ContactCandidate {
    int body_a_index;
    int body_b_index;
    BallConvexPenetrationResult3D penetration;
    BallConvexSupportManifold3D manifold;
} ContactCandidate;

static bool body_ref_shape(
    const BallRigid3DConvexWorldBodyRef* ref, BallGjkShape3D* out_shape);

static BallRigid3DConvexWorldResult result_begin(
    const BallRigid3DConvexConstraintWorld* world, unsigned long frame) {
    BallRigid3DConvexWorldResult result = {
        .frame = frame,
        .body_count = world != NULL ? world->body_count : 0,
        .failure_body_a_id = -1,
        .failure_body_b_id = -1,
    };
    return result;
}

static bool record_failure(
    BallRigid3DConvexConstraintWorld* world,
    BallRigid3DConvexWorldResult result,
    BallRigid3DConvexWorldFailureKind failure_kind,
    int body_a_id,
    int body_b_id) {
    if (world != NULL) {
        result.failure_kind = failure_kind;
        result.failure_body_a_id = body_a_id;
        result.failure_body_b_id = body_b_id;
        world->last_result = result;
    }
    return false;
}

static int graph_root(int parent[BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES], int index) {
    while (parent[index] != index) {
        parent[index] = parent[parent[index]];
        index = parent[index];
    }
    return index;
}

static void graph_union(
    int parent[BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES], int a, int b) {
    const int root_a = graph_root(parent, a);
    const int root_b = graph_root(parent, b);
    if (root_a == root_b) return;
    if (root_a < root_b) parent[root_b] = root_a;
    else parent[root_a] = root_b;
}

static BallCollisionVec3 candidate_centroid(const ContactCandidate* candidate) {
    BallCollisionVec3 centroid = ball_collision_vec3(0.0, 0.0, 0.0);
    for (int i = 0; i < candidate->manifold.point_count; ++i)
        centroid = ball_collision_geometry_vec3_add(
            centroid, candidate->manifold.points[i].point_m);
    return ball_collision_geometry_vec3_scale(
        centroid, 1.0 / (double)candidate->manifold.point_count);
}

static bool candidate_precedes(
    const BallRigid3DConvexConstraintWorld* world,
    const ContactCandidate* lhs,
    const ContactCandidate* rhs,
    const int body_depth[BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES]) {
    const int lhs_low = body_depth[lhs->body_a_index] < body_depth[lhs->body_b_index]
        ? body_depth[lhs->body_a_index] : body_depth[lhs->body_b_index];
    const int rhs_low = body_depth[rhs->body_a_index] < body_depth[rhs->body_b_index]
        ? body_depth[rhs->body_a_index] : body_depth[rhs->body_b_index];
    if (lhs_low != rhs_low) return lhs_low < rhs_low;
    const int lhs_high = body_depth[lhs->body_a_index] > body_depth[lhs->body_b_index]
        ? body_depth[lhs->body_a_index] : body_depth[lhs->body_b_index];
    const int rhs_high = body_depth[rhs->body_a_index] > body_depth[rhs->body_b_index]
        ? body_depth[rhs->body_a_index] : body_depth[rhs->body_b_index];
    if (lhs_high != rhs_high) return lhs_high < rhs_high;
    const BallCollisionVec3 lhs_center = candidate_centroid(lhs);
    const BallCollisionVec3 rhs_center = candidate_centroid(rhs);
    if (lhs_center.x != rhs_center.x) return lhs_center.x < rhs_center.x;
    if (lhs_center.y != rhs_center.y) return lhs_center.y < rhs_center.y;
    if (lhs_center.z != rhs_center.z) return lhs_center.z < rhs_center.z;
    const int lhs_low_id = world->bodies[lhs->body_a_index].body->id;
    const int rhs_low_id = world->bodies[rhs->body_a_index].body->id;
    return lhs_low_id < rhs_low_id;
}

static bool orient_candidate_from_static_anchor(
    const BallRigid3DConvexConstraintWorld* world,
    ContactCandidate* candidate,
    const int body_depth[BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES],
    int penetration_direction_limit) {
    if (body_depth[candidate->body_b_index] >= body_depth[candidate->body_a_index])
        return true;
    const int swap = candidate->body_a_index;
    candidate->body_a_index = candidate->body_b_index;
    candidate->body_b_index = swap;
    BallGjkShape3D shape_a;
    BallGjkShape3D shape_b;
    if (!body_ref_shape(&world->bodies[candidate->body_a_index], &shape_a) ||
        !body_ref_shape(&world->bodies[candidate->body_b_index], &shape_b) ||
        !ball_convex_penetration_3d(&shape_a, &shape_b,
            penetration_direction_limit, &candidate->penetration) ||
        candidate->penetration.kind != BALL_CONVEX_PENETRATION_3D_OVERLAP ||
        !ball_convex_support_manifold_3d(&shape_a, &shape_b,
            &candidate->penetration, &candidate->manifold)) return false;
    return true;
}

static bool order_contact_candidates(
    const BallRigid3DConvexConstraintWorld* world,
    ContactCandidate* candidates,
    int candidate_count,
    int penetration_direction_limit,
    int* out_failure_body_a_id,
    int* out_failure_body_b_id) {
    if (out_failure_body_a_id != NULL) *out_failure_body_a_id = -1;
    if (out_failure_body_b_id != NULL) *out_failure_body_b_id = -1;
    int body_depth[BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES];
    for (int i = 0; i < world->body_count; ++i)
        body_depth[i] = world->bodies[i].body->is_static ? 0 : INT_MAX;
    for (int pass = 0; pass < world->body_count; ++pass) {
        bool changed = false;
        for (int i = 0; i < candidate_count; ++i) {
            const int a = candidates[i].body_a_index;
            const int b = candidates[i].body_b_index;
            if (body_depth[a] != INT_MAX && body_depth[a] + 1 < body_depth[b]) {
                body_depth[b] = body_depth[a] + 1;
                changed = true;
            }
            if (body_depth[b] != INT_MAX && body_depth[b] + 1 < body_depth[a]) {
                body_depth[a] = body_depth[b] + 1;
                changed = true;
            }
        }
        if (!changed) break;
    }
    for (int i = 0; i < candidate_count; ++i)
        if (!orient_candidate_from_static_anchor(world, &candidates[i],
                body_depth, penetration_direction_limit)) {
            if (out_failure_body_a_id != NULL)
                *out_failure_body_a_id =
                    world->bodies[candidates[i].body_a_index].body->id;
            if (out_failure_body_b_id != NULL)
                *out_failure_body_b_id =
                    world->bodies[candidates[i].body_b_index].body->id;
            return false;
        }
    for (int i = 1; i < candidate_count; ++i) {
        const ContactCandidate candidate = candidates[i];
        int insertion = i;
        while (insertion > 0 && candidate_precedes(
                world, &candidate, &candidates[insertion - 1], body_depth)) {
            candidates[insertion] = candidates[insertion - 1];
            --insertion;
        }
        candidates[insertion] = candidate;
    }
    return true;
}

static void populate_constraint_graph(
    const BallRigid3DConvexConstraintWorld* world,
    const ContactCandidate* candidates,
    int candidate_count,
    BallRigid3DConvexWorldResult* result) {
    int parent[BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES];
    int degree[BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES] = {0};
    bool root_seen[BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES] = {false};
    bool root_has_static[BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES] = {false};
    for (int i = 0; i < world->body_count; ++i) parent[i] = i;
    for (int i = 0; i < candidate_count; ++i) {
        const int a = candidates[i].body_a_index;
        const int b = candidates[i].body_b_index;
        ++degree[a];
        ++degree[b];
        graph_union(parent, a, b);
    }
    for (int i = 0; i < world->body_count; ++i)
        if (degree[i] > 0 && world->bodies[i].body->is_static) {
            root_has_static[graph_root(parent, i)] = true;
            ++result->static_anchor_bodies;
        }
    for (int i = 0; i < world->body_count; ++i) {
        if (degree[i] > result->max_constraints_per_body)
            result->max_constraints_per_body = degree[i];
        if (degree[i] == 0) {
            if (!world->bodies[i].body->is_static)
                ++result->unconstrained_dynamic_bodies;
            continue;
        }
        ++result->constrained_bodies;
        const int root = graph_root(parent, i);
        if (!root_seen[root]) {
            root_seen[root] = true;
            ++result->constraint_islands;
            if (root_has_static[root]) ++result->anchored_constraint_islands;
            else ++result->unanchored_constraint_islands;
        }
    }
}

static bool body_ref_validate(const BallRigid3DConvexWorldBodyRef* ref) {
    if (ref == NULL || !ball_rigid_body_validate_3d(ref->body) ||
        ref->body->shape.kind == BALL_COLLISION_SHAPE_3D_PLANE) return false;
    return ref->hull == NULL || ball_collision_convex_hull_3d_validate(ref->hull);
}

static bool body_ref_shape(
    const BallRigid3DConvexWorldBodyRef* ref, BallGjkShape3D* out_shape) {
    return body_ref_validate(ref) && ball_rigid3d_body_gjk_shape(
        ref->body, ref->hull, out_shape);
}

static BallRigid3DConvexManifoldSolverConfig pair_config(
    const BallRigid3DConvexWorldConfig* world_config,
    const BallRigidBody3D* body_a,
    const BallRigidBody3D* body_b,
    const BallGjkShape3D* shape_a,
    const BallGjkShape3D* shape_b) {
    BallRigid3DConvexManifoldSolverConfig config = world_config->pair_solver;
    double length_a_m = 0.0;
    double length_b_m = 0.0;
    if (!ball_gjk_shape_3d_characteristic_length_m(shape_a, &length_a_m) ||
        !ball_gjk_shape_3d_characteristic_length_m(shape_b, &length_b_m)) {
        config.contact_anchor_scale = NAN;
        return config;
    }
    /* Numerically, meters divided by the canonical one-meter reference is the
     * dimensionless scale. The smaller body controls anchor distinctness. */
    config.contact_anchor_scale = fmin(length_a_m, length_b_m);
    if (world_config->combine_body_materials) {
        config.restitution = fmax(body_a->material.restitution, body_b->material.restitution);
        config.friction_coefficient = sqrt(
            body_a->material.friction * body_b->material.friction);
        config.enable_friction = config.friction_coefficient > 0.0;
    }
    return config;
}

static void aggregate_solver_result(
    BallRigid3DConvexWorldResult* world_result,
    const BallRigid3DConvexManifoldSolverResult* pair_result) {
    ++world_result->constraints_solved;
    if (pair_result->response_applied) ++world_result->response_constraints;
    if (pair_result->friction_applied) ++world_result->friction_constraints;
    world_result->warm_started_points += pair_result->warm_started_points;
    world_result->warm_started_tangent_points += pair_result->warm_started_tangent_points;
    world_result->exact_cache_matches += pair_result->exact_cache_matches;
    world_result->anchor_cache_matches += pair_result->anchor_cache_matches;
    world_result->new_cache_points += pair_result->new_cache_points;
    if (pair_result->cache_scale_reset) ++world_result->cache_scale_resets;
    if (world_result->minimum_contact_anchor_scale == 0.0 ||
        pair_result->contact_anchor_scale < world_result->minimum_contact_anchor_scale)
        world_result->minimum_contact_anchor_scale = pair_result->contact_anchor_scale;
    if (pair_result->contact_anchor_scale > world_result->maximum_contact_anchor_scale)
        world_result->maximum_contact_anchor_scale = pair_result->contact_anchor_scale;
    world_result->sticking_points += pair_result->sticking_points;
    world_result->sliding_points += pair_result->sliding_points;
    world_result->friction_clamped_points += pair_result->friction_clamped_points;
    world_result->solved_impulse_kg_mps += pair_result->solved_impulse_kg_mps;
    world_result->solved_tangent_impulse_kg_mps += pair_result->solved_tangent_impulse_kg_mps;
    world_result->total_position_correction_m += pair_result->position_correction_m;
    if (pair_result->max_penetration_depth_m > world_result->max_penetration_depth_m)
        world_result->max_penetration_depth_m = pair_result->max_penetration_depth_m;
    if (pair_result->max_closing_speed_after_mps > world_result->max_closing_speed_after_mps)
        world_result->max_closing_speed_after_mps = pair_result->max_closing_speed_after_mps;
    if (pair_result->max_tangent_speed_after_mps > world_result->max_tangent_speed_after_mps)
        world_result->max_tangent_speed_after_mps = pair_result->max_tangent_speed_after_mps;
    if (pair_result->max_friction_cone_utilization >
        world_result->max_friction_cone_utilization)
        world_result->max_friction_cone_utilization =
            pair_result->max_friction_cone_utilization;
}

static void apply_broadphase_result(
    BallRigid3DConvexWorldResult* result,
    const BallCollisionConvexBroadphaseResult3D* broadphase) {
    result->candidate_pairs = broadphase->possible_pairs;
    result->static_static_skips = broadphase->static_static_skips;
    result->broadphase_aabb_tests = broadphase->aabb_tests;
    result->broadphase_rejected_pairs = broadphase->rejected_pairs;
    result->broadphase_candidates = broadphase->candidate_pairs;
    result->broadphase_high_water_mark = broadphase->high_water_mark;
    result->broadphase_pair_capacity = broadphase->pair_capacity;
    if (broadphase->capacity_exceeded) result->capacity_exceeded = true;
}

BallRigid3DConvexWorldConfig ball_rigid3d_convex_constraint_world_default_config(void) {
    BallRigid3DConvexWorldConfig config = {
        .solve_passes = 8,
        .penetration_direction_limit = 40,
        .minimum_penetration_depth_m = 1.0e-8,
        .broadphase_aabb_padding_m = 1.0e-9,
        .broadphase_pair_capacity = BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PAIRS,
        .combine_body_materials = true,
        .pair_solver = ball_rigid3d_convex_manifold_solver_default_config(),
    };
    config.pair_solver.velocity_iterations = config.solve_passes;
    return config;
}

bool ball_rigid3d_convex_constraint_world_config_validate(
    const BallRigid3DConvexWorldConfig* config) {
    return config != NULL && config->solve_passes >= 1 && config->solve_passes <= 64 &&
        config->penetration_direction_limit >= 4 && config->penetration_direction_limit <= 128 &&
        isfinite(config->minimum_penetration_depth_m) &&
        config->minimum_penetration_depth_m >= 0.0 &&
        isfinite(config->broadphase_aabb_padding_m) &&
        config->broadphase_aabb_padding_m >= 0.0 &&
        config->broadphase_aabb_padding_m <= 1.0 &&
        config->broadphase_pair_capacity >= 1 &&
        config->broadphase_pair_capacity <= BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PAIRS &&
        config->pair_solver.velocity_iterations == config->solve_passes &&
        ball_rigid3d_convex_manifold_solver_config_validate(&config->pair_solver);
}

void ball_rigid3d_convex_constraint_world_init(BallRigid3DConvexConstraintWorld* world) {
    if (world == NULL) return;
    memset(world, 0, sizeof(*world));
    ball_rigid3d_contact_cache_init(&world->contact_cache);
    world->last_result.failure_body_a_id = -1;
    world->last_result.failure_body_b_id = -1;
}

bool ball_rigid3d_convex_constraint_world_add_body(
    BallRigid3DConvexConstraintWorld* world, BallRigidBody3D* body,
    const BallCollisionConvexHull3D* optional_hull) {
    const BallRigid3DConvexWorldBodyRef candidate = {body, optional_hull};
    if (world == NULL || world->topology_locked || world->prepared ||
        world->body_count >= BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES ||
        !body_ref_validate(&candidate)) return false;
    int insertion = world->body_count;
    for (int i = 0; i < world->body_count; ++i) {
        if (world->bodies[i].body == body || world->bodies[i].body->id == body->id) return false;
        if (body->id < world->bodies[i].body->id && insertion == world->body_count)
            insertion = i;
    }
    for (int i = world->body_count; i > insertion; --i)
        world->bodies[i] = world->bodies[i - 1];
    world->bodies[insertion] = candidate;
    ++world->body_count;
    return true;
}

bool ball_rigid3d_convex_constraint_world_validate(
    const BallRigid3DConvexConstraintWorld* world) {
    if (world == NULL || world->body_count < 0 ||
        world->body_count > BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES ||
        world->constraint_count < 0 ||
        world->constraint_count > BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS ||
        !ball_rigid3d_contact_cache_validate(&world->contact_cache)) return false;
    for (int i = 0; i < world->body_count; ++i) {
        if (!body_ref_validate(&world->bodies[i])) return false;
        if (i > 0 && world->bodies[i - 1].body->id >= world->bodies[i].body->id)
            return false;
    }
    if (!ball_rigid3d_convex_constraint_world_result_validate(&world->last_result))
        return false;
    if (world->prepared) {
        if (world->last_result.constraints_prepared != world->constraint_count) return false;
    } else if (world->constraint_count != 0) return false;
    if (world->prepared &&
        !ball_rigid3d_convex_constraint_world_config_validate(&world->prepared_config))
        return false;
    for (int i = 0; i < world->constraint_count; ++i) {
        const BallRigid3DConvexWorldConstraint* constraint = &world->constraints[i];
        if (constraint->body_a_index < 0 || constraint->body_a_index >= world->body_count ||
            constraint->body_b_index < 0 ||
            constraint->body_b_index == constraint->body_a_index ||
            constraint->body_b_index >= world->body_count ||
            !ball_convex_manifold_3d_validate(&constraint->manifold) ||
            !constraint->prepared_solver.prepared ||
            !constraint->prepared_solver.warm_start_applied ||
            constraint->prepared_solver.finished)
            return false;
        for (int j = i + 1; j < world->constraint_count; ++j) {
            const BallRigid3DConvexWorldConstraint* other = &world->constraints[j];
            if ((constraint->body_a_index == other->body_a_index &&
                    constraint->body_b_index == other->body_b_index) ||
                (constraint->body_a_index == other->body_b_index &&
                    constraint->body_b_index == other->body_a_index)) return false;
        }
    }
    return true;
}

bool ball_rigid3d_convex_constraint_world_prepare(
    BallRigid3DConvexConstraintWorld* world, unsigned long frame,
    const BallRigid3DConvexWorldConfig* config) {
    if (world == NULL) return false;
    if (world->prepared) return record_failure(world, world->last_result,
        BALL_RIGID3D_CONVEX_WORLD_FAILURE_INVALID_STATE, -1, -1);
    BallRigid3DConvexWorldResult result = result_begin(world, frame);
    if (world->body_count < 2) return record_failure(world, result,
        BALL_RIGID3D_CONVEX_WORLD_FAILURE_INVALID_STATE, -1, -1);
    if (!ball_rigid3d_convex_constraint_world_config_validate(config))
        return record_failure(world, result,
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_INVALID_CONFIG, -1, -1);
    if (!ball_rigid3d_convex_constraint_world_validate(world))
        return record_failure(world, result,
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_INVALID_WORLD, -1, -1);
    if (world->topology_locked && world->contact_cache.frame_initialized &&
        frame <= world->contact_cache.current_frame)
        return record_failure(world, result,
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_FRAME_ORDER, -1, -1);
    BallGjkShape3D shapes[BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES];
    BallCollisionConvexBroadphaseProxy3D proxies[
        BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES];
    for (int i = 0; i < world->body_count; ++i) {
        const BallRigid3DConvexWorldBodyRef* ref = &world->bodies[i];
        if (!body_ref_shape(ref, &shapes[i]))
            return record_failure(world, result,
                BALL_RIGID3D_CONVEX_WORLD_FAILURE_SHAPE_BUILD,
                ref->body->id, -1);
        proxies[i] = (BallCollisionConvexBroadphaseProxy3D){
            .source_index = i,
            .body_id = ref->body->id,
            .is_static = ref->body->is_static,
            .shape = shapes[i],
        };
    }
    BallCollisionConvexBroadphaseConfig3D broadphase_config =
        ball_collision_convex_broadphase_3d_default_config();
    broadphase_config.pair_capacity = config->broadphase_pair_capacity;
    broadphase_config.aabb_padding_m = config->broadphase_aabb_padding_m;
    BallCollisionConvexBroadphaseSet3D broadphase;
    if (!ball_collision_convex_broadphase_3d_discover(
            proxies, world->body_count, &broadphase_config, &broadphase)) {
        apply_broadphase_result(&result, &broadphase.result);
        return record_failure(world, result,
            broadphase.result.failure_kind ==
                    BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_PAIR_CAPACITY
                ? BALL_RIGID3D_CONVEX_WORLD_FAILURE_BROADPHASE_CAPACITY
                : BALL_RIGID3D_CONVEX_WORLD_FAILURE_BROADPHASE_BUILD,
            broadphase.result.failure_body_a_id,
            broadphase.result.failure_body_b_id);
    }
    apply_broadphase_result(&result, &broadphase.result);
    ContactCandidate candidates[BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS];
    int candidate_count = 0;
    for (int pair_index = 0; pair_index < broadphase.pair_count; ++pair_index) {
            const int a = broadphase.pairs[pair_index].source_a_index;
            const int b = broadphase.pairs[pair_index].source_b_index;
            const BallRigid3DConvexWorldBodyRef* ref_a = &world->bodies[a];
            const BallRigid3DConvexWorldBodyRef* ref_b = &world->bodies[b];
            BallConvexPenetrationResult3D penetration;
            if (!ball_convex_penetration_3d(&shapes[a], &shapes[b],
                    config->penetration_direction_limit, &penetration))
                return record_failure(world, result,
                    BALL_RIGID3D_CONVEX_WORLD_FAILURE_PENETRATION_QUERY,
                    ref_a->body->id, ref_b->body->id);
            if (!ball_convex_penetration_result_3d_validate(&penetration))
                return record_failure(world, result,
                    BALL_RIGID3D_CONVEX_WORLD_FAILURE_PENETRATION_QUERY,
                    ref_a->body->id, ref_b->body->id);
            if (penetration.kind == BALL_CONVEX_PENETRATION_3D_SEPARATED) {
                ++result.separated_pairs;
                continue;
            }
            if (penetration.kind == BALL_CONVEX_PENETRATION_3D_TOUCHING) {
                ++result.touching_pairs;
                continue;
            }
            if (penetration.kind == BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT) {
                ++result.iteration_limit_pairs;
                return record_failure(world, result,
                    BALL_RIGID3D_CONVEX_WORLD_FAILURE_PENETRATION_ITERATION_LIMIT,
                    ref_a->body->id, ref_b->body->id);
            }
            if (penetration.kind != BALL_CONVEX_PENETRATION_3D_OVERLAP)
                return record_failure(world, result,
                    BALL_RIGID3D_CONVEX_WORLD_FAILURE_PENETRATION_KIND,
                    ref_a->body->id, ref_b->body->id);
            ++result.overlap_pairs;
            if (penetration.penetration_depth_m <= config->minimum_penetration_depth_m) {
                ++result.shallow_overlap_skips;
                continue;
            }
            if (candidate_count >= BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS) {
                result.capacity_exceeded = true;
                return record_failure(world, result,
                    BALL_RIGID3D_CONVEX_WORLD_FAILURE_CONSTRAINT_CAPACITY,
                    ref_a->body->id, ref_b->body->id);
            }
            ContactCandidate* candidate = &candidates[candidate_count++];
            candidate->body_a_index = a;
            candidate->body_b_index = b;
            candidate->penetration = penetration;
            if (!ball_convex_support_manifold_3d(
                    &shapes[a], &shapes[b], &penetration, &candidate->manifold))
                return record_failure(world, result,
                    BALL_RIGID3D_CONVEX_WORLD_FAILURE_MANIFOLD_BUILD,
                    ref_a->body->id, ref_b->body->id);
            const BallRigid3DConvexManifoldSolverConfig solver_config =
                pair_config(config, ref_a->body, ref_b->body,
                    &shapes[a], &shapes[b]);
            if (!ball_rigid3d_convex_manifold_solver_config_validate(&solver_config))
                return record_failure(world, result,
                    BALL_RIGID3D_CONVEX_WORLD_FAILURE_PAIR_CONFIG,
                    ref_a->body->id, ref_b->body->id);
    }
    int ordering_failure_body_a_id = -1;
    int ordering_failure_body_b_id = -1;
    if (!order_contact_candidates(world, candidates, candidate_count,
            config->penetration_direction_limit,
            &ordering_failure_body_a_id, &ordering_failure_body_b_id))
        return record_failure(world, result,
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_MANIFOLD_BUILD,
            ordering_failure_body_a_id, ordering_failure_body_b_id);
    populate_constraint_graph(world, candidates, candidate_count, &result);

    /* Prepare against scratch state so cache bindings and warm-start impulses
     * commit together. A failure on a later pair leaves the live world intact. */
    BallRigid3DContactCache scratch_cache = world->contact_cache;
    BallRigidBody3D scratch_bodies[BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES];
    for (int i = 0; i < world->body_count; ++i)
        scratch_bodies[i] = *world->bodies[i].body;
    if (!ball_rigid3d_contact_cache_advance(&scratch_cache, frame))
        return record_failure(world, result,
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_CACHE_ADVANCE, -1, -1);
    memset(world->constraints, 0, sizeof(world->constraints));
    world->constraint_count = 0;
    world->prepared_config = *config;
    for (int i = 0; i < candidate_count; ++i) {
        const ContactCandidate* source = &candidates[i];
        BallRigid3DConvexWorldConstraint* destination = &world->constraints[i];
        destination->body_a_index = source->body_a_index;
        destination->body_b_index = source->body_b_index;
        destination->penetration = source->penetration;
        destination->manifold = source->manifold;
        BallRigidBody3D* body_a = &scratch_bodies[source->body_a_index];
        BallRigidBody3D* body_b = &scratch_bodies[source->body_b_index];
        const BallRigid3DConvexManifoldSolverConfig solver_config =
            pair_config(config, body_a, body_b,
                &shapes[source->body_a_index], &shapes[source->body_b_index]);
        BallRigid3DConvexSolverPrepareFailure prepare_failure_kind =
            BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_NONE;
        if (!ball_rigid3d_convex_manifold_solver_prepare_diagnostic(body_a, body_b,
                &destination->manifold, &scratch_cache, frame,
                &solver_config, &destination->prepared_solver,
                &prepare_failure_kind)) {
            result.solver_prepare_failure = prepare_failure_kind;
            if (prepare_failure_kind == BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_BODY_A)
                result.solver_body_validation_failure =
                    ball_rigid_body_validation_failure_3d(body_a);
            else if (prepare_failure_kind == BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_BODY_B)
                result.solver_body_validation_failure =
                    ball_rigid_body_validation_failure_3d(body_b);
            memset(world->constraints, 0, sizeof(world->constraints));
            return record_failure(world, result,
                BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_PREPARE,
                body_a->id, body_b->id);
        }
        result.manifold_points += destination->manifold.point_count;
        if (destination->manifold.feature_kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A ||
            destination->manifold.feature_kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B)
            ++result.face_manifolds;
        else if (destination->manifold.feature_kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE)
            ++result.edge_manifolds;
        else ++result.fallback_manifolds;
    }
    for (int i = 0; i < candidate_count; ++i) {
        BallRigid3DConvexWorldConstraint* constraint = &world->constraints[i];
        if (!ball_rigid3d_convex_manifold_solver_apply_warm_start(
                &constraint->prepared_solver)) {
            const int body_a_id = scratch_bodies[constraint->body_a_index].id;
            const int body_b_id = scratch_bodies[constraint->body_b_index].id;
            memset(world->constraints, 0, sizeof(world->constraints));
            return record_failure(world, result,
                BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_WARM_START,
                body_a_id, body_b_id);
        }
    }
    for (int i = 0; i < world->body_count; ++i) {
        world->bodies[i].body->velocity_mps = scratch_bodies[i].velocity_mps;
        world->bodies[i].body->angular_velocity_radps =
            scratch_bodies[i].angular_velocity_radps;
    }
    world->contact_cache = scratch_cache;
    world->constraint_count = candidate_count;
    for (int i = 0; i < world->constraint_count; ++i) {
        BallRigid3DConvexPreparedManifold* prepared =
            &world->constraints[i].prepared_solver;
        prepared->body_a = world->bodies[world->constraints[i].body_a_index].body;
        prepared->body_b = world->bodies[world->constraints[i].body_b_index].body;
        prepared->cache = &world->contact_cache;
    }
    result.constraints_prepared = candidate_count;
    world->last_result = result;
    world->topology_locked = true;
    world->prepared = true;
    return ball_rigid3d_convex_constraint_world_validate(world);
}

bool ball_rigid3d_convex_constraint_world_solve_prepared(
    BallRigid3DConvexConstraintWorld* world, BallRigid3DConvexWorldResult* out_result) {
    if (world == NULL) return false;
    if (out_result == NULL || !world->prepared)
        return record_failure(world, world->last_result,
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_INVALID_STATE, -1, -1);
    if (!ball_rigid3d_convex_constraint_world_validate(world))
        return record_failure(world, world->last_result,
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_INVALID_WORLD, -1, -1);
    BallRigid3DConvexWorldResult result = world->last_result;
    result.failure_kind = BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE;
    result.failure_body_a_id = -1;
    result.failure_body_b_id = -1;
    for (int pass = 0; pass < world->prepared_config.solve_passes; ++pass) {
        if ((pass & 1) == 0) {
            for (int i = 0; i < world->constraint_count; ++i)
                if (!ball_rigid3d_convex_manifold_solver_iterate(
                        &world->constraints[i].prepared_solver))
                    return record_failure(world, result,
                        BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_ITERATE,
                        world->bodies[world->constraints[i].body_a_index].body->id,
                        world->bodies[world->constraints[i].body_b_index].body->id);
        } else {
            for (int i = world->constraint_count - 1; i >= 0; --i)
                if (!ball_rigid3d_convex_manifold_solver_iterate(
                        &world->constraints[i].prepared_solver))
                    return record_failure(world, result,
                        BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_ITERATE,
                        world->bodies[world->constraints[i].body_a_index].body->id,
                        world->bodies[world->constraints[i].body_b_index].body->id);
        }
        ++result.solve_passes_completed;
        result.constraint_iterations += world->constraint_count;
    }
    for (int i = 0; i < world->constraint_count; ++i) {
        BallRigid3DConvexManifoldSolverResult pair_result;
        if (!ball_rigid3d_convex_manifold_solver_finish(
                &world->constraints[i].prepared_solver, &pair_result))
            return record_failure(world, result,
                BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_FINISH,
                world->bodies[world->constraints[i].body_a_index].body->id,
                world->bodies[world->constraints[i].body_b_index].body->id);
        aggregate_solver_result(&result, &pair_result);
    }
    world->prepared = false;
    world->constraint_count = 0;
    memset(world->constraints, 0, sizeof(world->constraints));
    world->last_result = result;
    *out_result = result;
    return ball_rigid3d_convex_constraint_world_validate(world);
}

bool ball_rigid3d_convex_constraint_world_step(
    BallRigid3DConvexConstraintWorld* world, unsigned long frame,
    const BallRigid3DConvexWorldConfig* config,
    BallRigid3DConvexWorldResult* out_result) {
    return ball_rigid3d_convex_constraint_world_prepare(world, frame, config) &&
        ball_rigid3d_convex_constraint_world_solve_prepared(world, out_result);
}

bool ball_rigid3d_convex_constraint_world_result_validate(
    const BallRigid3DConvexWorldResult* result) {
    if (result == NULL || result->failure_kind < BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE ||
        result->failure_kind > BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_FINISH ||
        result->solver_prepare_failure < BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_NONE ||
        result->solver_prepare_failure > BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_FINAL_STATE ||
        result->solver_body_validation_failure < BALL_RIGID_BODY_3D_VALIDATION_NONE ||
        result->solver_body_validation_failure >
            BALL_RIGID_BODY_3D_VALIDATION_DYNAMIC_INVERSE_INERTIA ||
        result->body_count < 0 ||
        result->body_count > BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES ||
        result->candidate_pairs < 0 || result->candidate_pairs > 28 ||
        result->static_static_skips < 0 || result->broadphase_aabb_tests < 0 ||
        result->broadphase_rejected_pairs < 0 || result->broadphase_candidates < 0 ||
        result->broadphase_high_water_mark < 0 ||
        result->broadphase_pair_capacity < 0 ||
        result->broadphase_pair_capacity > BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PAIRS ||
        result->separated_pairs < 0 ||
        result->touching_pairs < 0 || result->shallow_overlap_skips < 0 ||
        result->iteration_limit_pairs < 0 || result->overlap_pairs < 0 ||
        result->constraints_prepared < 0 ||
        result->constraints_prepared > BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS ||
        result->constraints_solved < 0 ||
        result->constraints_solved > result->constraints_prepared ||
        result->constrained_bodies < 0 || result->constrained_bodies > result->body_count ||
        result->unconstrained_dynamic_bodies < 0 ||
        result->unconstrained_dynamic_bodies > result->body_count ||
        result->constraint_islands < 0 ||
        result->constraint_islands > result->constrained_bodies ||
        result->anchored_constraint_islands < 0 ||
        result->unanchored_constraint_islands < 0 ||
        result->static_anchor_bodies < 0 ||
        result->static_anchor_bodies > result->constrained_bodies ||
        result->max_constraints_per_body < 0 ||
        result->max_constraints_per_body > result->constraints_prepared ||
        result->solve_passes_completed < 0 || result->solve_passes_completed > 64 ||
        result->constraint_iterations < 0 || result->manifold_points < 0 ||
        result->face_manifolds < 0 || result->edge_manifolds < 0 ||
        result->fallback_manifolds < 0 || result->response_constraints < 0 ||
        result->response_constraints > result->constraints_solved ||
        result->friction_constraints < 0 ||
        result->friction_constraints > result->constraints_solved ||
        result->warm_started_points < 0 || result->warm_started_tangent_points < 0 ||
        result->exact_cache_matches < 0 || result->anchor_cache_matches < 0 ||
        result->new_cache_points < 0 || result->cache_scale_resets < 0 ||
        result->cache_scale_resets > result->constraints_solved ||
        result->sticking_points < 0 ||
        result->sliding_points < 0 || result->friction_clamped_points < 0)
        return false;
    if (result->static_static_skips + result->broadphase_aabb_tests >
            result->candidate_pairs ||
        (result->failure_kind != BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_PREPARE &&
            result->solver_prepare_failure !=
                BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_NONE) ||
        ((result->solver_prepare_failure ==
                BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_BODY_A ||
             result->solver_prepare_failure ==
                BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_BODY_B) !=
            (result->solver_body_validation_failure !=
                BALL_RIGID_BODY_3D_VALIDATION_NONE)) ||
        result->broadphase_rejected_pairs + result->broadphase_candidates !=
            result->broadphase_aabb_tests ||
        result->broadphase_high_water_mark != result->broadphase_candidates ||
        (result->failure_kind != BALL_RIGID3D_CONVEX_WORLD_FAILURE_BROADPHASE_CAPACITY &&
            result->broadphase_candidates > result->broadphase_pair_capacity) ||
        result->separated_pairs + result->touching_pairs + result->overlap_pairs +
            result->iteration_limit_pairs > result->broadphase_candidates ||
        result->shallow_overlap_skips > result->overlap_pairs ||
        result->constraints_prepared > result->overlap_pairs - result->shallow_overlap_skips ||
        result->face_manifolds + result->edge_manifolds + result->fallback_manifolds !=
            result->constraints_prepared ||
        result->manifold_points < result->constraints_prepared ||
        result->manifold_points >
            BALL_CONVEX_MANIFOLD_3D_MAX_POINTS * result->constraints_prepared ||
        result->constraint_iterations !=
            result->constraints_prepared * result->solve_passes_completed ||
        result->anchored_constraint_islands + result->unanchored_constraint_islands !=
            result->constraint_islands ||
        (result->constraints_prepared == 0 &&
            (result->constrained_bodies != 0 || result->constraint_islands != 0 ||
             result->static_anchor_bodies != 0 || result->max_constraints_per_body != 0)) ||
        (result->failure_kind == BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE &&
            result->body_count >= 2 &&
            (result->candidate_pairs != result->body_count * (result->body_count - 1) / 2 ||
             result->broadphase_pair_capacity < 1 ||
             result->static_static_skips + result->broadphase_aabb_tests !=
                result->candidate_pairs ||
             result->separated_pairs + result->touching_pairs +
                    result->overlap_pairs + result->iteration_limit_pairs !=
                result->broadphase_candidates)) ||
        (result->constraints_prepared > 0 &&
            (result->constrained_bodies < 2 || result->constraint_islands < 1 ||
             result->max_constraints_per_body < 1)))
        return false;
    const double values[] = {
        result->solved_impulse_kg_mps,
        result->solved_tangent_impulse_kg_mps,
        result->max_penetration_depth_m,
        result->max_closing_speed_after_mps,
        result->max_tangent_speed_after_mps,
        result->max_friction_cone_utilization,
        result->total_position_correction_m,
        result->minimum_contact_anchor_scale,
        result->maximum_contact_anchor_scale,
    };
    for (size_t i = 0; i < sizeof(values) / sizeof(values[0]); ++i)
        if (!isfinite(values[i]) || values[i] < 0.0) return false;
    return result->max_friction_cone_utilization <= 1.0 + 1.0e-7 &&
        ((result->constraints_solved == 0 &&
            result->minimum_contact_anchor_scale == 0.0 &&
            result->maximum_contact_anchor_scale == 0.0) ||
         (result->constraints_solved > 0 &&
            result->minimum_contact_anchor_scale > 0.0 &&
            result->maximum_contact_anchor_scale >=
                result->minimum_contact_anchor_scale));
}

const char* ball_rigid3d_convex_constraint_world_failure_name(
    BallRigid3DConvexWorldFailureKind failure_kind) {
    switch (failure_kind) {
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_INVALID_STATE: return "invalid_state";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_INVALID_CONFIG: return "invalid_config";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_INVALID_WORLD: return "invalid_world";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_FRAME_ORDER: return "frame_order";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_SHAPE_BUILD: return "shape_build";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_BROADPHASE_BUILD:
            return "broadphase_build";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_BROADPHASE_CAPACITY:
            return "broadphase_capacity";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_PENETRATION_QUERY: return "penetration_query";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_PENETRATION_ITERATION_LIMIT:
            return "penetration_iteration_limit";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_PENETRATION_KIND:
            return "penetration_kind";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_MANIFOLD_BUILD: return "manifold_build";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_CONSTRAINT_CAPACITY:
            return "constraint_capacity";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_PAIR_CONFIG: return "pair_config";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_CACHE_ADVANCE: return "cache_advance";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_PREPARE: return "solver_prepare";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_WARM_START:
            return "solver_warm_start";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_ITERATE: return "solver_iterate";
        case BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_FINISH: return "solver_finish";
    }
    return "unknown";
}

bool ball_rigid3d_convex_constraint_world_result_write(
    const BallRigid3DConvexWorldResult* result, char* buffer, size_t buffer_size) {
    if (!ball_rigid3d_convex_constraint_world_result_validate(result) ||
        buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_world frame=%lu bodies=%d failure=%s solver_prepare_detail=%s solver_body_detail=%s failure_pair=%d:%d candidates=%d static_skips=%d broadphase_tests=%d broadphase_rejected=%d broadphase_candidates=%d broadphase_high_water=%d broadphase_capacity=%d separated=%d touching=%d shallow=%d iteration_limit=%d overlaps=%d prepared=%d solved=%d constrained_bodies=%d unconstrained_dynamic=%d islands=%d anchored_islands=%d unanchored_islands=%d static_anchors=%d max_degree=%d passes=%d iterations=%d points=%d face=%d edge=%d fallback=%d responses=%d friction=%d warm=%d warm_tangent=%d exact=%d anchor=%d new=%d scale_resets=%d scale_min=%.6f scale_max=%.6f stick=%d slide=%d clamped=%d capacity_exceeded=%d impulse=%.6f tangent_impulse=%.6f depth=%.6f closing_after=%.6f tangent_after=%.6f cone=%.6f correction=%.6f",
        result->frame, result->body_count,
        ball_rigid3d_convex_constraint_world_failure_name(result->failure_kind),
        ball_rigid3d_convex_solver_prepare_failure_name(result->solver_prepare_failure),
        ball_rigid_body_validation_failure_name_3d(
            result->solver_body_validation_failure),
        result->failure_body_a_id, result->failure_body_b_id,
        result->candidate_pairs,
        result->static_static_skips, result->broadphase_aabb_tests,
        result->broadphase_rejected_pairs, result->broadphase_candidates,
        result->broadphase_high_water_mark, result->broadphase_pair_capacity,
        result->separated_pairs, result->touching_pairs,
        result->shallow_overlap_skips, result->iteration_limit_pairs,
        result->overlap_pairs, result->constraints_prepared,
        result->constraints_solved, result->constrained_bodies,
        result->unconstrained_dynamic_bodies, result->constraint_islands,
        result->anchored_constraint_islands,
        result->unanchored_constraint_islands, result->static_anchor_bodies,
        result->max_constraints_per_body, result->solve_passes_completed,
        result->constraint_iterations, result->manifold_points,
        result->face_manifolds, result->edge_manifolds, result->fallback_manifolds,
        result->response_constraints, result->friction_constraints,
        result->warm_started_points, result->warm_started_tangent_points,
        result->exact_cache_matches, result->anchor_cache_matches,
        result->new_cache_points, result->cache_scale_resets,
        result->minimum_contact_anchor_scale,
        result->maximum_contact_anchor_scale,
        result->sticking_points, result->sliding_points,
        result->friction_clamped_points, result->capacity_exceeded ? 1 : 0,
        result->solved_impulse_kg_mps, result->solved_tangent_impulse_kg_mps,
        result->max_penetration_depth_m, result->max_closing_speed_after_mps,
        result->max_tangent_speed_after_mps,
        result->max_friction_cone_utilization,
        result->total_position_correction_m);
    return written >= 0 && (size_t)written < buffer_size;
}
