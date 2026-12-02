#include "physics/rigid3d/rigid_convex_ccd_response_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <string.h>

typedef struct ResponseEvent {
    int pair_index;
    int body_a_index;
    int body_b_index;
    double sample_fraction;
    double closing_speed_mps;
    bool is_reentry;
    BallConvexSupportManifold3D manifold;
} ResponseEvent;

typedef struct ResponseSelectionDiagnostics {
    int nonclosing_skips;
    int reentry_queries;
    int reentry_contacts;
    int reentry_sampled_contact_recoveries;
    int reentry_no_separation;
    int reentry_no_contact;
    int reentry_fallbacks;
    int reentry_separation_samples;
    int interval_rescue_count;
    int interval_rescue_intervals;
    int interval_rescue_queries;
    BallRigid3DConvexCcdReentryFailure reentry_failure;
    BallRigid3DConvexCcdShadowFallback reentry_fallback;
    int failed_body_a_id;
    int failed_body_b_id;
} ResponseSelectionDiagnostics;

static bool finite_vec(BallCollisionVec3 value) {
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static BallCollisionVec3 rotate_inverse(
    BallCollisionQuat3D orientation, BallCollisionVec3 value) {
    const double length = sqrt(orientation.w*orientation.w +
        orientation.x*orientation.x + orientation.y*orientation.y +
        orientation.z*orientation.z);
    const BallCollisionQuat3D q = {orientation.w/length,
        orientation.x/length, orientation.y/length, orientation.z/length};
    const BallCollisionQuat3D inverse = {q.w, -q.x, -q.y, -q.z};
    const BallCollisionQuat3D pure = {0.0, value.x, value.y, value.z};
    const BallCollisionQuat3D rotated = quat_mul(quat_mul(inverse, pure), q);
    return ball_collision_vec3(rotated.x, rotated.y, rotated.z);
}

static BallCollisionVec3 velocity_at_point(
    const BallRigidBody3D* body, BallCollisionVec3 point_m) {
    return ball_collision_geometry_vec3_add(body->velocity_mps,
        ball_collision_geometry_vec3_cross(body->angular_velocity_radps,
            ball_collision_geometry_vec3_sub(point_m, body->position_m)));
}

static double event_closing_speed(
    const BallRigidBody3D* body_a,
    const BallRigidBody3D* body_b,
    const BallConvexSupportManifold3D* manifold) {
    double maximum = -INFINITY;
    for (int i = 0; i < manifold->point_count; ++i) {
        const BallCollisionVec3 relative = ball_collision_geometry_vec3_sub(
            velocity_at_point(body_a, manifold->points[i].point_m),
            velocity_at_point(body_b, manifold->points[i].point_m));
        const double closing = ball_collision_geometry_vec3_dot(
            relative, manifold->normal_from_a_to_b);
        if (closing > maximum) maximum = closing;
    }
    return maximum;
}

static double kinetic_energy(const BallRigidBody3D* bodies, int body_count) {
    double total = 0.0;
    for (int i = 0; i < body_count; ++i) {
        const BallRigidBody3D* body = &bodies[i];
        if (body->is_static) continue;
        const double speed2 = ball_collision_geometry_vec3_dot(
            body->velocity_mps, body->velocity_mps);
        const BallCollisionVec3 local_angular = rotate_inverse(
            body->orientation, body->angular_velocity_radps);
        const BallCollisionVec3 angular2 = ball_collision_vec3(
            local_angular.x * local_angular.x,
            local_angular.y * local_angular.y,
            local_angular.z * local_angular.z);
        total += 0.5 * body->mass_kg * speed2 + 0.5 * (
            body->inertia_kg_m2.x * angular2.x +
            body->inertia_kg_m2.y * angular2.y +
            body->inertia_kg_m2.z * angular2.z);
    }
    return total;
}

static BallCollisionVec3 linear_momentum(
    const BallRigidBody3D* bodies, int body_count) {
    BallCollisionVec3 total = ball_collision_vec3(0.0, 0.0, 0.0);
    for (int i = 0; i < body_count; ++i)
        if (!bodies[i].is_static)
            total = ball_collision_geometry_vec3_add(total,
                ball_collision_geometry_vec3_scale(
                    bodies[i].velocity_mps, bodies[i].mass_kg));
    return total;
}

static void init_failure_result(
    BallRigid3DConvexCcdResponseResult* result,
    BallRigid3DConvexCcdResponseFailure failure,
    double dt_s) {
    memset(result, 0, sizeof(*result));
    result->kind = BALL_RIGID3D_CONVEX_CCD_RESPONSE_INVALID;
    result->failure_kind = failure;
    result->failed_body_a_id = -1;
    result->failed_body_b_id = -1;
    result->earliest_toi_fraction = 1.0;
    result->requested_dt_s = isfinite(dt_s) && dt_s >= 0.0 ? dt_s : 0.0;
    result->remaining_dt_s = result->requested_dt_s;
}

static bool fail_response(
    BallRigid3DConvexCcdResponseResult* out,
    BallRigid3DConvexCcdResponseFailure failure,
    double dt_s) {
    if (out != NULL) init_failure_result(out, failure, dt_s);
    return false;
}

static int find_body_index(
    const BallRigidBody3D* bodies, int body_count, int id) {
    for (int i = 0; i < body_count; ++i)
        if (bodies[i].id == id) return i;
    return -1;
}

static bool advance_motion(
    BallRigidBody3D* bodies, int body_count, double dt_s,
    int* out_orientation_integrations) {
    for (int i = 0; i < body_count; ++i) {
        if (!bodies[i].is_static) {
            bodies[i].position_m = ball_collision_geometry_vec3_add(
                bodies[i].position_m,
                ball_collision_geometry_vec3_scale(bodies[i].velocity_mps, dt_s));
            if (dt_s > 0.0 && ball_collision_geometry_vec3_length(
                    bodies[i].angular_velocity_radps) > 0.0) {
                if (!ball_rigid_body_integrate_orientation_3d(
                        &bodies[i], dt_s)) return false;
                if (out_orientation_integrations != NULL)
                    ++*out_orientation_integrations;
            }
        }
    }
    return true;
}

static bool event_solver_config(
    const BallRigidBody3D* body_a,
    const BallRigidBody3D* body_b,
    const BallCollisionConvexHull3D* hull_a,
    const BallCollisionConvexHull3D* hull_b,
    const BallRigid3DConvexCcdResponseConfig* config,
    BallRigid3DConvexManifoldSolverConfig* out_solver) {
    *out_solver = config->solver;
    if (config->combine_body_materials) {
        out_solver->restitution = fmax(
            body_a->material.restitution, body_b->material.restitution);
        out_solver->friction_coefficient = sqrt(
            body_a->material.friction * body_b->material.friction);
        out_solver->enable_friction = out_solver->friction_coefficient > 0.0;
    }
    if (config->derive_contact_anchor_scale) {
        BallGjkShape3D shape_a;
        BallGjkShape3D shape_b;
        double length_a_m = 0.0;
        double length_b_m = 0.0;
        if (!ball_rigid3d_body_gjk_shape(body_a, hull_a, &shape_a) ||
            !ball_rigid3d_body_gjk_shape(body_b, hull_b, &shape_b) ||
            !ball_gjk_shape_3d_characteristic_length_m(&shape_a, &length_a_m) ||
            !ball_gjk_shape_3d_characteristic_length_m(&shape_b, &length_b_m))
            return false;
        out_solver->contact_anchor_scale = fmin(length_a_m, length_b_m);
    }
    return ball_rigid3d_convex_manifold_solver_config_validate(out_solver);
}

static bool build_frames(
    const BallRigidBody3D* bodies,
    const BallRigid3DConvexCcdResponseBodyRef* refs,
    int body_count,
    double dt_s,
    BallRigid3DConvexCcdBodyFrame* frames) {
    for (int i = 0; i < body_count; ++i) {
        BallRigidBody3D end = bodies[i];
        if (!end.is_static) {
            end.position_m = ball_collision_geometry_vec3_add(end.position_m,
                ball_collision_geometry_vec3_scale(end.velocity_mps, dt_s));
            if (!ball_rigid_body_integrate_orientation_3d(&end, dt_s))
                return false;
        }
        if (!ball_rigid3d_convex_ccd_body_frame_init(
                &bodies[i], &end, refs[i].hull, &frames[i])) return false;
    }
    return true;
}

static bool select_actionable_event(
    const BallRigid3DConvexCcdShadowWorldResult* world,
    const BallRigid3DConvexCcdBodyFrame* frames,
    const BallRigid3DConvexCcdShadowConfig* shadow_config,
    const BallRigidBody3D* bodies,
    int body_count,
    double remaining_dt_s,
    double closing_epsilon,
    ResponseEvent* out_event,
    ResponseSelectionDiagnostics* out_diagnostics) {
    ResponseEvent selected = {.pair_index = -1};
    ResponseSelectionDiagnostics diagnostics = {
        .failed_body_a_id = -1,
        .failed_body_b_id = -1,
    };
    for (int i = 0; i < world->evaluated_pair_count; ++i) {
        const BallRigid3DConvexCcdShadowResult* pair = &world->pairs[i];
        if (!pair->toi_manifold_valid) continue;
        const int a = find_body_index(bodies, body_count, pair->body_a_id);
        const int b = find_body_index(bodies, body_count, pair->body_b_id);
        if (a < 0 || b < 0) return false;
        double fraction = pair->kind ==
                BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT
            ? 0.0 : pair->manifold_sample_fraction;
        BallConvexSupportManifold3D manifold = pair->toi_manifold;
        BallRigidBody3D sampled_a = bodies[a];
        BallRigidBody3D sampled_b = bodies[b];
        if (!sampled_a.is_static)
            sampled_a.position_m = ball_collision_geometry_vec3_add(
                sampled_a.position_m, ball_collision_geometry_vec3_scale(
                    sampled_a.velocity_mps, remaining_dt_s * fraction));
        if (!sampled_a.is_static && !ball_rigid_body_integrate_orientation_3d(
                &sampled_a, remaining_dt_s * fraction)) return false;
        if (!sampled_b.is_static)
            sampled_b.position_m = ball_collision_geometry_vec3_add(
                sampled_b.position_m, ball_collision_geometry_vec3_scale(
                    sampled_b.velocity_mps, remaining_dt_s * fraction));
        if (!sampled_b.is_static && !ball_rigid_body_integrate_orientation_3d(
                &sampled_b, remaining_dt_s * fraction)) return false;
        double closing = event_closing_speed(
            &sampled_a, &sampled_b, &pair->toi_manifold);
        if (!isfinite(closing)) return false;
        if (pair->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT &&
            closing <= closing_epsilon) {
            ++diagnostics.nonclosing_skips;
            ++diagnostics.reentry_queries;
            BallRigid3DConvexCcdReentryResult reentry;
            if (!ball_rigid3d_convex_ccd_reentry_query(
                    &frames[a], &frames[b], shadow_config, &reentry)) {
                diagnostics.reentry_failure = reentry.failure_kind;
                diagnostics.failed_body_a_id = pair->body_a_id;
                diagnostics.failed_body_b_id = pair->body_b_id;
                *out_diagnostics = diagnostics;
                return false;
            }
            diagnostics.reentry_separation_samples +=
                reentry.separation_samples;
            if (reentry.kind !=
                    BALL_RIGID3D_CONVEX_CCD_REENTRY_NO_SEPARATION) {
                if (reentry.shadow.cast.interval_rescue_used)
                    ++diagnostics.interval_rescue_count;
                diagnostics.interval_rescue_intervals +=
                    reentry.shadow.cast.interval_rescue_intervals;
                diagnostics.interval_rescue_queries +=
                    reentry.shadow.cast.interval_rescue_queries;
            }
            if (reentry.kind ==
                    BALL_RIGID3D_CONVEX_CCD_REENTRY_NO_SEPARATION) {
                ++diagnostics.reentry_no_separation;
                continue;
            }
            if (reentry.kind == BALL_RIGID3D_CONVEX_CCD_REENTRY_NO_CONTACT) {
                ++diagnostics.reentry_no_contact;
                continue;
            }
            if (reentry.kind == BALL_RIGID3D_CONVEX_CCD_REENTRY_FALLBACK) {
                ++diagnostics.reentry_fallbacks;
                diagnostics.reentry_fallback = reentry.shadow.fallback_kind;
                diagnostics.failed_body_a_id = pair->body_a_id;
                diagnostics.failed_body_b_id = pair->body_b_id;
                *out_diagnostics = diagnostics;
                return false;
            }
            ++diagnostics.reentry_contacts;
            if (reentry.sampled_contact_recovery_used)
                ++diagnostics.reentry_sampled_contact_recoveries;
            fraction = reentry.contact_fraction;
            manifold = reentry.manifold;
            sampled_a = bodies[a];
            sampled_b = bodies[b];
            if (!sampled_a.is_static)
                sampled_a.position_m = ball_collision_geometry_vec3_add(
                    sampled_a.position_m, ball_collision_geometry_vec3_scale(
                        sampled_a.velocity_mps, remaining_dt_s * fraction));
            if (!sampled_a.is_static && !ball_rigid_body_integrate_orientation_3d(
                    &sampled_a, remaining_dt_s * fraction)) return false;
            if (!sampled_b.is_static)
                sampled_b.position_m = ball_collision_geometry_vec3_add(
                    sampled_b.position_m, ball_collision_geometry_vec3_scale(
                        sampled_b.velocity_mps, remaining_dt_s * fraction));
            if (!sampled_b.is_static && !ball_rigid_body_integrate_orientation_3d(
                    &sampled_b, remaining_dt_s * fraction)) return false;
            closing = event_closing_speed(&sampled_a, &sampled_b, &manifold);
            if (!isfinite(closing)) return false;
            if (closing <= closing_epsilon) continue;
        }
        if (selected.pair_index < 0 || fraction < selected.sample_fraction) {
            selected.pair_index = i;
            selected.body_a_index = a;
            selected.body_b_index = b;
            selected.sample_fraction = fraction;
            selected.closing_speed_mps = closing;
            selected.is_reentry = pair->kind ==
                BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT;
            selected.manifold = manifold;
        }
    }
    *out_event = selected;
    *out_diagnostics = diagnostics;
    return true;
}

BallRigid3DConvexCcdResponseConfig
ball_rigid3d_convex_ccd_response_default_config(void) {
    BallRigid3DConvexCcdResponseConfig result = {
        .shadow = ball_rigid3d_convex_ccd_shadow_world_default_config(),
        .solver = ball_rigid3d_convex_manifold_solver_default_config(),
        .combine_body_materials = false,
        .derive_contact_anchor_scale = true,
        .maximum_subevents = BALL_RIGID3D_CONVEX_CCD_RESPONSE_MAX_SUBEVENTS,
        .minimum_remaining_time_s = 1.0e-9,
        .initial_contact_closing_epsilon_mps = 1.0e-7,
        .maximum_kinetic_energy_growth_j = 1.0e-8,
    };
    result.solver.enable_friction = false;
    result.solver.friction_coefficient = 0.0;
    result.solver.position_slop_m = 0.0;
    result.solver.position_correction_fraction = 0.0;
    result.solver.max_position_correction_m = 0.0;
    return result;
}

bool ball_rigid3d_convex_ccd_response_config_validate(
    const BallRigid3DConvexCcdResponseConfig* config) {
    return config != NULL &&
        ball_rigid3d_convex_ccd_shadow_world_config_validate(&config->shadow) &&
        ball_rigid3d_convex_manifold_solver_config_validate(&config->solver) &&
        config->maximum_subevents >= 1 &&
        config->maximum_subevents <= BALL_RIGID3D_CONVEX_CCD_RESPONSE_MAX_SUBEVENTS &&
        isfinite(config->minimum_remaining_time_s) &&
        config->minimum_remaining_time_s > 0.0 &&
        isfinite(config->initial_contact_closing_epsilon_mps) &&
        config->initial_contact_closing_epsilon_mps >= 0.0 &&
        isfinite(config->maximum_kinetic_energy_growth_j) &&
        config->maximum_kinetic_energy_growth_j >= 0.0;
}

const char* ball_rigid3d_convex_ccd_response_kind_name(
    BallRigid3DConvexCcdResponseKind kind) {
    switch (kind) {
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_INVALID: return "invalid";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_NO_ACTION: return "no_action";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FALLBACK: return "fallback";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_COMMITTED: return "committed";
    }
    return "unknown";
}

const char* ball_rigid3d_convex_ccd_response_failure_name(
    BallRigid3DConvexCcdResponseFailure failure) {
    switch (failure) {
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_INVALID_ARGUMENT: return "invalid_argument";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_INVALID_CONFIG: return "invalid_config";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_BODY_COUNT: return "body_count";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_BODY_REF: return "body_ref";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_DUPLICATE_BODY_ID: return "duplicate_body_id";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_CACHE: return "cache";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_FRAME_BUILD: return "frame_build";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SHADOW_WORLD: return "shadow_world";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_REENTRY_QUERY: return "reentry_query";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_REENTRY_FALLBACK: return "reentry_fallback";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SUBEVENT_LIMIT: return "subevent_limit";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SOLVER_PREPARE: return "solver_prepare";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SOLVER_WARM_START: return "solver_warm_start";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SOLVER_ITERATE: return "solver_iterate";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SOLVER_FINISH: return "solver_finish";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_POST_VALIDATE: return "post_validate";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_ENERGY_GROWTH: return "energy_growth";
        case BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_RESULT_VALIDATION: return "result_validation";
    }
    return "unknown";
}

bool ball_rigid3d_convex_ccd_response_result_validate(
    const BallRigid3DConvexCcdResponseResult* result) {
    if (result == NULL || result->kind < BALL_RIGID3D_CONVEX_CCD_RESPONSE_INVALID ||
        result->kind > BALL_RIGID3D_CONVEX_CCD_RESPONSE_COMMITTED ||
        result->failure_kind < BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_NONE ||
        result->failure_kind > BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_RESULT_VALIDATION ||
        result->shadow_failure_kind < BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_NONE ||
        result->shadow_failure_kind > BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_RESULT_VALIDATION ||
        result->reentry_failure_kind < BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_NONE ||
        result->reentry_failure_kind > BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_RESULT_VALIDATION ||
        result->solver_prepare_failure < BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_NONE ||
        result->solver_prepare_failure > BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_FINAL_STATE ||
        result->fallback_kind < BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE ||
        result->fallback_kind > BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_EXHAUSTED ||
        result->body_count < 0 || result->body_count > BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES ||
        result->shadow_world_queries < 0 || result->shadow_pair_queries < 0 ||
        result->interval_rescue_count < 0 ||
        result->interval_rescue_intervals < 0 ||
        result->interval_rescue_queries < 0 ||
        result->subevents_processed < 0 ||
        result->subevents_processed > BALL_RIGID3D_CONVEX_CCD_RESPONSE_MAX_SUBEVENTS ||
        result->nonclosing_initial_contacts_skipped < 0 ||
        result->reentry_queries < 0 || result->reentry_contacts < 0 ||
        result->reentry_sampled_contact_recoveries < 0 ||
        result->reentry_sampled_contact_recoveries > result->reentry_contacts ||
        result->reentry_no_separation < 0 || result->reentry_no_contact < 0 ||
        result->reentry_fallbacks < 0 || result->reentry_separation_samples < 0 ||
        result->reentry_contacts + result->reentry_no_separation +
            result->reentry_no_contact + result->reentry_fallbacks >
            result->reentry_queries ||
        result->endpoint_misses_recovered < 0 || result->manifolds_solved < 0 ||
        result->manifold_points_solved < 0 || result->solver_iterations < 0 ||
        result->response_constraints < 0 || result->friction_constraints < 0 ||
        result->orientation_integrations < 0 ||
        result->orientation_integrations_deferred < 0 ||
        result->orientation_integrations_deferred > result->body_count ||
        !isfinite(result->requested_dt_s) || result->requested_dt_s < 0.0 ||
        !isfinite(result->consumed_dt_s) || result->consumed_dt_s < 0.0 ||
        !isfinite(result->remaining_dt_s) || result->remaining_dt_s < 0.0 ||
        result->consumed_dt_s > result->requested_dt_s + 1.0e-12 ||
        result->remaining_dt_s > result->requested_dt_s + 1.0e-12 ||
        !isfinite(result->earliest_toi_fraction) || result->earliest_toi_fraction < 0.0 ||
        result->earliest_toi_fraction > 1.0 || !isfinite(result->latest_event_time_s) ||
        !isfinite(result->solved_impulse_kg_mps) ||
        !isfinite(result->solved_tangent_impulse_kg_mps) ||
        !isfinite(result->max_closing_speed_before_mps) ||
        !isfinite(result->max_closing_speed_after_mps) ||
        !isfinite(result->initial_kinetic_energy_j) ||
        !isfinite(result->final_kinetic_energy_j) ||
        !isfinite(result->kinetic_energy_delta_j) ||
        !finite_vec(result->initial_linear_momentum_kg_mps) ||
        !finite_vec(result->final_linear_momentum_kg_mps)) return false;
    if (result->failure_kind != BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_NONE)
        return result->kind == BALL_RIGID3D_CONVEX_CCD_RESPONSE_INVALID &&
            !result->cache_committed && result->body_count == 0 &&
            result->subevents_processed == 0 && result->consumed_dt_s == 0.0 &&
            result->remaining_dt_s == result->requested_dt_s;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_RESPONSE_INVALID || result->body_count < 2)
        return false;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_RESPONSE_COMMITTED)
        return result->cache_committed && result->subevents_processed > 0 &&
            result->manifolds_solved == result->subevents_processed &&
            result->response_constraints <= result->manifolds_solved &&
            result->remaining_dt_s <= 1.0e-12 &&
            fabs(result->consumed_dt_s - result->requested_dt_s) <= 1.0e-12;
    return !result->cache_committed && result->subevents_processed == 0 &&
        result->consumed_dt_s == 0.0 &&
        result->remaining_dt_s == result->requested_dt_s &&
        ((result->kind == BALL_RIGID3D_CONVEX_CCD_RESPONSE_FALLBACK) ==
         (result->fallback_kind != BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE));
}

bool ball_rigid3d_convex_ccd_response_step(
    const BallRigid3DConvexCcdResponseBodyRef* body_refs,
    int body_count,
    BallRigid3DContactCache* contact_cache,
    unsigned long frame,
    double dt_s,
    const BallRigid3DConvexCcdResponseConfig* config,
    BallRigid3DConvexCcdResponseResult* out_result) {
    if (out_result == NULL) return false;
    if (body_refs == NULL || contact_cache == NULL || !isfinite(dt_s) || !(dt_s > 0.0))
        return fail_response(out_result,
            BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_INVALID_ARGUMENT, dt_s);
    if (!ball_rigid3d_convex_ccd_response_config_validate(config))
        return fail_response(out_result,
            BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_INVALID_CONFIG, dt_s);
    if (body_count < 2 || body_count > BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES)
        return fail_response(out_result,
            BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_BODY_COUNT, dt_s);
    if (!ball_rigid3d_contact_cache_validate(contact_cache))
        return fail_response(out_result,
            BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_CACHE, dt_s);
    BallRigidBody3D scratch[BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES];
    for (int i = 0; i < body_count; ++i) {
        if (body_refs[i].body == NULL ||
            !ball_rigid_body_validate_3d(body_refs[i].body) ||
            (body_refs[i].hull != NULL &&
             !ball_collision_convex_hull_3d_validate(body_refs[i].hull)))
            return fail_response(out_result,
                BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_BODY_REF, dt_s);
        for (int j = 0; j < i; ++j)
            if (body_refs[i].body == body_refs[j].body ||
                body_refs[i].body->id == body_refs[j].body->id)
                return fail_response(out_result,
                    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_DUPLICATE_BODY_ID, dt_s);
        scratch[i] = *body_refs[i].body;
    }
    BallRigid3DContactCache scratch_cache = *contact_cache;
    BallRigid3DConvexCcdResponseResult result = {
        .kind = BALL_RIGID3D_CONVEX_CCD_RESPONSE_NO_ACTION,
        .failure_kind = BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_NONE,
        .failed_body_a_id = -1,
        .failed_body_b_id = -1,
        .body_count = body_count,
        .requested_dt_s = dt_s,
        .remaining_dt_s = dt_s,
        .earliest_toi_fraction = 1.0,
        .initial_kinetic_energy_j = kinetic_energy(scratch, body_count),
        .initial_linear_momentum_kg_mps = linear_momentum(scratch, body_count),
    };
    result.final_kinetic_energy_j = result.initial_kinetic_energy_j;
    result.final_linear_momentum_kg_mps = result.initial_linear_momentum_kg_mps;
    while (result.remaining_dt_s > config->minimum_remaining_time_s) {
        BallRigid3DConvexCcdBodyFrame frames[BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES];
        if (!build_frames(scratch, body_refs, body_count, result.remaining_dt_s, frames))
            return fail_response(out_result,
                BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_FRAME_BUILD, dt_s);
        BallRigid3DConvexCcdShadowWorldResult shadow;
        if (!ball_rigid3d_convex_ccd_shadow_world_run(
                frames, body_count, &config->shadow, &shadow)) {
            init_failure_result(out_result,
                BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SHADOW_WORLD, dt_s);
            out_result->shadow_failure_kind = shadow.failure_kind;
            out_result->failed_body_a_id = shadow.failed_body_a_id;
            out_result->failed_body_b_id = shadow.failed_body_b_id;
            return false;
        }
        ++result.shadow_world_queries;
        result.shadow_pair_queries += shadow.evaluated_pair_count;
        result.interval_rescue_count += shadow.interval_rescue_count;
        result.interval_rescue_intervals += shadow.interval_rescue_intervals;
        result.interval_rescue_queries += shadow.interval_rescue_queries;
        result.endpoint_misses_recovered += shadow.endpoint_miss_recovered_count;
        if (shadow.fallback_count > 0) {
            result.kind = BALL_RIGID3D_CONVEX_CCD_RESPONSE_FALLBACK;
            for (int i = 0; i < shadow.evaluated_pair_count; ++i)
                if (shadow.pairs[i].kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK) {
                    result.fallback_kind = shadow.pairs[i].fallback_kind;
                    result.failed_body_a_id = shadow.pairs[i].body_a_id;
                    result.failed_body_b_id = shadow.pairs[i].body_b_id;
                    break;
                }
            if (!ball_rigid3d_convex_ccd_response_result_validate(&result))
                return fail_response(out_result,
                    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_RESULT_VALIDATION, dt_s);
            *out_result = result;
            return true;
        }
        ResponseEvent event;
        ResponseSelectionDiagnostics selection;
        if (!select_actionable_event(&shadow, frames, &config->shadow.pair,
                scratch, body_count,
                result.remaining_dt_s,
                config->initial_contact_closing_epsilon_mps,
                &event, &selection)) {
            if (selection.reentry_failure !=
                    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_NONE ||
                selection.reentry_fallbacks > 0) {
                init_failure_result(out_result,
                    selection.reentry_fallbacks > 0
                        ? BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_REENTRY_FALLBACK
                        : BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_REENTRY_QUERY,
                    dt_s);
                out_result->reentry_failure_kind = selection.reentry_failure;
                out_result->fallback_kind = selection.reentry_fallback;
                out_result->interval_rescue_count =
                    selection.interval_rescue_count;
                out_result->interval_rescue_intervals =
                    selection.interval_rescue_intervals;
                out_result->interval_rescue_queries =
                    selection.interval_rescue_queries;
                out_result->failed_body_a_id = selection.failed_body_a_id;
                out_result->failed_body_b_id = selection.failed_body_b_id;
                return false;
            }
            return fail_response(out_result,
                BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_POST_VALIDATE, dt_s);
        }
        result.nonclosing_initial_contacts_skipped +=
            selection.nonclosing_skips;
        result.reentry_queries += selection.reentry_queries;
        result.reentry_contacts += selection.reentry_contacts;
        result.reentry_sampled_contact_recoveries +=
            selection.reentry_sampled_contact_recoveries;
        result.reentry_no_separation += selection.reentry_no_separation;
        result.reentry_no_contact += selection.reentry_no_contact;
        result.reentry_fallbacks += selection.reentry_fallbacks;
        result.reentry_separation_samples +=
            selection.reentry_separation_samples;
        result.interval_rescue_count += selection.interval_rescue_count;
        result.interval_rescue_intervals += selection.interval_rescue_intervals;
        result.interval_rescue_queries += selection.interval_rescue_queries;
        if (event.pair_index < 0) {
            if (result.subevents_processed == 0) {
                if (!ball_rigid3d_convex_ccd_response_result_validate(&result))
                    return fail_response(out_result,
                        BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_RESULT_VALIDATION, dt_s);
                *out_result = result;
                return true;
            }
            if (!advance_motion(scratch, body_count, result.remaining_dt_s,
                    &result.orientation_integrations))
                return fail_response(out_result,
                    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_POST_VALIDATE, dt_s);
            result.consumed_dt_s += result.remaining_dt_s;
            result.remaining_dt_s = 0.0;
            break;
        }
        if (result.subevents_processed >= config->maximum_subevents) {
            init_failure_result(out_result,
                BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SUBEVENT_LIMIT, dt_s);
            out_result->failed_body_a_id =
                shadow.pairs[event.pair_index].body_a_id;
            out_result->failed_body_b_id =
                shadow.pairs[event.pair_index].body_b_id;
            return false;
        }
        const BallRigid3DConvexCcdShadowResult* pair = &shadow.pairs[event.pair_index];
        const double advance_dt = result.remaining_dt_s * event.sample_fraction;
        if (!advance_motion(scratch, body_count, advance_dt,
                &result.orientation_integrations))
            return fail_response(out_result,
                BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_POST_VALIDATE, dt_s);
        result.consumed_dt_s += advance_dt;
        result.remaining_dt_s -= advance_dt;
        if ((pair->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT ||
             event.is_reentry) &&
            event.sample_fraction < result.earliest_toi_fraction)
            result.earliest_toi_fraction = event.sample_fraction;
        result.latest_event_time_s = result.consumed_dt_s;
        BallRigid3DConvexPreparedManifold prepared;
        BallRigid3DConvexManifoldSolverConfig event_config;
        if (!event_solver_config(
                &scratch[event.body_a_index], &scratch[event.body_b_index],
                body_refs[event.body_a_index].hull,
                body_refs[event.body_b_index].hull,
                config, &event_config)) {
            init_failure_result(out_result,
                BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SOLVER_PREPARE, dt_s);
            out_result->solver_prepare_failure =
                BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_CONFIG;
            out_result->failed_body_a_id = pair->body_a_id;
            out_result->failed_body_b_id = pair->body_b_id;
            return false;
        }
        BallRigid3DConvexSolverPrepareFailure prepare_failure =
            BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_NONE;
        if (!ball_rigid3d_convex_manifold_solver_prepare_diagnostic(
                &scratch[event.body_a_index], &scratch[event.body_b_index],
                &event.manifold, &scratch_cache, frame, &event_config,
                &prepared, &prepare_failure)) {
            init_failure_result(out_result,
                BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SOLVER_PREPARE, dt_s);
            out_result->solver_prepare_failure = prepare_failure;
            out_result->failed_body_a_id = pair->body_a_id;
            out_result->failed_body_b_id = pair->body_b_id;
            return false;
        }
        if (!ball_rigid3d_convex_manifold_solver_apply_warm_start(&prepared)) {
            init_failure_result(out_result,
                BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SOLVER_WARM_START, dt_s);
            out_result->failed_body_a_id = pair->body_a_id;
            out_result->failed_body_b_id = pair->body_b_id;
            return false;
        }
        while (prepared.result.velocity_iterations < event_config.velocity_iterations)
            if (!ball_rigid3d_convex_manifold_solver_iterate(&prepared)) {
                init_failure_result(out_result,
                    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SOLVER_ITERATE, dt_s);
                out_result->failed_body_a_id = pair->body_a_id;
                out_result->failed_body_b_id = pair->body_b_id;
                return false;
            }
        BallRigid3DConvexManifoldSolverResult solved;
        if (!ball_rigid3d_convex_manifold_solver_finish(&prepared, &solved)) {
            init_failure_result(out_result,
                BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SOLVER_FINISH, dt_s);
            out_result->failed_body_a_id = pair->body_a_id;
            out_result->failed_body_b_id = pair->body_b_id;
            return false;
        }
        ++result.subevents_processed;
        ++result.manifolds_solved;
        result.manifold_points_solved += solved.point_count;
        result.solver_iterations += solved.velocity_iterations;
        if (solved.response_applied) ++result.response_constraints;
        if (solved.friction_applied) ++result.friction_constraints;
        result.solved_impulse_kg_mps += solved.solved_impulse_kg_mps;
        result.solved_tangent_impulse_kg_mps += solved.solved_tangent_impulse_kg_mps;
        if (solved.max_closing_speed_before_mps > result.max_closing_speed_before_mps)
            result.max_closing_speed_before_mps = solved.max_closing_speed_before_mps;
        if (solved.max_closing_speed_after_mps > result.max_closing_speed_after_mps)
            result.max_closing_speed_after_mps = solved.max_closing_speed_after_mps;
    }
    if (result.subevents_processed == 0)
        return fail_response(out_result,
            BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_RESULT_VALIDATION, dt_s);
    if (result.remaining_dt_s > 0.0) {
        if (!advance_motion(scratch, body_count, result.remaining_dt_s,
                &result.orientation_integrations))
            return fail_response(out_result,
                BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_POST_VALIDATE, dt_s);
        result.consumed_dt_s += result.remaining_dt_s;
        result.remaining_dt_s = 0.0;
    }
    for (int i = 0; i < body_count; ++i)
        if (!ball_rigid_body_validate_3d(&scratch[i]))
            return fail_response(out_result,
                BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_POST_VALIDATE, dt_s);
    if (!ball_rigid3d_contact_cache_validate(&scratch_cache))
        return fail_response(out_result,
            BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_POST_VALIDATE, dt_s);
    result.final_kinetic_energy_j = kinetic_energy(scratch, body_count);
    result.kinetic_energy_delta_j =
        result.final_kinetic_energy_j - result.initial_kinetic_energy_j;
    result.final_linear_momentum_kg_mps = linear_momentum(scratch, body_count);
    if (result.kinetic_energy_delta_j > config->maximum_kinetic_energy_growth_j)
        return fail_response(out_result,
            BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_ENERGY_GROWTH, dt_s);
    result.kind = BALL_RIGID3D_CONVEX_CCD_RESPONSE_COMMITTED;
    result.cache_committed = true;
    if (!ball_rigid3d_convex_ccd_response_result_validate(&result))
        return fail_response(out_result,
            BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_RESULT_VALIDATION, dt_s);
    for (int i = 0; i < body_count; ++i) *body_refs[i].body = scratch[i];
    *contact_cache = scratch_cache;
    *out_result = result;
    return true;
}
