#include "physics/rigid3d/rigid_convex_ccd_runtime_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <string.h>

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

static double kinetic_energy(const BallRigidBody3D* bodies, int body_count) {
    double result = 0.0;
    for (int i = 0; i < body_count; ++i) {
        const BallRigidBody3D* body = &bodies[i];
        if (body->is_static) continue;
        const double linear2 = ball_collision_geometry_vec3_dot(
            body->velocity_mps, body->velocity_mps);
        const BallCollisionVec3 local_angular = rotate_inverse(
            body->orientation, body->angular_velocity_radps);
        result += 0.5 * body->mass_kg * linear2 + 0.5 * (
            body->inertia_kg_m2.x * local_angular.x * local_angular.x +
            body->inertia_kg_m2.y * local_angular.y * local_angular.y +
            body->inertia_kg_m2.z * local_angular.z * local_angular.z);
    }
    return result;
}

static BallCollisionVec3 linear_momentum(
    const BallRigidBody3D* bodies, int body_count) {
    BallCollisionVec3 result = ball_collision_vec3(0.0, 0.0, 0.0);
    for (int i = 0; i < body_count; ++i)
        if (!bodies[i].is_static)
            result = ball_collision_geometry_vec3_add(result,
                ball_collision_geometry_vec3_scale(
                    bodies[i].velocity_mps, bodies[i].mass_kg));
    return result;
}

static void initialize_failure(
    BallRigid3DConvexCcdRuntimeResult* result,
    BallRigid3DConvexCcdRuntimeFailure failure,
    unsigned long frame,
    double dt_s) {
    memset(result, 0, sizeof(*result));
    result->kind = BALL_RIGID3D_CONVEX_CCD_RUNTIME_INVALID;
    result->failure_kind = failure;
    result->failed_body_a_id = -1;
    result->failed_body_b_id = -1;
    result->frame = frame;
    result->dt_s = isfinite(dt_s) && dt_s >= 0.0 ? dt_s : 0.0;
}

static bool fail_runtime(
    BallRigid3DConvexCcdRuntimeResult* out_result,
    BallRigid3DConvexCcdRuntimeFailure failure,
    unsigned long frame,
    double dt_s) {
    if (out_result != NULL) initialize_failure(out_result, failure, frame, dt_s);
    return false;
}

static bool build_discrete_world(
    BallRigidBody3D* bodies,
    const BallRigid3DConvexCcdResponseBodyRef* source_refs,
    int body_count,
    const BallRigid3DContactCache* cache,
    BallRigid3DConvexConstraintWorld* out_world) {
    ball_rigid3d_convex_constraint_world_init(out_world);
    out_world->contact_cache = *cache;
    for (int i = 0; i < body_count; ++i)
        if (!ball_rigid3d_convex_constraint_world_add_body(
                out_world, &bodies[i], source_refs[i].hull)) return false;
    return ball_rigid3d_convex_constraint_world_validate(out_world);
}

BallRigid3DConvexCcdRuntimeConfig
ball_rigid3d_convex_ccd_runtime_default_config(void) {
    BallRigid3DConvexCcdRuntimeConfig result = {
        .enable_ccd = true,
        .enable_gravity = true,
        .fallback_to_endpoint_discrete = true,
        .gravity_mps2 = {0.0, -9.81, 0.0},
        .maximum_angular_step_rad = 0.25,
        .maximum_collision_energy_growth_j = 1.0e-6,
        .response = ball_rigid3d_convex_ccd_response_default_config(),
        .discrete_world = ball_rigid3d_convex_constraint_world_default_config(),
    };
    result.response.combine_body_materials = true;
    /* The final discrete pass runs after a conservative CCD event.  Remove
     * the remaining correction fraction here so its residual is bounded by
     * the solver's explicit slop, without changing the shared world default. */
    result.discrete_world.pair_solver.position_correction_fraction = 1.0;
    return result;
}

bool ball_rigid3d_convex_ccd_runtime_config_validate(
    const BallRigid3DConvexCcdRuntimeConfig* config) {
    return config != NULL && finite_vec(config->gravity_mps2) &&
        isfinite(config->maximum_angular_step_rad) &&
        config->maximum_angular_step_rad > 0.0 &&
        config->maximum_angular_step_rad <= 3.141592653589793 &&
        isfinite(config->maximum_collision_energy_growth_j) &&
        config->maximum_collision_energy_growth_j >= 0.0 &&
        ball_rigid3d_convex_ccd_response_config_validate(&config->response) &&
        ball_rigid3d_convex_constraint_world_config_validate(
            &config->discrete_world);
}

const char* ball_rigid3d_convex_ccd_runtime_kind_name(
    BallRigid3DConvexCcdRuntimeKind kind) {
    switch (kind) {
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_INVALID: return "invalid";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_CCD_COMMITTED: return "ccd_committed";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_NO_ACTION: return "discrete_no_action";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_FALLBACK: return "discrete_fallback";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_ROTATION_GUARD: return "discrete_rotation_guard";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_DISABLED: return "discrete_disabled";
    }
    return "unknown";
}

const char* ball_rigid3d_convex_ccd_runtime_failure_name(
    BallRigid3DConvexCcdRuntimeFailure failure) {
    switch (failure) {
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_INVALID_ARGUMENT: return "invalid_argument";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_INVALID_CONFIG: return "invalid_config";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_BODY_COUNT: return "body_count";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_BODY_REF: return "body_ref";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_DUPLICATE_BODY: return "duplicate_body";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_CACHE: return "cache";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_FRAME_ORDER: return "frame_order";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_FORCE_INTEGRATION: return "force_integration";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_CCD_RESPONSE: return "ccd_response";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_UNHANDLED_FALLBACK: return "unhandled_fallback";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_POSITION_INTEGRATION: return "position_integration";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_ORIENTATION_INTEGRATION: return "orientation_integration";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_DISCRETE_WORLD_BUILD: return "discrete_world_build";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_DISCRETE_WORLD_STEP: return "discrete_world_step";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_POST_VALIDATE: return "post_validate";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_ENERGY_GROWTH: return "energy_growth";
        case BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_RESULT_VALIDATION: return "result_validation";
    }
    return "unknown";
}

bool ball_rigid3d_convex_ccd_runtime_result_validate(
    const BallRigid3DConvexCcdRuntimeResult* result) {
    if (result == NULL ||
        result->kind < BALL_RIGID3D_CONVEX_CCD_RUNTIME_INVALID ||
        result->kind > BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_DISABLED ||
        result->failure_kind < BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_NONE ||
        result->failure_kind > BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_RESULT_VALIDATION ||
        result->response_failure_kind <
            BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_NONE ||
        result->response_failure_kind >
            BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_RESULT_VALIDATION ||
        result->reentry_failure_kind <
            BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_NONE ||
        result->reentry_failure_kind >
            BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_RESULT_VALIDATION ||
        result->shadow_failure_kind <
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_NONE ||
        result->shadow_failure_kind >
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_RESULT_VALIDATION ||
        result->fallback_kind < BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE ||
        result->fallback_kind >
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_EXHAUSTED ||
        result->discrete_failure_kind < BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE ||
        result->discrete_failure_kind >
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_FINISH ||
        result->body_count < 0 ||
        result->body_count > BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES ||
        result->gravity_body_count < 0 || result->gravity_body_count > result->body_count ||
        result->orientation_body_count < 0 ||
        result->orientation_body_count > result->body_count ||
        result->ccd_subevents < 0 || result->interval_rescue_count < 0 ||
        result->interval_rescue_intervals < 0 ||
        result->interval_rescue_queries < 0 ||
        result->endpoint_misses_recovered < 0 ||
        result->nonclosing_initial_contacts_skipped < 0 ||
        result->reentry_queries < 0 || result->reentry_contacts < 0 ||
        result->reentry_sampled_contact_recoveries < 0 ||
        result->reentry_sampled_contact_recoveries > result->reentry_contacts ||
        result->reentry_no_separation < 0 || result->reentry_no_contact < 0 ||
        result->reentry_fallbacks < 0 || result->reentry_separation_samples < 0 ||
        result->discrete_constraints < 0 || result->discrete_manifold_points < 0 ||
        result->warm_started_points < 0 || !isfinite(result->dt_s) ||
        result->dt_s < 0.0 || !isfinite(result->maximum_angular_step_rad) ||
        !isfinite(result->initial_kinetic_energy_j) ||
        !isfinite(result->post_force_kinetic_energy_j) ||
        !isfinite(result->final_kinetic_energy_j) ||
        !isfinite(result->collision_energy_delta_j) ||
        !isfinite(result->maximum_penetration_depth_m) ||
        !finite_vec(result->initial_linear_momentum_kg_mps) ||
        !finite_vec(result->final_linear_momentum_kg_mps)) return false;
    if (result->failure_kind != BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_NONE)
        return result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_INVALID &&
            result->body_count == 0 && !result->cache_committed &&
            !result->endpoint_advanced && !result->orientation_integrated &&
            !result->discrete_finalized;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_INVALID ||
        result->body_count < 2 || !(result->dt_s > 0.0) ||
        !result->cache_committed || !result->orientation_integrated ||
        !result->discrete_finalized ||
        !ball_rigid3d_convex_constraint_world_result_validate(&result->discrete) ||
        result->discrete.failure_kind != BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE ||
        result->discrete.frame != result->frame ||
        result->discrete.body_count != result->body_count ||
        result->discrete_constraints != result->discrete.constraints_solved ||
        result->discrete_manifold_points != result->discrete.manifold_points ||
        result->warm_started_points != result->discrete.warm_started_points ||
        result->maximum_penetration_depth_m !=
            result->discrete.max_penetration_depth_m ||
        fabs(result->collision_energy_delta_j -
            (result->final_kinetic_energy_j -
             result->post_force_kinetic_energy_j)) > 1.0e-12)
        return false;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_CCD_COMMITTED)
        return result->ccd_attempted && result->ccd_committed &&
            !result->endpoint_advanced &&
            ball_rigid3d_convex_ccd_response_result_validate(&result->response) &&
            result->response.kind == BALL_RIGID3D_CONVEX_CCD_RESPONSE_COMMITTED &&
            result->ccd_subevents == result->response.subevents_processed &&
            result->interval_rescue_count ==
                result->response.interval_rescue_count &&
            result->interval_rescue_intervals ==
                result->response.interval_rescue_intervals &&
            result->interval_rescue_queries ==
                result->response.interval_rescue_queries &&
            result->endpoint_misses_recovered ==
                result->response.endpoint_misses_recovered &&
            result->nonclosing_initial_contacts_skipped ==
                result->response.nonclosing_initial_contacts_skipped &&
            result->reentry_queries == result->response.reentry_queries &&
            result->reentry_contacts == result->response.reentry_contacts &&
            result->reentry_sampled_contact_recoveries ==
                result->response.reentry_sampled_contact_recoveries &&
            result->reentry_no_separation == result->response.reentry_no_separation &&
            result->reentry_no_contact == result->response.reentry_no_contact &&
            result->reentry_fallbacks == result->response.reentry_fallbacks &&
            result->reentry_separation_samples ==
                result->response.reentry_separation_samples;
    if (result->ccd_committed || !result->endpoint_advanced) return false;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_FALLBACK)
        return result->ccd_attempted &&
            ball_rigid3d_convex_ccd_response_result_validate(&result->response) &&
            result->response.kind == BALL_RIGID3D_CONVEX_CCD_RESPONSE_FALLBACK &&
            result->fallback_kind == result->response.fallback_kind &&
            result->ccd_subevents == 0;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_NO_ACTION)
        return result->ccd_attempted &&
            ball_rigid3d_convex_ccd_response_result_validate(&result->response) &&
            result->response.kind == BALL_RIGID3D_CONVEX_CCD_RESPONSE_NO_ACTION &&
            result->fallback_kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE &&
            result->ccd_subevents == 0;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_ROTATION_GUARD)
        return !result->ccd_attempted;
    return result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_DISABLED &&
        !result->ccd_attempted;
}

bool ball_rigid3d_convex_ccd_runtime_step(
    const BallRigid3DConvexCcdResponseBodyRef* body_refs,
    int body_count,
    BallRigid3DContactCache* contact_cache,
    unsigned long frame,
    double dt_s,
    const BallRigid3DConvexCcdRuntimeConfig* config,
    BallRigid3DConvexCcdRuntimeResult* out_result) {
    if (out_result == NULL) return false;
    if (body_refs == NULL || contact_cache == NULL || !isfinite(dt_s) || !(dt_s > 0.0))
        return fail_runtime(out_result,
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_INVALID_ARGUMENT, frame, dt_s);
    if (!ball_rigid3d_convex_ccd_runtime_config_validate(config))
        return fail_runtime(out_result,
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_INVALID_CONFIG, frame, dt_s);
    if (body_count < 2 || body_count > BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES)
        return fail_runtime(out_result,
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_BODY_COUNT, frame, dt_s);
    if (!ball_rigid3d_contact_cache_validate(contact_cache))
        return fail_runtime(out_result,
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_CACHE, frame, dt_s);
    if (contact_cache->frame_initialized && frame <= contact_cache->current_frame)
        return fail_runtime(out_result,
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_FRAME_ORDER, frame, dt_s);

    BallRigidBody3D scratch[BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES];
    BallRigid3DConvexCcdResponseBodyRef scratch_refs[
        BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES];
    for (int i = 0; i < body_count; ++i) {
        if (body_refs[i].body == NULL ||
            !ball_rigid_body_validate_3d(body_refs[i].body) ||
            (body_refs[i].hull != NULL &&
             !ball_collision_convex_hull_3d_validate(body_refs[i].hull)))
            return fail_runtime(out_result,
                BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_BODY_REF, frame, dt_s);
        for (int j = 0; j < i; ++j)
            if (body_refs[i].body == body_refs[j].body ||
                body_refs[i].body->id == body_refs[j].body->id)
                return fail_runtime(out_result,
                    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_DUPLICATE_BODY,
                    frame, dt_s);
        scratch[i] = *body_refs[i].body;
        scratch_refs[i] = (BallRigid3DConvexCcdResponseBodyRef){
            &scratch[i], body_refs[i].hull};
    }
    BallRigid3DContactCache scratch_cache = *contact_cache;
    BallRigid3DConvexCcdRuntimeResult result = {
        .kind = BALL_RIGID3D_CONVEX_CCD_RUNTIME_INVALID,
        .failure_kind = BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_NONE,
        .failed_body_a_id = -1,
        .failed_body_b_id = -1,
        .body_count = body_count,
        .frame = frame,
        .dt_s = dt_s,
        .initial_kinetic_energy_j = kinetic_energy(scratch, body_count),
        .initial_linear_momentum_kg_mps = linear_momentum(scratch, body_count),
    };

    if (config->enable_gravity) {
        for (int i = 0; i < body_count; ++i) {
            if (scratch[i].is_static) continue;
            scratch[i].velocity_mps = ball_collision_geometry_vec3_add(
                scratch[i].velocity_mps,
                ball_collision_geometry_vec3_scale(config->gravity_mps2, dt_s));
            if (!ball_rigid_body_validate_3d(&scratch[i]))
                return fail_runtime(out_result,
                    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_FORCE_INTEGRATION,
                    frame, dt_s);
            ++result.gravity_body_count;
        }
    }
    result.post_force_kinetic_energy_j = kinetic_energy(scratch, body_count);

    double maximum_angular_step = 0.0;
    for (int i = 0; i < body_count; ++i) {
        if (scratch[i].is_static) continue;
        const double angular_step = dt_s * ball_collision_geometry_vec3_length(
            scratch[i].angular_velocity_radps);
        if (angular_step > maximum_angular_step) maximum_angular_step = angular_step;
    }
    result.maximum_angular_step_rad = maximum_angular_step;
    bool advance_endpoint = false;
    if (!config->enable_ccd) {
        result.kind = BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_DISABLED;
        advance_endpoint = true;
    } else if (maximum_angular_step > config->maximum_angular_step_rad) {
        if (!config->fallback_to_endpoint_discrete) {
            initialize_failure(out_result,
                BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_UNHANDLED_FALLBACK,
                frame, dt_s);
            out_result->maximum_angular_step_rad = maximum_angular_step;
            return false;
        }
        result.kind = BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_ROTATION_GUARD;
        advance_endpoint = true;
    } else {
        result.ccd_attempted = true;
        if (!ball_rigid3d_convex_ccd_response_step(
                scratch_refs, body_count, &scratch_cache, frame, dt_s,
                &config->response, &result.response)) {
            initialize_failure(out_result,
                BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_CCD_RESPONSE,
                frame, dt_s);
            out_result->response_failure_kind = result.response.failure_kind;
            out_result->reentry_failure_kind =
                result.response.reentry_failure_kind;
            out_result->shadow_failure_kind = result.response.shadow_failure_kind;
            out_result->fallback_kind = result.response.fallback_kind;
            out_result->interval_rescue_count =
                result.response.interval_rescue_count;
            out_result->interval_rescue_intervals =
                result.response.interval_rescue_intervals;
            out_result->interval_rescue_queries =
                result.response.interval_rescue_queries;
            out_result->reentry_sampled_contact_recoveries =
                result.response.reentry_sampled_contact_recoveries;
            out_result->failed_body_a_id = result.response.failed_body_a_id;
            out_result->failed_body_b_id = result.response.failed_body_b_id;
            return false;
        }
        result.ccd_subevents = result.response.subevents_processed;
        result.interval_rescue_count = result.response.interval_rescue_count;
        result.interval_rescue_intervals =
            result.response.interval_rescue_intervals;
        result.interval_rescue_queries =
            result.response.interval_rescue_queries;
        result.endpoint_misses_recovered = result.response.endpoint_misses_recovered;
        result.nonclosing_initial_contacts_skipped =
            result.response.nonclosing_initial_contacts_skipped;
        result.reentry_queries = result.response.reentry_queries;
        result.reentry_contacts = result.response.reentry_contacts;
        result.reentry_sampled_contact_recoveries =
            result.response.reentry_sampled_contact_recoveries;
        result.reentry_no_separation = result.response.reentry_no_separation;
        result.reentry_no_contact = result.response.reentry_no_contact;
        result.reentry_fallbacks = result.response.reentry_fallbacks;
        result.reentry_separation_samples =
            result.response.reentry_separation_samples;
        result.fallback_kind = result.response.fallback_kind;
        if (result.response.kind == BALL_RIGID3D_CONVEX_CCD_RESPONSE_COMMITTED) {
            result.kind = BALL_RIGID3D_CONVEX_CCD_RUNTIME_CCD_COMMITTED;
            result.ccd_committed = true;
        } else if (result.response.kind == BALL_RIGID3D_CONVEX_CCD_RESPONSE_NO_ACTION) {
            result.kind = BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_NO_ACTION;
            advance_endpoint = true;
        } else if (result.response.kind == BALL_RIGID3D_CONVEX_CCD_RESPONSE_FALLBACK &&
                config->fallback_to_endpoint_discrete) {
            result.kind = BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_FALLBACK;
            advance_endpoint = true;
        } else {
            initialize_failure(out_result,
                BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_UNHANDLED_FALLBACK,
                frame, dt_s);
            out_result->ccd_attempted = true;
            out_result->response_failure_kind = result.response.failure_kind;
            out_result->fallback_kind = result.response.fallback_kind;
            out_result->failed_body_a_id = result.response.failed_body_a_id;
            out_result->failed_body_b_id = result.response.failed_body_b_id;
            return false;
        }
    }

    if (advance_endpoint) {
        for (int i = 0; i < body_count; ++i) {
            if (scratch[i].is_static) continue;
            scratch[i].position_m = ball_collision_geometry_vec3_add(
                scratch[i].position_m,
                ball_collision_geometry_vec3_scale(scratch[i].velocity_mps, dt_s));
            if (!ball_rigid_body_validate_3d(&scratch[i]))
                return fail_runtime(out_result,
                    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_POSITION_INTEGRATION,
                    frame, dt_s);
        }
        result.endpoint_advanced = true;
    }

    for (int i = 0; i < body_count; ++i) {
        if (scratch[i].is_static) continue;
        if (result.ccd_committed) {
            const BallCollisionQuat3D before = body_refs[i].body->orientation;
            const BallCollisionQuat3D after = scratch[i].orientation;
            if (fabs(before.w-after.w) + fabs(before.x-after.x) +
                    fabs(before.y-after.y) + fabs(before.z-after.z) > 1.0e-12)
                ++result.orientation_body_count;
            continue;
        }
        if (ball_collision_geometry_vec3_length(
                scratch[i].angular_velocity_radps) > 0.0)
            ++result.orientation_body_count;
        if (!ball_rigid_body_integrate_orientation_3d(&scratch[i], dt_s))
            return fail_runtime(out_result,
                BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_ORIENTATION_INTEGRATION,
                frame, dt_s);
    }
    result.orientation_integrated = true;

    BallRigid3DConvexConstraintWorld discrete_world;
    if (!build_discrete_world(scratch, body_refs, body_count,
            &scratch_cache, &discrete_world))
        return fail_runtime(out_result,
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_DISCRETE_WORLD_BUILD,
            frame, dt_s);
    if (!ball_rigid3d_convex_constraint_world_step(
            &discrete_world, frame, &config->discrete_world, &result.discrete)) {
        initialize_failure(out_result,
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_DISCRETE_WORLD_STEP,
            frame, dt_s);
        out_result->discrete_failure_kind = discrete_world.last_result.failure_kind;
        out_result->failed_body_a_id = discrete_world.last_result.failure_body_a_id;
        out_result->failed_body_b_id = discrete_world.last_result.failure_body_b_id;
        return false;
    }
    result.discrete_finalized = true;
    result.discrete_constraints = result.discrete.constraints_solved;
    result.discrete_manifold_points = result.discrete.manifold_points;
    result.warm_started_points = result.discrete.warm_started_points;
    result.maximum_penetration_depth_m = result.discrete.max_penetration_depth_m;
    scratch_cache = discrete_world.contact_cache;

    for (int i = 0; i < body_count; ++i)
        if (!ball_rigid_body_validate_3d(&scratch[i]))
            return fail_runtime(out_result,
                BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_POST_VALIDATE,
                frame, dt_s);
    if (!ball_rigid3d_contact_cache_validate(&scratch_cache))
        return fail_runtime(out_result,
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_POST_VALIDATE,
            frame, dt_s);
    result.final_kinetic_energy_j = kinetic_energy(scratch, body_count);
    result.collision_energy_delta_j =
        result.final_kinetic_energy_j - result.post_force_kinetic_energy_j;
    result.final_linear_momentum_kg_mps = linear_momentum(scratch, body_count);
    if (result.collision_energy_delta_j >
            config->maximum_collision_energy_growth_j)
        return fail_runtime(out_result,
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_ENERGY_GROWTH,
            frame, dt_s);
    result.cache_committed = true;
    if (!ball_rigid3d_convex_ccd_runtime_result_validate(&result))
        return fail_runtime(out_result,
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_RESULT_VALIDATION,
            frame, dt_s);
    for (int i = 0; i < body_count; ++i) *body_refs[i].body = scratch[i];
    *contact_cache = scratch_cache;
    *out_result = result;
    return true;
}
