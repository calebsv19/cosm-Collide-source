#include "physics/rigid3d/rigid_convex_manifold_solver_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static BallCollisionQuat3D quat_normalize(BallCollisionQuat3D q) {
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    return length > 0.0
        ? (BallCollisionQuat3D){q.w/length, q.x/length, q.y/length, q.z/length}
        : ball_collision_quat3d_identity();
}

static BallCollisionVec3 quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionQuat3D n = quat_normalize(q);
    const BallCollisionQuat3D p = {0.0, v.x, v.y, v.z};
    const BallCollisionQuat3D c = {n.w, -n.x, -n.y, -n.z};
    const BallCollisionQuat3D r = quat_mul(quat_mul(n, p), c);
    return ball_collision_vec3(r.x, r.y, r.z);
}

static BallCollisionVec3 world_inverse_inertia_mul(
    const BallRigidBody3D* body, BallCollisionVec3 world_vector) {
    const BallCollisionQuat3D q = quat_normalize(body->orientation);
    const BallCollisionQuat3D inverse = {q.w, -q.x, -q.y, -q.z};
    const BallCollisionVec3 local = quat_rotate(inverse, world_vector);
    return quat_rotate(q, ball_collision_vec3(
        local.x * body->inverse_inertia.x,
        local.y * body->inverse_inertia.y,
        local.z * body->inverse_inertia.z));
}

static BallCollisionVec3 velocity_at_point(
    const BallRigidBody3D* body, BallCollisionVec3 offset) {
    return ball_collision_geometry_vec3_add(body->velocity_mps,
        ball_collision_geometry_vec3_cross(body->angular_velocity_radps, offset));
}

static BallCollisionVec3 relative_velocity_at_point(
    const BallRigidBody3D* body_a, const BallRigidBody3D* body_b,
    BallCollisionVec3 r_a, BallCollisionVec3 r_b) {
    return ball_collision_geometry_vec3_sub(
        velocity_at_point(body_a, r_a), velocity_at_point(body_b, r_b));
}

static double closing_speed(
    const BallRigidBody3D* body_a, const BallRigidBody3D* body_b,
    BallCollisionVec3 r_a, BallCollisionVec3 r_b, BallCollisionVec3 normal) {
    return ball_collision_geometry_vec3_dot(
        relative_velocity_at_point(body_a, body_b, r_a, r_b), normal);
}

static void apply_pair_impulse(
    BallRigidBody3D* body_a, BallRigidBody3D* body_b,
    BallCollisionVec3 r_a, BallCollisionVec3 r_b,
    BallCollisionVec3 impulse_applied_to_b) {
    if (ball_collision_geometry_vec3_length(impulse_applied_to_b) <= 0.0) return;
    const BallCollisionVec3 impulse_a =
        ball_collision_geometry_vec3_scale(impulse_applied_to_b, -1.0);
    const BallCollisionVec3 impulse_b = impulse_applied_to_b;
    body_a->velocity_mps = ball_collision_geometry_vec3_add(
        body_a->velocity_mps, ball_collision_geometry_vec3_scale(impulse_a, body_a->inverse_mass));
    body_b->velocity_mps = ball_collision_geometry_vec3_add(
        body_b->velocity_mps, ball_collision_geometry_vec3_scale(impulse_b, body_b->inverse_mass));
    body_a->angular_velocity_radps = ball_collision_geometry_vec3_add(
        body_a->angular_velocity_radps,
        world_inverse_inertia_mul(body_a, ball_collision_geometry_vec3_cross(r_a, impulse_a)));
    body_b->angular_velocity_radps = ball_collision_geometry_vec3_add(
        body_b->angular_velocity_radps,
        world_inverse_inertia_mul(body_b, ball_collision_geometry_vec3_cross(r_b, impulse_b)));
}

static void apply_normal_impulse(
    BallRigidBody3D* body_a, BallRigidBody3D* body_b,
    BallCollisionVec3 r_a, BallCollisionVec3 r_b,
    BallCollisionVec3 normal, double magnitude) {
    apply_pair_impulse(body_a, body_b, r_a, r_b,
        ball_collision_geometry_vec3_scale(normal, magnitude));
}

static double effective_mass_denominator(
    const BallRigidBody3D* body_a, const BallRigidBody3D* body_b,
    BallCollisionVec3 r_a, BallCollisionVec3 r_b, BallCollisionVec3 normal) {
    const BallCollisionVec3 ra_cross_n = ball_collision_geometry_vec3_cross(r_a, normal);
    const BallCollisionVec3 rb_cross_n = ball_collision_geometry_vec3_cross(r_b, normal);
    return body_a->inverse_mass + body_b->inverse_mass +
        ball_collision_geometry_vec3_dot(
            ball_collision_geometry_vec3_cross(
                world_inverse_inertia_mul(body_a, ra_cross_n), r_a), normal) +
        ball_collision_geometry_vec3_dot(
            ball_collision_geometry_vec3_cross(
                world_inverse_inertia_mul(body_b, rb_cross_n), r_b), normal);
}

static bool tangent_basis(BallCollisionVec3 normal,
    BallCollisionVec3* out_tangent_1, BallCollisionVec3* out_tangent_2) {
    const double ax = fabs(normal.x), ay = fabs(normal.y), az = fabs(normal.z);
    BallCollisionVec3 reference = ball_collision_vec3(1.0, 0.0, 0.0);
    if (ay <= ax && ay <= az) reference = ball_collision_vec3(0.0, 1.0, 0.0);
    else if (az <= ax && az <= ay) reference = ball_collision_vec3(0.0, 0.0, 1.0);
    if (!ball_collision_geometry_vec3_normalize(
            ball_collision_geometry_vec3_cross(normal, reference), out_tangent_1)) return false;
    return ball_collision_geometry_vec3_normalize(
        ball_collision_geometry_vec3_cross(normal, *out_tangent_1), out_tangent_2);
}

static double effective_mass_coupling(
    const BallRigidBody3D* body_a, const BallRigidBody3D* body_b,
    BallCollisionVec3 r_a, BallCollisionVec3 r_b,
    BallCollisionVec3 impulse_axis, BallCollisionVec3 velocity_axis) {
    const BallCollisionVec3 angular_a = world_inverse_inertia_mul(
        body_a, ball_collision_geometry_vec3_cross(r_a, impulse_axis));
    const BallCollisionVec3 angular_b = world_inverse_inertia_mul(
        body_b, ball_collision_geometry_vec3_cross(r_b, impulse_axis));
    const BallCollisionVec3 response = ball_collision_geometry_vec3_add(
        ball_collision_geometry_vec3_scale(impulse_axis,
            body_a->inverse_mass + body_b->inverse_mass),
        ball_collision_geometry_vec3_add(
            ball_collision_geometry_vec3_cross(angular_a, r_a),
            ball_collision_geometry_vec3_cross(angular_b, r_b)));
    return ball_collision_geometry_vec3_dot(response, velocity_axis);
}

static BallCollisionVec3 project_to_tangent(BallCollisionVec3 value, BallCollisionVec3 normal) {
    return ball_collision_geometry_vec3_sub(value,
        ball_collision_geometry_vec3_scale(normal,
            ball_collision_geometry_vec3_dot(value, normal)));
}

static BallCollisionVec3 clamp_vector_length(BallCollisionVec3 value, double maximum) {
    const double length = ball_collision_geometry_vec3_length(value);
    if (!(length > maximum) || !(length > 0.0)) return value;
    return ball_collision_geometry_vec3_scale(value, maximum / length);
}

BallRigid3DConvexManifoldSolverConfig ball_rigid3d_convex_manifold_solver_default_config(void) {
    return (BallRigid3DConvexManifoldSolverConfig){
        .velocity_iterations = 8,
        .restitution = 0.0,
        .restitution_velocity_threshold_mps = 0.5,
        .warm_start_factor = 1.0,
        .contact_anchor_scale = 1.0,
        .enable_friction = false,
        .friction_coefficient = 0.0,
        .tangent_speed_epsilon_mps = 0.001,
        .position_slop_m = 0.001,
        .position_correction_fraction = 0.80,
        .max_position_correction_m = 0.02,
        .enable_angular_position_correction = false,
        .max_angular_position_correction_rad = 0.05,
    };
}

static bool apply_orientation_delta(
    BallRigidBody3D* body, BallCollisionVec3 rotation_vector) {
    const double angle = ball_collision_geometry_vec3_length(rotation_vector);
    if (!(angle > 1.0e-15)) return true;
    const double half = 0.5 * angle;
    const double scale = sin(half) / angle;
    const BallCollisionQuat3D delta = {
        cos(half), rotation_vector.x * scale,
        rotation_vector.y * scale, rotation_vector.z * scale};
    body->orientation = quat_normalize(quat_mul(delta, body->orientation));
    return isfinite(body->orientation.w) && isfinite(body->orientation.x) &&
        isfinite(body->orientation.y) && isfinite(body->orientation.z);
}

bool ball_rigid3d_convex_manifold_solver_config_validate(
    const BallRigid3DConvexManifoldSolverConfig* config) {
    return config != NULL && config->velocity_iterations >= 1 && config->velocity_iterations <= 64 &&
        isfinite(config->restitution) && config->restitution >= 0.0 && config->restitution <= 1.0 &&
        isfinite(config->restitution_velocity_threshold_mps) &&
        config->restitution_velocity_threshold_mps >= 0.0 &&
        isfinite(config->warm_start_factor) && config->warm_start_factor >= 0.0 &&
        config->warm_start_factor <= 1.0 &&
        isfinite(config->contact_anchor_scale) && config->contact_anchor_scale > 0.0 &&
        isfinite(config->position_slop_m) &&
        isfinite(config->friction_coefficient) && config->friction_coefficient >= 0.0 &&
        isfinite(config->tangent_speed_epsilon_mps) && config->tangent_speed_epsilon_mps >= 0.0 &&
        config->position_slop_m >= 0.0 && isfinite(config->position_correction_fraction) &&
        config->position_correction_fraction >= 0.0 && config->position_correction_fraction <= 1.0 &&
        isfinite(config->max_position_correction_m) && config->max_position_correction_m >= 0.0 &&
        isfinite(config->max_angular_position_correction_rad) &&
        config->max_angular_position_correction_rad >= 0.0 &&
        config->max_angular_position_correction_rad <= 3.14159265358979323846;
}

static bool prepare_failure(
    BallRigid3DConvexSolverPrepareFailure failure,
    BallRigid3DConvexSolverPrepareFailure* out_failure) {
    if (out_failure != NULL) *out_failure = failure;
    return false;
}

const char* ball_rigid3d_convex_solver_prepare_failure_name(
    BallRigid3DConvexSolverPrepareFailure failure) {
    switch (failure) {
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_INVALID_ARGUMENT:
            return "invalid_argument";
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_BODY_IDENTITY:
            return "body_identity";
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_BODY_A: return "body_a";
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_BODY_B: return "body_b";
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_STATIC_PAIR: return "static_pair";
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_MANIFOLD: return "manifold";
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_CONFIG: return "config";
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_NORMAL: return "normal";
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_CACHE_BIND: return "cache_bind";
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_NORMAL_MASS: return "normal_mass";
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_TANGENT_BASIS:
            return "tangent_basis";
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_TANGENT_MASS:
            return "tangent_mass";
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_CACHE_CLAIM:
            return "cache_claim";
        case BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_FINAL_STATE:
            return "final_state";
    }
    return "unknown";
}

bool ball_rigid3d_convex_manifold_solver_prepare_diagnostic(
    BallRigidBody3D* body_a, BallRigidBody3D* body_b,
    const BallConvexSupportManifold3D* manifold, BallRigid3DContactCache* cache,
    unsigned long frame, const BallRigid3DConvexManifoldSolverConfig* config,
    BallRigid3DConvexPreparedManifold* out_prepared,
    BallRigid3DConvexSolverPrepareFailure* out_failure) {
    if (out_failure != NULL)
        *out_failure = BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_NONE;
    if (body_a == NULL || body_b == NULL || manifold == NULL || cache == NULL ||
        out_prepared == NULL)
        return prepare_failure(
            BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_INVALID_ARGUMENT, out_failure);
    if (body_a == body_b || body_a->id == body_b->id)
        return prepare_failure(
            BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_BODY_IDENTITY, out_failure);
    if (!ball_rigid_body_validate_3d(body_a))
        return prepare_failure(BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_BODY_A, out_failure);
    if (!ball_rigid_body_validate_3d(body_b))
        return prepare_failure(BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_BODY_B, out_failure);
    if (body_a->inverse_mass + body_b->inverse_mass <= 0.0)
        return prepare_failure(
            BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_STATIC_PAIR, out_failure);
    if (!ball_convex_manifold_3d_validate(manifold))
        return prepare_failure(
            BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_MANIFOLD, out_failure);
    if (!ball_rigid3d_convex_manifold_solver_config_validate(config))
        return prepare_failure(BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_CONFIG, out_failure);
    memset(out_prepared, 0, sizeof(*out_prepared));
    BallCollisionVec3 normal;
    if (!ball_collision_geometry_vec3_normalize(manifold->normal_from_a_to_b, &normal))
        return prepare_failure(BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_NORMAL, out_failure);
    BallRigid3DContactCacheBinding* binding = &out_prepared->binding;
    if (!ball_rigid3d_contact_cache_bind_manifold_scaled(
            cache, frame, body_a, body_b, manifold,
            config->contact_anchor_scale, binding))
        return prepare_failure(
            BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_CACHE_BIND, out_failure);
    out_prepared->body_a = body_a;
    out_prepared->body_b = body_b;
    out_prepared->cache = cache;
    out_prepared->frame = frame;
    out_prepared->normal_from_a_to_b = normal;
    out_prepared->config = *config;
    BallRigid3DConvexManifoldSolverResult* out_result = &out_prepared->result;
    out_result->point_count = manifold->point_count;
    out_result->exact_cache_matches = binding->exact_matches;
    out_result->anchor_cache_matches = binding->anchor_matches;
    out_result->new_cache_points = binding->new_points;
    out_result->cache_scale_reset = binding->scale_reset;
    out_result->contact_anchor_scale = binding->anchor_tolerance_scale;
    for (int i = 0; i < manifold->point_count; ++i) {
        BallRigid3DConvexPreparedPoint* point = &out_prepared->points[i];
        point->point_m = manifold->points[i].point_m;
        point->r_a = ball_collision_geometry_vec3_sub(point->point_m, body_a->position_m);
        point->r_b = ball_collision_geometry_vec3_sub(point->point_m, body_b->position_m);
        const double denominator = effective_mass_denominator(body_a, body_b, point->r_a, point->r_b, normal);
        if (!(denominator > 0.0) || !isfinite(denominator))
            return prepare_failure(
                BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_NORMAL_MASS, out_failure);
        point->effective_mass = 1.0 / denominator;
        const double initial_closing = closing_speed(body_a, body_b, point->r_a, point->r_b, normal);
        point->initial_closing_speed = initial_closing;
        if (initial_closing > out_result->max_closing_speed_before_mps)
            out_result->max_closing_speed_before_mps = initial_closing;
        if (initial_closing > config->restitution_velocity_threshold_mps)
            point->target_closing_speed = -config->restitution * initial_closing;
        if (!tangent_basis(normal, &point->tangent_1, &point->tangent_2))
            return prepare_failure(
                BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_TANGENT_BASIS, out_failure);
        point->tangent_k11 = effective_mass_coupling(body_a, body_b, point->r_a,
            point->r_b, point->tangent_1, point->tangent_1);
        point->tangent_k12 = 0.5 * (
            effective_mass_coupling(body_a, body_b, point->r_a, point->r_b,
                point->tangent_1, point->tangent_2) +
            effective_mass_coupling(body_a, body_b, point->r_a, point->r_b,
                point->tangent_2, point->tangent_1));
        point->tangent_k22 = effective_mass_coupling(body_a, body_b, point->r_a,
            point->r_b, point->tangent_2, point->tangent_2);
        const double tangent_determinant = point->tangent_k11 * point->tangent_k22 -
            point->tangent_k12 * point->tangent_k12;
        if (!(point->tangent_k11 > 0.0) || !(point->tangent_k22 > 0.0) ||
            !(tangent_determinant > 1.0e-12) || !isfinite(tangent_determinant))
            return prepare_failure(
                BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_TANGENT_MASS, out_failure);
        const BallCollisionVec3 initial_relative_velocity =
            relative_velocity_at_point(body_a, body_b, point->r_a, point->r_b);
        const double initial_tangent_speed = ball_collision_geometry_vec3_length(
            project_to_tangent(initial_relative_velocity, normal));
        if (initial_tangent_speed > out_result->max_tangent_speed_before_mps)
            out_result->max_tangent_speed_before_mps = initial_tangent_speed;
        bool apply_warm_start = false;
        if (!ball_rigid3d_contact_cache_claim_warm_start_impulses(cache, binding, i,
                &point->accumulated_impulse, &point->accumulated_tangent_impulse,
                &apply_warm_start))
            return prepare_failure(
                BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_CACHE_CLAIM, out_failure);
        point->warm_start_pending = apply_warm_start;
        point->accumulated_tangent_impulse = project_to_tangent(
            point->accumulated_tangent_impulse, normal);
        if (!config->enable_friction || !(config->friction_coefficient > 0.0))
            point->accumulated_tangent_impulse = ball_collision_vec3(0.0, 0.0, 0.0);
        if (apply_warm_start) {
            point->accumulated_impulse *= config->warm_start_factor;
            point->accumulated_tangent_impulse = ball_collision_geometry_vec3_scale(
                point->accumulated_tangent_impulse, config->warm_start_factor);
        }
        point->accumulated_tangent_impulse = clamp_vector_length(
            point->accumulated_tangent_impulse,
            config->friction_coefficient * point->accumulated_impulse);
        if (manifold->points[i].penetration_depth_m > out_result->max_penetration_depth_m)
            out_result->max_penetration_depth_m = manifold->points[i].penetration_depth_m;
    }
    out_prepared->prepared = true;
    if (!ball_rigid_body_validate_3d(body_a) || !ball_rigid_body_validate_3d(body_b) ||
        !ball_rigid3d_contact_cache_validate(cache))
        return prepare_failure(
            BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_FINAL_STATE, out_failure);
    return true;
}

bool ball_rigid3d_convex_manifold_solver_prepare(
    BallRigidBody3D* body_a, BallRigidBody3D* body_b,
    const BallConvexSupportManifold3D* manifold, BallRigid3DContactCache* cache,
    unsigned long frame, const BallRigid3DConvexManifoldSolverConfig* config,
    BallRigid3DConvexPreparedManifold* out_prepared) {
    return ball_rigid3d_convex_manifold_solver_prepare_diagnostic(
        body_a, body_b, manifold, cache, frame, config, out_prepared, NULL);
}

bool ball_rigid3d_convex_manifold_solver_apply_warm_start(
    BallRigid3DConvexPreparedManifold* prepared) {
    if (prepared == NULL || !prepared->prepared || prepared->warm_start_applied ||
        prepared->finished || prepared->body_a == NULL || prepared->body_b == NULL ||
        prepared->cache == NULL || prepared->result.velocity_iterations != 0 ||
        !ball_rigid_body_validate_3d(prepared->body_a) ||
        !ball_rigid_body_validate_3d(prepared->body_b) ||
        !ball_rigid3d_contact_cache_validate(prepared->cache)) return false;
    for (int i = 0; i < prepared->result.point_count; ++i) {
        BallRigid3DConvexPreparedPoint* point = &prepared->points[i];
        if (!point->warm_start_pending) continue;
        const double tangent_magnitude = ball_collision_geometry_vec3_length(
            point->accumulated_tangent_impulse);
        if (point->accumulated_impulse > 1.0e-12 || tangent_magnitude > 1.0e-12) {
            apply_pair_impulse(prepared->body_a, prepared->body_b,
                point->r_a, point->r_b,
                ball_collision_geometry_vec3_add(
                    ball_collision_geometry_vec3_scale(
                        prepared->normal_from_a_to_b, point->accumulated_impulse),
                    point->accumulated_tangent_impulse));
            if (point->accumulated_impulse > 1.0e-12) {
                ++prepared->result.warm_started_points;
                prepared->result.warm_started_impulse_kg_mps +=
                    point->accumulated_impulse;
            }
            if (tangent_magnitude > 1.0e-12) {
                ++prepared->result.warm_started_tangent_points;
                prepared->result.warm_started_tangent_impulse_kg_mps += tangent_magnitude;
            }
        }
        point->warm_start_pending = false;
    }
    prepared->warm_start_applied = true;
    return ball_rigid_body_validate_3d(prepared->body_a) &&
        ball_rigid_body_validate_3d(prepared->body_b);
}

static bool iterate_with_impulse_cutoff(
    BallRigid3DConvexPreparedManifold* prepared, double impulse_cutoff) {
    if (prepared == NULL || !prepared->prepared || !prepared->warm_start_applied ||
        prepared->finished ||
        prepared->body_a == NULL || prepared->body_b == NULL || prepared->cache == NULL ||
        prepared->result.velocity_iterations >= prepared->config.velocity_iterations ||
        !ball_rigid_body_validate_3d(prepared->body_a) ||
        !ball_rigid_body_validate_3d(prepared->body_b) ||
        !ball_rigid3d_contact_cache_validate(prepared->cache)) return false;
    BallRigidBody3D* body_a = prepared->body_a;
    BallRigidBody3D* body_b = prepared->body_b;
    const BallCollisionVec3 normal = prepared->normal_from_a_to_b;
    const BallRigid3DConvexManifoldSolverConfig* config = &prepared->config;
    BallRigid3DConvexManifoldSolverResult* out_result = &prepared->result;
    for (int i = 0; i < out_result->point_count; ++i) {
        BallRigid3DConvexPreparedPoint* point = &prepared->points[i];
        const double current_closing = closing_speed(
            body_a, body_b, point->r_a, point->r_b, normal);
        const double requested_delta =
            (current_closing - point->target_closing_speed) * point->effective_mass;
        const double old_impulse = point->accumulated_impulse;
        point->accumulated_impulse = fmax(0.0, old_impulse + requested_delta);
        const double applied_delta = point->accumulated_impulse - old_impulse;
        if (fabs(applied_delta) > impulse_cutoff) {
            apply_normal_impulse(body_a, body_b, point->r_a, point->r_b, normal, applied_delta);
            out_result->response_applied = true;
            out_result->solved_impulse_kg_mps += fabs(applied_delta);
        }
        if (config->enable_friction && config->friction_coefficient > 0.0) {
            const BallCollisionVec3 relative_velocity = relative_velocity_at_point(
                body_a, body_b, point->r_a, point->r_b);
            const double speed_1 = ball_collision_geometry_vec3_dot(
                relative_velocity, point->tangent_1);
            const double speed_2 = ball_collision_geometry_vec3_dot(
                relative_velocity, point->tangent_2);
            const double determinant = point->tangent_k11 * point->tangent_k22 -
                point->tangent_k12 * point->tangent_k12;
            const double delta_1 =
                (point->tangent_k22 * speed_1 - point->tangent_k12 * speed_2) /
                determinant;
            const double delta_2 =
                (-point->tangent_k12 * speed_1 + point->tangent_k11 * speed_2) /
                determinant;
            const BallCollisionVec3 tangent_delta = ball_collision_geometry_vec3_add(
                ball_collision_geometry_vec3_scale(point->tangent_1, delta_1),
                ball_collision_geometry_vec3_scale(point->tangent_2, delta_2));
            const BallCollisionVec3 old_tangent = point->accumulated_tangent_impulse;
            const BallCollisionVec3 requested_total = ball_collision_geometry_vec3_add(
                old_tangent, tangent_delta);
            const double friction_limit =
                config->friction_coefficient * point->accumulated_impulse;
            point->accumulated_tangent_impulse =
                clamp_vector_length(requested_total, friction_limit);
            if (ball_collision_geometry_vec3_length(requested_total) > friction_limit + 1.0e-12)
                point->friction_clamped = true;
            const BallCollisionVec3 applied_tangent = ball_collision_geometry_vec3_sub(
                point->accumulated_tangent_impulse, old_tangent);
            const double applied_tangent_magnitude =
                ball_collision_geometry_vec3_length(applied_tangent);
            if (applied_tangent_magnitude > impulse_cutoff) {
                apply_pair_impulse(body_a, body_b, point->r_a, point->r_b,
                    applied_tangent);
                out_result->friction_applied = true;
                out_result->solved_tangent_impulse_kg_mps += applied_tangent_magnitude;
            }
        }
    }
    ++out_result->velocity_iterations;
    return ball_rigid_body_validate_3d(body_a) && ball_rigid_body_validate_3d(body_b);
}

bool ball_rigid3d_convex_manifold_solver_iterate(
    BallRigid3DConvexPreparedManifold* prepared) {
    return iterate_with_impulse_cutoff(prepared, 1.0e-12);
}

/* The metric is a velocity-scaled fixed-point residual of the SAME normal and
 * Coulomb projections used by iterate. It safeguards extrapolation only; the
 * world owner still decides convergence, geometry, energy and transaction commit. */
static double coupled_residual(
    BallRigid3DConvexPreparedManifold* const* manifolds, size_t count) {
    double maximum = 0.0;
    for (size_t j = 0; j < count; ++j) {
        const BallRigid3DConvexPreparedManifold* p = manifolds[j];
        if (!ball_rigid_body_validate_3d(p->body_a) ||
            !ball_rigid_body_validate_3d(p->body_b)) return INFINITY;
        for (int k = 0; k < p->result.point_count; ++k) {
            const BallRigid3DConvexPreparedPoint* x = &p->points[k];
            const BallCollisionVec3 relative = relative_velocity_at_point(
                p->body_a, p->body_b, x->r_a, x->r_b);
            const double closing = ball_collision_geometry_vec3_dot(
                relative, p->normal_from_a_to_b);
            const double normal_residual = fabs(fmax(0.0, x->accumulated_impulse +
                (closing - x->target_closing_speed) * x->effective_mass) -
                x->accumulated_impulse) / x->effective_mass;
            if (!isfinite(normal_residual)) return INFINITY;
            maximum = fmax(maximum, normal_residual);
            if (!p->config.enable_friction || p->config.friction_coefficient <= 0.0)
                continue;
            const double u = ball_collision_geometry_vec3_dot(relative, x->tangent_1);
            const double v = ball_collision_geometry_vec3_dot(relative, x->tangent_2);
            const double determinant = x->tangent_k11 * x->tangent_k22 -
                x->tangent_k12 * x->tangent_k12;
            const BallCollisionVec3 delta = ball_collision_geometry_vec3_add(
                ball_collision_geometry_vec3_scale(x->tangent_1,
                    (x->tangent_k22 * u - x->tangent_k12 * v) / determinant),
                ball_collision_geometry_vec3_scale(x->tangent_2,
                    (-x->tangent_k12 * u + x->tangent_k11 * v) / determinant));
            const BallCollisionVec3 next = clamp_vector_length(
                ball_collision_geometry_vec3_add(x->accumulated_tangent_impulse, delta),
                p->config.friction_coefficient * x->accumulated_impulse);
            const double tangent_residual = ball_collision_geometry_vec3_length(
                ball_collision_geometry_vec3_sub(next, x->accumulated_tangent_impulse)) *
                (fmax(x->tangent_k11, x->tangent_k22) + fabs(x->tangent_k12));
            if (!isfinite(tangent_residual)) return INFINITY;
            maximum = fmax(maximum, tangent_residual);
        }
    }
    return maximum;
}

static void coupled_read_impulses(
    BallRigid3DConvexPreparedManifold* const* manifolds, size_t count, double* values) {
    size_t i = 0;
    for (size_t j = 0; j < count; ++j) {
        for (int k = 0; k < manifolds[j]->result.point_count; ++k) {
            const BallRigid3DConvexPreparedPoint* x = &manifolds[j]->points[k];
            values[i++] = x->accumulated_impulse;
            values[i++] = x->accumulated_tangent_impulse.x;
            values[i++] = x->accumulated_tangent_impulse.y;
            values[i++] = x->accumulated_tangent_impulse.z;
        }
    }
}

static void coupled_write_impulses(
    BallRigid3DConvexPreparedManifold* const* manifolds, size_t count,
    const double* values, bool apply) {
    size_t i = 0;
    for (size_t j = 0; j < count; ++j) {
        BallRigid3DConvexPreparedManifold* p = manifolds[j];
        for (int k = 0; k < p->result.point_count; ++k) {
            BallRigid3DConvexPreparedPoint* x = &p->points[k];
            const double normal = apply ? fmax(0.0, values[i]) : values[i];
            ++i;
            BallCollisionVec3 tangent = ball_collision_vec3(
                values[i], values[i + 1], values[i + 2]);
            i += 3;
            if (apply) tangent = clamp_vector_length(tangent, p->config.enable_friction
                ? p->config.friction_coefficient * normal : 0.0);
            if (apply) {
                const BallCollisionVec3 impulse = ball_collision_geometry_vec3_add(
                    ball_collision_geometry_vec3_scale(p->normal_from_a_to_b,
                        normal - x->accumulated_impulse),
                    ball_collision_geometry_vec3_sub(tangent, x->accumulated_tangent_impulse));
                apply_pair_impulse(p->body_a, p->body_b, x->r_a, x->r_b, impulse);
            }
            x->accumulated_impulse = normal;
            x->accumulated_tangent_impulse = tangent;
        }
    }
}

static void coupled_record_extrapolation(
    BallRigid3DConvexPreparedManifold* const* manifolds, size_t count,
    const double* previous, const double* requested) {
    size_t i = 0;
    for (size_t j = 0; j < count; ++j) {
        BallRigid3DConvexPreparedManifold* p = manifolds[j];
        for (int k = 0; k < p->result.point_count; ++k) {
            BallRigid3DConvexPreparedPoint* x = &p->points[k];
            const double normal_delta = fabs(x->accumulated_impulse - previous[i]);
            const BallCollisionVec3 old_tangent = ball_collision_vec3(
                previous[i + 1], previous[i + 2], previous[i + 3]);
            const double tangent_delta = ball_collision_geometry_vec3_length(
                ball_collision_geometry_vec3_sub(x->accumulated_tangent_impulse, old_tangent));
            if (normal_delta > 0.0) p->result.response_applied = true;
            if (tangent_delta > 0.0) p->result.friction_applied = true;
            p->result.solved_impulse_kg_mps += normal_delta;
            p->result.solved_tangent_impulse_kg_mps += tangent_delta;
            const BallCollisionVec3 requested_tangent = ball_collision_vec3(
                requested[i + 1], requested[i + 2], requested[i + 3]);
            if (ball_collision_geometry_vec3_length(requested_tangent) >
                p->config.friction_coefficient * x->accumulated_impulse + 1.0e-12)
                x->friction_clamped = true;
            i += 4;
        }
    }
}

bool ball_rigid3d_convex_manifold_solver_solve_coupled_points(
    BallRigid3DConvexPreparedManifold* const* manifolds, size_t count) {
    if (count == 0) return true;
    if (manifolds == NULL || count > SIZE_MAX / (2 * sizeof(BallRigidBody3D)) ||
        count > SIZE_MAX / (24 * BALL_CONVEX_MANIFOLD_3D_MAX_POINTS * sizeof(double)))
        return false;
    size_t n = 0;
    int sweeps = 0;
    for (size_t j = 0; j < count; ++j) {
        const BallRigid3DConvexPreparedManifold* p = manifolds[j];
        if (p == NULL || !p->prepared || !p->warm_start_applied || p->finished ||
            p->body_a == NULL || p->body_b == NULL || p->cache == NULL ||
            p->result.velocity_iterations != 0 || p->result.point_count != 1 || p->config.warm_start_factor != 0.0 ||
            !ball_rigid3d_convex_manifold_solver_config_validate(&p->config) ||
            !ball_rigid_body_validate_3d(p->body_a) ||
            !ball_rigid_body_validate_3d(p->body_b) ||
            !ball_rigid3d_contact_cache_validate(p->cache)) return false;
        if (j == 0) sweeps = p->config.velocity_iterations;
        if (p->config.velocity_iterations != sweeps) return false;
        for (size_t k = 0; k < j; ++k) if (p == manifolds[k]) return false;
        n += 4 * (size_t)p->result.point_count;
    }
    double* storage = calloc(6 * n, sizeof(double));
    BallRigidBody3D* saved = calloc(2 * count, sizeof(*saved));
    if (storage == NULL || saved == NULL) { free(storage); free(saved); return false; }
    double* start = storage;
    double* g = storage + n;
    double* previous_g = storage + 2 * n;
    double* previous_f = storage + 3 * n;
    double* f = storage + 4 * n;
    double* candidate = storage + 5 * n;
    bool valid = true;
    for (int sweep = 0; sweep < sweeps && valid; ++sweep) {
        coupled_read_impulses(manifolds, count, start);
        for (size_t j = 0; j < count; ++j) {
            /* Every accumulated update reaches velocity, including sub-pN s
             * impulses. This opt-in path has no mass-dependent absolute cutoff. */
            if (!iterate_with_impulse_cutoff(manifolds[j], 0.0)) { valid = false; break; }
        }
        if (!valid) break;
        coupled_read_impulses(manifolds, count, g);
        double numerator = 0.0, denominator = 0.0;
        for (size_t i = 0; i < n; ++i) {
            f[i] = g[i] - start[i];
            const double difference = f[i] - previous_f[i];
            numerator += f[i] * difference;
            denominator += difference * difference;
        }
        /* Depth-one Anderson mixing: minimize ||f + beta(f - f_prev)||_2.
         * A finite bounded trial is projected onto the original feasible cones
         * and retained only for strict improvement in the full residual. */
        double beta = sweep > 0 && denominator > 0.0 ? -numerator / denominator : 0.0;
        if (!isfinite(beta)) beta = 0.0;
        beta = fmin(4.0, fmax(-1.0, beta));
        if (beta != 0.0) {
            const double before = coupled_residual(manifolds, count);
            bool finite = isfinite(before);
            for (size_t i = 0; i < n; ++i) {
                candidate[i] = g[i] + beta * (g[i] - previous_g[i]);
                if (!isfinite(candidate[i])) finite = false;
            }
            if (finite) {
                for (size_t j = 0; j < count; ++j) {
                    saved[2 * j] = *manifolds[j]->body_a;
                    saved[2 * j + 1] = *manifolds[j]->body_b;
                }
                coupled_write_impulses(manifolds, count, candidate, true);
                const double after = coupled_residual(manifolds, count);
                if (!isfinite(after) || after >= before) {
                    /* Restore accepted sweep state exactly; do not subtract a
                     * rejected trial impulse and accumulate cancellation drift. */
                    coupled_write_impulses(manifolds, count, g, false);
                    for (size_t j = 0; j < count; ++j) {
                        *manifolds[j]->body_a = saved[2 * j];
                        *manifolds[j]->body_b = saved[2 * j + 1];
                    }
                } else {
                    coupled_record_extrapolation(manifolds, count, g, candidate);
                }
            }
        }
        memcpy(previous_g, g, n * sizeof(double));
        memcpy(previous_f, f, n * sizeof(double));
    }
    free(storage);
    free(saved);
    return valid;
}

bool ball_rigid3d_convex_manifold_solver_finish(
    BallRigid3DConvexPreparedManifold* prepared,
    BallRigid3DConvexManifoldSolverResult* out_result) {
    if (prepared == NULL || out_result == NULL || !prepared->prepared ||
        !prepared->warm_start_applied || prepared->finished ||
        prepared->result.velocity_iterations != prepared->config.velocity_iterations ||
        prepared->body_a == NULL || prepared->body_b == NULL || prepared->cache == NULL) return false;
    BallRigidBody3D* body_a = prepared->body_a;
    BallRigidBody3D* body_b = prepared->body_b;
    BallRigid3DConvexManifoldSolverResult* result = &prepared->result;
    const BallCollisionVec3 normal = prepared->normal_from_a_to_b;
    const BallRigid3DConvexManifoldSolverConfig* config = &prepared->config;
    for (int i = 0; i < result->point_count; ++i) {
        BallRigid3DConvexPreparedPoint* point = &prepared->points[i];
        const double after = closing_speed(body_a, body_b, point->r_a, point->r_b, normal);
        if (point->accumulated_impulse > 0.0) {
            ball_rigid3d_merge_contact_normal_release(&result->normal_release,
                (BallRigid3DContactNormalRelease){1, -point->initial_closing_speed, -after});
        }
        if (after > result->max_closing_speed_after_mps)
            result->max_closing_speed_after_mps = after;
        const BallCollisionVec3 relative_velocity = relative_velocity_at_point(
            body_a, body_b, point->r_a, point->r_b);
        const double tangent_speed_after = ball_collision_geometry_vec3_length(
            project_to_tangent(relative_velocity, normal));
        if (tangent_speed_after > result->max_tangent_speed_after_mps)
            result->max_tangent_speed_after_mps = tangent_speed_after;
        const double tangent_impulse = ball_collision_geometry_vec3_length(
            point->accumulated_tangent_impulse);
        const double friction_limit = config->friction_coefficient * point->accumulated_impulse;
        result->accumulated_tangent_impulse_kg_mps += tangent_impulse;
        if (friction_limit > result->max_friction_limit_kg_mps)
            result->max_friction_limit_kg_mps = friction_limit;
        if (friction_limit > 1.0e-12) {
            const double utilization = tangent_impulse / friction_limit;
            if (utilization > result->max_friction_cone_utilization)
                result->max_friction_cone_utilization = utilization;
            ++result->tangent_constraint_points;
            if (point->friction_clamped) ++result->friction_clamped_points;
            if (tangent_speed_after <= config->tangent_speed_epsilon_mps)
                ++result->sticking_points;
            else ++result->sliding_points;
        }
        if (!ball_rigid3d_contact_cache_write_impulses(prepared->cache, &prepared->binding, i,
                point->accumulated_impulse,
                config->enable_friction ? point->accumulated_tangent_impulse
                                        : ball_collision_vec3(0.0, 0.0, 0.0))) return false;
    }
    const double excess_depth = fmax(0.0,
        result->max_penetration_depth_m - config->position_slop_m);
    const double correction = fmin(config->max_position_correction_m,
        excess_depth * config->position_correction_fraction);
    const double inverse_mass_sum = body_a->inverse_mass + body_b->inverse_mass;
    if (correction > 0.0 && inverse_mass_sum > 0.0) {
        if (config->enable_angular_position_correction && result->point_count == 1) {
            BallCollisionVec3 r_a = ball_collision_vec3(0.0, 0.0, 0.0);
            BallCollisionVec3 r_b = ball_collision_vec3(0.0, 0.0, 0.0);
            for (int i = 0; i < result->point_count; ++i) {
                r_a = ball_collision_geometry_vec3_add(r_a, prepared->points[i].r_a);
                r_b = ball_collision_geometry_vec3_add(r_b, prepared->points[i].r_b);
            }
            const double point_scale = 1.0 / (double)result->point_count;
            r_a = ball_collision_geometry_vec3_scale(r_a, point_scale);
            r_b = ball_collision_geometry_vec3_scale(r_b, point_scale);
            const double denominator = effective_mass_denominator(
                body_a, body_b, r_a, r_b, normal);
            if (!(denominator > 1.0e-15) || !isfinite(denominator)) return false;
            double magnitude = correction / denominator;
            const BallCollisionVec3 impulse_b =
                ball_collision_geometry_vec3_scale(normal, magnitude);
            const BallCollisionVec3 impulse_a =
                ball_collision_geometry_vec3_scale(impulse_b, -1.0);
            BallCollisionVec3 rotation_a = world_inverse_inertia_mul(
                body_a, ball_collision_geometry_vec3_cross(r_a, impulse_a));
            BallCollisionVec3 rotation_b = world_inverse_inertia_mul(
                body_b, ball_collision_geometry_vec3_cross(r_b, impulse_b));
            const double maximum_rotation = fmax(
                ball_collision_geometry_vec3_length(rotation_a),
                ball_collision_geometry_vec3_length(rotation_b));
            if (maximum_rotation > config->max_angular_position_correction_rad &&
                maximum_rotation > 0.0) {
                const double angular_scale =
                    config->max_angular_position_correction_rad / maximum_rotation;
                magnitude *= angular_scale;
                rotation_a = ball_collision_geometry_vec3_scale(rotation_a, angular_scale);
                rotation_b = ball_collision_geometry_vec3_scale(rotation_b, angular_scale);
            }
            const BallCollisionVec3 bounded_impulse_b =
                ball_collision_geometry_vec3_scale(normal, magnitude);
            const BallCollisionVec3 bounded_impulse_a =
                ball_collision_geometry_vec3_scale(bounded_impulse_b, -1.0);
            body_a->position_m = ball_collision_geometry_vec3_add(
                body_a->position_m,
                ball_collision_geometry_vec3_scale(bounded_impulse_a, body_a->inverse_mass));
            body_b->position_m = ball_collision_geometry_vec3_add(
                body_b->position_m,
                ball_collision_geometry_vec3_scale(bounded_impulse_b, body_b->inverse_mass));
            const double residual = fmax(0.0, correction - denominator * magnitude);
            body_a->position_m = ball_collision_geometry_vec3_sub(
                body_a->position_m, ball_collision_geometry_vec3_scale(
                    normal, residual * body_a->inverse_mass / inverse_mass_sum));
            body_b->position_m = ball_collision_geometry_vec3_add(
                body_b->position_m, ball_collision_geometry_vec3_scale(
                    normal, residual * body_b->inverse_mass / inverse_mass_sum));
            if (!apply_orientation_delta(body_a, rotation_a) ||
                !apply_orientation_delta(body_b, rotation_b)) return false;
            result->angular_correction_applied =
                ball_collision_geometry_vec3_length(rotation_a) > 1.0e-15 ||
                ball_collision_geometry_vec3_length(rotation_b) > 1.0e-15;
        } else {
            body_a->position_m = ball_collision_geometry_vec3_sub(body_a->position_m,
                ball_collision_geometry_vec3_scale(normal,
                    correction * body_a->inverse_mass / inverse_mass_sum));
            body_b->position_m = ball_collision_geometry_vec3_add(body_b->position_m,
                ball_collision_geometry_vec3_scale(normal,
                    correction * body_b->inverse_mass / inverse_mass_sum));
        }
        result->correction_applied = true;
        result->position_correction_m = correction;
    }
    prepared->finished = true;
    *out_result = *result;
    return ball_rigid_body_validate_3d(body_a) && ball_rigid_body_validate_3d(body_b) &&
        ball_rigid3d_contact_cache_validate(prepared->cache);
}

bool ball_rigid3d_solve_convex_manifold(
    BallRigidBody3D* body_a, BallRigidBody3D* body_b,
    const BallConvexSupportManifold3D* manifold, BallRigid3DContactCache* cache,
    unsigned long frame, const BallRigid3DConvexManifoldSolverConfig* config,
    BallRigid3DConvexManifoldSolverResult* out_result) {
    BallRigid3DConvexPreparedManifold prepared;
    if (!ball_rigid3d_convex_manifold_solver_prepare(
            body_a, body_b, manifold, cache, frame, config, &prepared) ||
        !ball_rigid3d_convex_manifold_solver_apply_warm_start(&prepared)) return false;
    while (prepared.result.velocity_iterations < config->velocity_iterations)
        if (!ball_rigid3d_convex_manifold_solver_iterate(&prepared)) return false;
    return ball_rigid3d_convex_manifold_solver_finish(&prepared, out_result);
}

bool ball_rigid3d_convex_manifold_solver_result_write(
    const BallRigid3DConvexManifoldSolverResult* result, char* buffer, size_t buffer_size) {
    if (result == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_manifold_solver points=%d iterations=%d exact=%d anchor=%d new=%d scale=%.6f scale_reset=%d warm_points=%d warm_impulse=%.6f solved_impulse=%.6f friction=%d tangent_points=%d stick=%d slide=%d clamped=%d warm_tangent_points=%d warm_tangent=%.6f solved_tangent=%.6f accumulated_tangent=%.6f tangent_before=%.6f tangent_after=%.6f friction_limit=%.6f cone_utilization=%.6f closing_before=%.6f closing_after=%.6f depth=%.6f correction=%.6f",
        result->point_count, result->velocity_iterations, result->exact_cache_matches,
        result->anchor_cache_matches, result->new_cache_points,
        result->contact_anchor_scale, result->cache_scale_reset ? 1 : 0,
        result->warm_started_points,
        result->warm_started_impulse_kg_mps, result->solved_impulse_kg_mps,
        result->friction_applied ? 1 : 0, result->tangent_constraint_points,
        result->sticking_points, result->sliding_points, result->friction_clamped_points,
        result->warm_started_tangent_points, result->warm_started_tangent_impulse_kg_mps,
        result->solved_tangent_impulse_kg_mps, result->accumulated_tangent_impulse_kg_mps,
        result->max_tangent_speed_before_mps, result->max_tangent_speed_after_mps,
        result->max_friction_limit_kg_mps, result->max_friction_cone_utilization,
        result->max_closing_speed_before_mps, result->max_closing_speed_after_mps,
        result->max_penetration_depth_m, result->position_correction_m);
    return written >= 0 && (size_t)written < buffer_size;
}

/* Two full patches can be rank deficient point-by-point while their two
 * resultant normal impulses have a nonsingular 2x2 system. This opt-in block
 * solves that system without increasing the sequential iteration budget.
 * Every point must independently satisfy its original elastic target. Thus
 * an off-center/rotating patch that needs a richer impulse distribution is
 * declined, with exact restoration, rather than approximated by its centroid. */
bool ball_rigid3d_convex_manifold_solver_elastic_patch_pair(
    BallRigid3DConvexPreparedManifold *p, BallRigid3DConvexPreparedManifold *q) {
    if(!p||!q||!p->body_a||!p->body_b||p->body_a!=q->body_a||p->body_b!=q->body_b||
       p->body_a->is_static==p->body_b->is_static)return false;
    BallRigid3DConvexPreparedManifold *patch[2]={p,q};
    BallRigidBody3D a=*p->body_a,b=*p->body_b;
    BallCollisionVec3 ra[2]={{0}},rb[2]={{0}};double closing[2],K[2][2];
    for(int j=0;j<2;j++) {
        BallRigid3DConvexPreparedManifold *m=patch[j];
        if(!m->prepared||m->warm_start_applied||m->finished||
           m->config.restitution!=1||m->config.enable_friction||
           m->result.point_count<3)return false;
        for(int k=0;k<m->result.point_count;k++) {
            ra[j]=ball_collision_geometry_vec3_add(ra[j],m->points[k].r_a);
            rb[j]=ball_collision_geometry_vec3_add(rb[j],m->points[k].r_b);
            double v=closing_speed(&a,&b,m->points[k].r_a,m->points[k].r_b,m->normal_from_a_to_b);
            if(!(v>1e-8)||fabs(m->points[k].target_closing_speed+v)>1e-12)return false;
        }
        ra[j]=ball_collision_geometry_vec3_scale(ra[j],1./m->result.point_count);
        rb[j]=ball_collision_geometry_vec3_scale(rb[j],1./m->result.point_count);
        closing[j]=closing_speed(&a,&b,ra[j],rb[j],m->normal_from_a_to_b);
    }
    for(int j=0;j<2;j++) {
        apply_normal_impulse(p->body_a,p->body_b,ra[j],rb[j],patch[j]->normal_from_a_to_b,1);
        for(int i=0;i<2;i++)K[i][j]=closing[i]-closing_speed(p->body_a,p->body_b,ra[i],rb[i],patch[i]->normal_from_a_to_b);
        *p->body_a=a;*p->body_b=b;
    }
    double det=K[0][0]*K[1][1]-K[0][1]*K[1][0];
    if(!(K[0][0]>0&&K[1][1]>0&&det>1e-10*K[0][0]*K[1][1]))return false;
    double impulse[2]={2*(closing[0]*K[1][1]-closing[1]*K[0][1])/det,
                       2*(closing[1]*K[0][0]-closing[0]*K[1][0])/det};
    for(int j=0;j<2;j++) {
        if(!(impulse[j]>0)||!isfinite(impulse[j])){*p->body_a=a;*p->body_b=b;return false;}
        apply_normal_impulse(p->body_a,p->body_b,ra[j],rb[j],patch[j]->normal_from_a_to_b,impulse[j]);
    }
    bool valid=ball_rigid_body_validate_3d(p->body_a)&&ball_rigid_body_validate_3d(p->body_b);
    for(int j=0;j<2;j++)for(int k=0;k<patch[j]->result.point_count;k++) {
        BallRigid3DConvexPreparedPoint *x=&patch[j]->points[k];
        double after=closing_speed(p->body_a,p->body_b,x->r_a,x->r_b,patch[j]->normal_from_a_to_b);
        if(!isfinite(after)||after>0||fabs(after-x->target_closing_speed)>1e-10*fmax(1.,closing[j]))valid=false;
    }
    if(!valid){*p->body_a=a;*p->body_b=b;return false;}
    for(int j=0;j<2;j++) {
        BallRigid3DConvexPreparedManifold *m=patch[j];
        for(int k=0;k<m->result.point_count;k++) {
            m->points[k].accumulated_impulse=impulse[j]/m->result.point_count;
            m->points[k].accumulated_tangent_impulse=(BallCollisionVec3){0};
            m->points[k].warm_start_pending=false;
        }
        m->warm_start_applied=true;
        /* Report one direct block solve, rather than the sequential budget. */
        m->config.velocity_iterations=1;m->result.velocity_iterations=1;
        m->result.response_applied=true;m->result.solved_impulse_kg_mps=impulse[j];
    }
    return true;
}
