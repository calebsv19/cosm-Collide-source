#include "physics/rigid2d/rigid_solver_2d.h"

#include <math.h>
#include <stdio.h>

static BallCollisionVec2 ball_rigid_solver_vec2_scale(BallCollisionVec2 value, double scale) {
    return ball_collision_vec2(value.x * scale, value.y * scale);
}

static BallCollisionVec2 ball_rigid_solver_vec2_add(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_collision_vec2(lhs.x + rhs.x, lhs.y + rhs.y);
}

static BallCollisionVec2 ball_rigid_solver_vec2_sub(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_collision_vec2(lhs.x - rhs.x, lhs.y - rhs.y);
}

static double ball_rigid_solver_vec2_dot(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return lhs.x * rhs.x + lhs.y * rhs.y;
}

static double ball_rigid_solver_vec2_cross(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return lhs.x * rhs.y - lhs.y * rhs.x;
}

static double ball_rigid_solver_clamp(double value, double min_value, double max_value) {
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static BallCollisionVec2 ball_rigid_solver_cross_scalar_vec2(double scalar, BallCollisionVec2 value) {
    return ball_collision_vec2(-scalar * value.y, scalar * value.x);
}

static bool ball_rigid_solver_config_validate(BallRigidSolverConfig2D config) {
    return isfinite(config.restitution) &&
           config.restitution >= 0.0 &&
           isfinite(config.positional_correction_percent) &&
           config.positional_correction_percent >= 0.0 &&
           config.positional_correction_percent <= 1.0 &&
           isfinite(config.positional_slop_m) &&
           config.positional_slop_m >= 0.0 &&
           isfinite(config.friction_coefficient) &&
           config.friction_coefficient >= 0.0;
}

static bool ball_rigid_solver_contact_matches_bodies(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold) {
    return body_a != NULL &&
           body_b != NULL &&
           manifold != NULL &&
           body_a->id == manifold->body_a_id &&
           body_b->id == manifold->body_b_id &&
           body_a->shape.kind == manifold->shape_a_kind &&
           body_b->shape.kind == manifold->shape_b_kind;
}

BallRigidSolverConfig2D ball_rigid_solver_config_default(void) {
    BallRigidSolverConfig2D config = {0};
    config.restitution = 0.8;
    config.positional_correction_percent = 0.8;
    config.positional_slop_m = 0.0;
    config.enable_friction = false;
    config.friction_coefficient = 0.0;
    return config;
}

bool ball_rigid_solver_apply_contact(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    BallRigidSolverResult2D* out_result) {
    if (out_result == NULL) {
        return false;
    }

    BallRigidSolverResult2D result = {0};
    *out_result = result;

    if (!ball_rigid_body_validate(body_a) ||
        !ball_rigid_body_validate(body_b) ||
        !ball_contact_manifold_validate(manifold) ||
        !ball_rigid_solver_config_validate(config) ||
        !ball_rigid_solver_contact_matches_bodies(body_a, body_b, manifold)) {
        return false;
    }

    const double inverse_mass_a = body_a->inverse_mass;
    const double inverse_mass_b = body_b->inverse_mass;
    const double inverse_mass_sum = inverse_mass_a + inverse_mass_b;
    if (!isfinite(inverse_mass_sum) || inverse_mass_sum <= 0.0) {
        return false;
    }

    const BallCollisionVec2 normal = manifold->normal_from_a_to_b;
    const BallCollisionVec2 relative_velocity = ball_rigid_solver_vec2_sub(
        body_b->velocity_mps,
        body_a->velocity_mps);
    const double normal_speed = ball_rigid_solver_vec2_dot(relative_velocity, normal);

    result.normal_speed_before_mps = normal_speed;

    if (normal_speed < 0.0) {
        const double impulse_magnitude = -((1.0 + config.restitution) * normal_speed) / inverse_mass_sum;
        const BallCollisionVec2 impulse = ball_rigid_solver_vec2_scale(normal, impulse_magnitude);

        body_a->velocity_mps = ball_rigid_solver_vec2_sub(
            body_a->velocity_mps,
            ball_rigid_solver_vec2_scale(impulse, inverse_mass_a));
        body_b->velocity_mps = ball_rigid_solver_vec2_add(
            body_b->velocity_mps,
            ball_rigid_solver_vec2_scale(impulse, inverse_mass_b));

        result.impulse_applied = true;
        result.normal_impulse_kg_mps = impulse_magnitude;
    }

    const double correction_depth = manifold->penetration_depth_m > config.positional_slop_m
        ? manifold->penetration_depth_m - config.positional_slop_m
        : 0.0;
    if (correction_depth > 0.0 && config.positional_correction_percent > 0.0) {
        const double correction_magnitude = (correction_depth * config.positional_correction_percent) / inverse_mass_sum;
        const BallCollisionVec2 correction_a = ball_rigid_solver_vec2_scale(
            normal,
            -correction_magnitude * inverse_mass_a);
        const BallCollisionVec2 correction_b = ball_rigid_solver_vec2_scale(
            normal,
            correction_magnitude * inverse_mass_b);

        body_a->position_m = ball_rigid_solver_vec2_add(body_a->position_m, correction_a);
        body_b->position_m = ball_rigid_solver_vec2_add(body_b->position_m, correction_b);

        result.positional_correction_applied = true;
        result.correction_depth_m = correction_depth;
        result.position_correction_a_m = correction_a;
        result.position_correction_b_m = correction_b;
    }

    result.friction_applied = false;
    *out_result = result;
    return true;
}

bool ball_rigid_solver_apply_contact_angular(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    double dt_seconds,
    BallRigidSolverAngularResult2D* out_result) {
    if (out_result == NULL) {
        return false;
    }

    BallRigidSolverAngularResult2D result = {0};
    *out_result = result;

    if (!ball_rigid_body_validate(body_a) ||
        !ball_rigid_body_validate(body_b) ||
        !ball_contact_manifold_validate(manifold) ||
        !ball_rigid_solver_config_validate(config) ||
        !ball_rigid_solver_contact_matches_bodies(body_a, body_b, manifold) ||
        !isfinite(dt_seconds) ||
        dt_seconds < 0.0) {
        return false;
    }

    const double inverse_mass_a = body_a->inverse_mass;
    const double inverse_mass_b = body_b->inverse_mass;
    const double inverse_inertia_a = body_a->lock_rotation ? 0.0 : body_a->inverse_inertia;
    const double inverse_inertia_b = body_b->lock_rotation ? 0.0 : body_b->inverse_inertia;
    const BallCollisionVec2 normal = manifold->normal_from_a_to_b;
    const BallCollisionVec2 contact_point = manifold->contact_points_m[0];
    const BallCollisionVec2 offset_a = ball_rigid_solver_vec2_sub(contact_point, body_a->position_m);
    const BallCollisionVec2 offset_b = ball_rigid_solver_vec2_sub(contact_point, body_b->position_m);
    const double offset_a_cross_normal = ball_rigid_solver_vec2_cross(offset_a, normal);
    const double offset_b_cross_normal = ball_rigid_solver_vec2_cross(offset_b, normal);
    const double angular_denominator =
        inverse_mass_a +
        inverse_mass_b +
        offset_a_cross_normal * offset_a_cross_normal * inverse_inertia_a +
        offset_b_cross_normal * offset_b_cross_normal * inverse_inertia_b;
    if (!isfinite(angular_denominator) || angular_denominator <= 0.0) {
        return false;
    }

    const BallCollisionVec2 velocity_at_a = ball_rigid_solver_vec2_add(
        body_a->velocity_mps,
        ball_rigid_solver_cross_scalar_vec2(body_a->angular_velocity_radps, offset_a));
    const BallCollisionVec2 velocity_at_b = ball_rigid_solver_vec2_add(
        body_b->velocity_mps,
        ball_rigid_solver_cross_scalar_vec2(body_b->angular_velocity_radps, offset_b));
    const BallCollisionVec2 relative_velocity = ball_rigid_solver_vec2_sub(velocity_at_b, velocity_at_a);
    const double normal_speed = ball_rigid_solver_vec2_dot(relative_velocity, normal);

    result.normal_speed_before_mps = normal_speed;
    result.angular_denominator = angular_denominator;
    result.contact_offset_a_cross_normal = offset_a_cross_normal;
    result.contact_offset_b_cross_normal = offset_b_cross_normal;
    result.contact_point_m = contact_point;

    if (normal_speed < 0.0) {
        const double impulse_magnitude = -((1.0 + config.restitution) * normal_speed) / angular_denominator;
        const BallCollisionVec2 impulse = ball_rigid_solver_vec2_scale(normal, impulse_magnitude);
        const double angular_impulse_a = -ball_rigid_solver_vec2_cross(offset_a, impulse) * inverse_inertia_a;
        const double angular_impulse_b = ball_rigid_solver_vec2_cross(offset_b, impulse) * inverse_inertia_b;

        body_a->velocity_mps = ball_rigid_solver_vec2_sub(
            body_a->velocity_mps,
            ball_rigid_solver_vec2_scale(impulse, inverse_mass_a));
        body_b->velocity_mps = ball_rigid_solver_vec2_add(
            body_b->velocity_mps,
            ball_rigid_solver_vec2_scale(impulse, inverse_mass_b));
        body_a->angular_velocity_radps += angular_impulse_a;
        body_b->angular_velocity_radps += angular_impulse_b;

        result.impulse_applied = true;
        result.normal_impulse_kg_mps = impulse_magnitude;
        result.angular_impulse_a_radps = angular_impulse_a;
        result.angular_impulse_b_radps = angular_impulse_b;
    }

    const double correction_depth = manifold->penetration_depth_m > config.positional_slop_m
        ? manifold->penetration_depth_m - config.positional_slop_m
        : 0.0;
    if (correction_depth > 0.0 && config.positional_correction_percent > 0.0) {
        const double inverse_mass_sum = inverse_mass_a + inverse_mass_b;
        if (!isfinite(inverse_mass_sum) || inverse_mass_sum <= 0.0) {
            return false;
        }
        const double correction_magnitude = (correction_depth * config.positional_correction_percent) / inverse_mass_sum;
        const BallCollisionVec2 correction_a = ball_rigid_solver_vec2_scale(
            normal,
            -correction_magnitude * inverse_mass_a);
        const BallCollisionVec2 correction_b = ball_rigid_solver_vec2_scale(
            normal,
            correction_magnitude * inverse_mass_b);

        body_a->position_m = ball_rigid_solver_vec2_add(body_a->position_m, correction_a);
        body_b->position_m = ball_rigid_solver_vec2_add(body_b->position_m, correction_b);

        result.positional_correction_applied = true;
        result.correction_depth_m = correction_depth;
        result.position_correction_a_m = correction_a;
        result.position_correction_b_m = correction_b;
    }

    if (dt_seconds > 0.0) {
        const double angle_delta_a = body_a->lock_rotation ? 0.0 : body_a->angular_velocity_radps * dt_seconds;
        const double angle_delta_b = body_b->lock_rotation ? 0.0 : body_b->angular_velocity_radps * dt_seconds;
        body_a->angle_rad += angle_delta_a;
        body_b->angle_rad += angle_delta_b;
        result.angle_delta_a_rad = angle_delta_a;
        result.angle_delta_b_rad = angle_delta_b;
        result.angle_integrated = angle_delta_a != 0.0 || angle_delta_b != 0.0;
    }

    *out_result = result;
    return true;
}

bool ball_rigid_solver_apply_contact_friction(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    double dt_seconds,
    BallRigidSolverFrictionResult2D* out_result) {
    if (out_result == NULL) {
        return false;
    }

    BallRigidSolverFrictionResult2D result = {0};
    *out_result = result;

    if (!ball_rigid_body_validate(body_a) ||
        !ball_rigid_body_validate(body_b) ||
        !ball_contact_manifold_validate(manifold) ||
        !ball_rigid_solver_config_validate(config) ||
        !ball_rigid_solver_contact_matches_bodies(body_a, body_b, manifold) ||
        !isfinite(dt_seconds) ||
        dt_seconds < 0.0) {
        return false;
    }

    const double inverse_mass_a = body_a->inverse_mass;
    const double inverse_mass_b = body_b->inverse_mass;
    const double inverse_inertia_a = body_a->lock_rotation ? 0.0 : body_a->inverse_inertia;
    const double inverse_inertia_b = body_b->lock_rotation ? 0.0 : body_b->inverse_inertia;
    const BallCollisionVec2 normal = manifold->normal_from_a_to_b;
    const BallCollisionVec2 contact_point = manifold->contact_points_m[0];
    const BallCollisionVec2 offset_a = ball_rigid_solver_vec2_sub(contact_point, body_a->position_m);
    const BallCollisionVec2 offset_b = ball_rigid_solver_vec2_sub(contact_point, body_b->position_m);
    const double offset_a_cross_normal = ball_rigid_solver_vec2_cross(offset_a, normal);
    const double offset_b_cross_normal = ball_rigid_solver_vec2_cross(offset_b, normal);
    const double angular_denominator =
        inverse_mass_a +
        inverse_mass_b +
        offset_a_cross_normal * offset_a_cross_normal * inverse_inertia_a +
        offset_b_cross_normal * offset_b_cross_normal * inverse_inertia_b;
    if (!isfinite(angular_denominator) || angular_denominator <= 0.0) {
        return false;
    }

    const BallCollisionVec2 velocity_at_a = ball_rigid_solver_vec2_add(
        body_a->velocity_mps,
        ball_rigid_solver_cross_scalar_vec2(body_a->angular_velocity_radps, offset_a));
    const BallCollisionVec2 velocity_at_b = ball_rigid_solver_vec2_add(
        body_b->velocity_mps,
        ball_rigid_solver_cross_scalar_vec2(body_b->angular_velocity_radps, offset_b));
    const BallCollisionVec2 relative_velocity = ball_rigid_solver_vec2_sub(velocity_at_b, velocity_at_a);
    const double normal_speed = ball_rigid_solver_vec2_dot(relative_velocity, normal);

    result.normal.normal_speed_before_mps = normal_speed;
    result.normal.angular_denominator = angular_denominator;
    result.normal.contact_offset_a_cross_normal = offset_a_cross_normal;
    result.normal.contact_offset_b_cross_normal = offset_b_cross_normal;
    result.normal.contact_point_m = contact_point;

    if (normal_speed < 0.0) {
        const double impulse_magnitude = -((1.0 + config.restitution) * normal_speed) / angular_denominator;
        const BallCollisionVec2 impulse = ball_rigid_solver_vec2_scale(normal, impulse_magnitude);
        const double angular_impulse_a = -ball_rigid_solver_vec2_cross(offset_a, impulse) * inverse_inertia_a;
        const double angular_impulse_b = ball_rigid_solver_vec2_cross(offset_b, impulse) * inverse_inertia_b;

        body_a->velocity_mps = ball_rigid_solver_vec2_sub(
            body_a->velocity_mps,
            ball_rigid_solver_vec2_scale(impulse, inverse_mass_a));
        body_b->velocity_mps = ball_rigid_solver_vec2_add(
            body_b->velocity_mps,
            ball_rigid_solver_vec2_scale(impulse, inverse_mass_b));
        body_a->angular_velocity_radps += angular_impulse_a;
        body_b->angular_velocity_radps += angular_impulse_b;

        result.normal.impulse_applied = true;
        result.normal.normal_impulse_kg_mps = impulse_magnitude;
        result.normal.angular_impulse_a_radps = angular_impulse_a;
        result.normal.angular_impulse_b_radps = angular_impulse_b;
    }

    if (config.enable_friction && result.normal.normal_impulse_kg_mps > 0.0) {
        const BallCollisionVec2 friction_velocity_at_a = ball_rigid_solver_vec2_add(
            body_a->velocity_mps,
            ball_rigid_solver_cross_scalar_vec2(body_a->angular_velocity_radps, offset_a));
        const BallCollisionVec2 friction_velocity_at_b = ball_rigid_solver_vec2_add(
            body_b->velocity_mps,
            ball_rigid_solver_cross_scalar_vec2(body_b->angular_velocity_radps, offset_b));
        const BallCollisionVec2 friction_relative_velocity = ball_rigid_solver_vec2_sub(
            friction_velocity_at_b,
            friction_velocity_at_a);
        const double friction_normal_speed = ball_rigid_solver_vec2_dot(friction_relative_velocity, normal);
        const BallCollisionVec2 tangent_candidate = ball_rigid_solver_vec2_sub(
            friction_relative_velocity,
            ball_rigid_solver_vec2_scale(normal, friction_normal_speed));
        const double tangent_length_sq = ball_rigid_solver_vec2_dot(tangent_candidate, tangent_candidate);
        if (isfinite(tangent_length_sq) && tangent_length_sq > 0.000000000001) {
            const double tangent_length = sqrt(tangent_length_sq);
            const BallCollisionVec2 tangent = ball_rigid_solver_vec2_scale(tangent_candidate, 1.0 / tangent_length);
            const double offset_a_cross_tangent = ball_rigid_solver_vec2_cross(offset_a, tangent);
            const double offset_b_cross_tangent = ball_rigid_solver_vec2_cross(offset_b, tangent);
            const double tangent_denominator =
                inverse_mass_a +
                inverse_mass_b +
                offset_a_cross_tangent * offset_a_cross_tangent * inverse_inertia_a +
                offset_b_cross_tangent * offset_b_cross_tangent * inverse_inertia_b;
            if (!isfinite(tangent_denominator) || tangent_denominator <= 0.0) {
                return false;
            }

            const double tangent_speed = ball_rigid_solver_vec2_dot(friction_relative_velocity, tangent);
            const double requested_tangent_impulse = -tangent_speed / tangent_denominator;
            const double max_tangent_impulse = config.friction_coefficient * result.normal.normal_impulse_kg_mps;
            const double tangent_impulse = ball_rigid_solver_clamp(
                requested_tangent_impulse,
                -max_tangent_impulse,
                max_tangent_impulse);
            const BallCollisionVec2 impulse = ball_rigid_solver_vec2_scale(tangent, tangent_impulse);
            const double angular_impulse_a = -ball_rigid_solver_vec2_cross(offset_a, impulse) * inverse_inertia_a;
            const double angular_impulse_b = ball_rigid_solver_vec2_cross(offset_b, impulse) * inverse_inertia_b;

            body_a->velocity_mps = ball_rigid_solver_vec2_sub(
                body_a->velocity_mps,
                ball_rigid_solver_vec2_scale(impulse, inverse_mass_a));
            body_b->velocity_mps = ball_rigid_solver_vec2_add(
                body_b->velocity_mps,
                ball_rigid_solver_vec2_scale(impulse, inverse_mass_b));
            body_a->angular_velocity_radps += angular_impulse_a;
            body_b->angular_velocity_radps += angular_impulse_b;

            result.friction_applied = true;
            result.friction_clamped = tangent_impulse != requested_tangent_impulse;
            result.tangent_speed_before_mps = tangent_speed;
            result.tangent_impulse_kg_mps = tangent_impulse;
            result.max_tangent_impulse_kg_mps = max_tangent_impulse;
            result.tangent_denominator = tangent_denominator;
            result.contact_offset_a_cross_tangent = offset_a_cross_tangent;
            result.contact_offset_b_cross_tangent = offset_b_cross_tangent;
            result.angular_friction_a_radps = angular_impulse_a;
            result.angular_friction_b_radps = angular_impulse_b;
            result.tangent = tangent;
        }
    }

    const double correction_depth = manifold->penetration_depth_m > config.positional_slop_m
        ? manifold->penetration_depth_m - config.positional_slop_m
        : 0.0;
    if (correction_depth > 0.0 && config.positional_correction_percent > 0.0) {
        const double inverse_mass_sum = inverse_mass_a + inverse_mass_b;
        if (!isfinite(inverse_mass_sum) || inverse_mass_sum <= 0.0) {
            return false;
        }
        const double correction_magnitude = (correction_depth * config.positional_correction_percent) / inverse_mass_sum;
        const BallCollisionVec2 correction_a = ball_rigid_solver_vec2_scale(
            normal,
            -correction_magnitude * inverse_mass_a);
        const BallCollisionVec2 correction_b = ball_rigid_solver_vec2_scale(
            normal,
            correction_magnitude * inverse_mass_b);

        body_a->position_m = ball_rigid_solver_vec2_add(body_a->position_m, correction_a);
        body_b->position_m = ball_rigid_solver_vec2_add(body_b->position_m, correction_b);

        result.normal.positional_correction_applied = true;
        result.normal.correction_depth_m = correction_depth;
        result.normal.position_correction_a_m = correction_a;
        result.normal.position_correction_b_m = correction_b;
    }

    if (dt_seconds > 0.0) {
        const double angle_delta_a = body_a->lock_rotation ? 0.0 : body_a->angular_velocity_radps * dt_seconds;
        const double angle_delta_b = body_b->lock_rotation ? 0.0 : body_b->angular_velocity_radps * dt_seconds;
        body_a->angle_rad += angle_delta_a;
        body_b->angle_rad += angle_delta_b;
        result.normal.angle_delta_a_rad = angle_delta_a;
        result.normal.angle_delta_b_rad = angle_delta_b;
        result.normal.angle_integrated = angle_delta_a != 0.0 || angle_delta_b != 0.0;
    }

    *out_result = result;
    return true;
}

bool ball_rigid_solver_result_write_summary(
    const BallRigidSolverResult2D* result,
    int body_a_id,
    int body_b_id,
    char* buffer,
    size_t buffer_size) {
    if (result == NULL ||
        body_a_id < 0 ||
        body_b_id < 0 ||
        body_a_id == body_b_id ||
        buffer == NULL ||
        buffer_size == 0 ||
        !isfinite(result->normal_speed_before_mps) ||
        !isfinite(result->normal_impulse_kg_mps) ||
        !isfinite(result->correction_depth_m) ||
        !isfinite(result->position_correction_a_m.x) ||
        !isfinite(result->position_correction_a_m.y) ||
        !isfinite(result->position_correction_b_m.x) ||
        !isfinite(result->position_correction_b_m.y)) {
        return false;
    }

    const int written = snprintf(
        buffer,
        buffer_size,
        "solve body_a=%d body_b=%d normal_speed=%.3fm/s impulse=%.3fkg_mps correction_depth=%.3fm correction_a=(%.3f,%.3f)m correction_b=(%.3f,%.3f)m applied_impulse=%d applied_position=%d applied_friction=%d",
        body_a_id,
        body_b_id,
        result->normal_speed_before_mps,
        result->normal_impulse_kg_mps,
        result->correction_depth_m,
        result->position_correction_a_m.x,
        result->position_correction_a_m.y,
        result->position_correction_b_m.x,
        result->position_correction_b_m.y,
        result->impulse_applied ? 1 : 0,
        result->positional_correction_applied ? 1 : 0,
        result->friction_applied ? 1 : 0);

    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_rigid_solver_angular_result_write_summary(
    const BallRigidSolverAngularResult2D* result,
    int body_a_id,
    int body_b_id,
    char* buffer,
    size_t buffer_size) {
    if (result == NULL ||
        body_a_id < 0 ||
        body_b_id < 0 ||
        body_a_id == body_b_id ||
        buffer == NULL ||
        buffer_size == 0 ||
        !isfinite(result->normal_speed_before_mps) ||
        !isfinite(result->normal_impulse_kg_mps) ||
        !isfinite(result->angular_denominator) ||
        !isfinite(result->contact_offset_a_cross_normal) ||
        !isfinite(result->contact_offset_b_cross_normal) ||
        !isfinite(result->angular_impulse_a_radps) ||
        !isfinite(result->angular_impulse_b_radps) ||
        !isfinite(result->angle_delta_a_rad) ||
        !isfinite(result->angle_delta_b_rad) ||
        !isfinite(result->correction_depth_m) ||
        !isfinite(result->contact_point_m.x) ||
        !isfinite(result->contact_point_m.y) ||
        !isfinite(result->position_correction_a_m.x) ||
        !isfinite(result->position_correction_a_m.y) ||
        !isfinite(result->position_correction_b_m.x) ||
        !isfinite(result->position_correction_b_m.y)) {
        return false;
    }

    const int written = snprintf(
        buffer,
        buffer_size,
        "angular_solve body_a=%d body_b=%d contact=(%.3f,%.3f)m normal_speed=%.3fm/s impulse=%.3fkg_mps angular_denominator=%.3f rna=%.3f rnb=%.3f angular_impulse_a=%.3frad/s angular_impulse_b=%.3frad/s angle_delta_a=%.3frad angle_delta_b=%.3frad correction_depth=%.3fm correction_a=(%.3f,%.3f)m correction_b=(%.3f,%.3f)m applied_impulse=%d applied_position=%d integrated_angle=%d",
        body_a_id,
        body_b_id,
        result->contact_point_m.x,
        result->contact_point_m.y,
        result->normal_speed_before_mps,
        result->normal_impulse_kg_mps,
        result->angular_denominator,
        result->contact_offset_a_cross_normal,
        result->contact_offset_b_cross_normal,
        result->angular_impulse_a_radps,
        result->angular_impulse_b_radps,
        result->angle_delta_a_rad,
        result->angle_delta_b_rad,
        result->correction_depth_m,
        result->position_correction_a_m.x,
        result->position_correction_a_m.y,
        result->position_correction_b_m.x,
        result->position_correction_b_m.y,
        result->impulse_applied ? 1 : 0,
        result->positional_correction_applied ? 1 : 0,
        result->angle_integrated ? 1 : 0);

    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_rigid_solver_friction_result_write_summary(
    const BallRigidSolverFrictionResult2D* result,
    int body_a_id,
    int body_b_id,
    char* buffer,
    size_t buffer_size) {
    if (result == NULL ||
        body_a_id < 0 ||
        body_b_id < 0 ||
        body_a_id == body_b_id ||
        buffer == NULL ||
        buffer_size == 0 ||
        !isfinite(result->tangent_speed_before_mps) ||
        !isfinite(result->tangent_impulse_kg_mps) ||
        !isfinite(result->max_tangent_impulse_kg_mps) ||
        !isfinite(result->tangent_denominator) ||
        !isfinite(result->contact_offset_a_cross_tangent) ||
        !isfinite(result->contact_offset_b_cross_tangent) ||
        !isfinite(result->angular_friction_a_radps) ||
        !isfinite(result->angular_friction_b_radps) ||
        !isfinite(result->tangent.x) ||
        !isfinite(result->tangent.y)) {
        return false;
    }

    const int written = snprintf(
        buffer,
        buffer_size,
        "friction_solve body_a=%d body_b=%d tangent=(%.3f,%.3f) tangent_speed=%.3fm/s tangent_impulse=%.3fkg_mps max_tangent_impulse=%.3fkg_mps tangent_denominator=%.3f rta=%.3f rtb=%.3f angular_friction_a=%.3frad/s angular_friction_b=%.3frad/s applied_friction=%d friction_clamped=%d",
        body_a_id,
        body_b_id,
        result->tangent.x,
        result->tangent.y,
        result->tangent_speed_before_mps,
        result->tangent_impulse_kg_mps,
        result->max_tangent_impulse_kg_mps,
        result->tangent_denominator,
        result->contact_offset_a_cross_tangent,
        result->contact_offset_b_cross_tangent,
        result->angular_friction_a_radps,
        result->angular_friction_b_radps,
        result->friction_applied ? 1 : 0,
        result->friction_clamped ? 1 : 0);

    return written >= 0 && (size_t)written < buffer_size;
}
