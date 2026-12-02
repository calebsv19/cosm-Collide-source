#include "physics/rigid3d/rigid_obb_pair_solver_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>

static BallCollisionQuat3D obb_solver_quat_normalize(BallCollisionQuat3D q) {
    const double length = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (!isfinite(length) || length <= 0.0) {
        return ball_collision_quat3d_identity();
    }
    return (BallCollisionQuat3D){q.w / length, q.x / length, q.y / length, q.z / length};
}

static BallCollisionQuat3D obb_solver_quat_mul(BallCollisionQuat3D lhs, BallCollisionQuat3D rhs) {
    return (BallCollisionQuat3D){
        lhs.w * rhs.w - lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z,
        lhs.w * rhs.x + lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y,
        lhs.w * rhs.y - lhs.x * rhs.z + lhs.y * rhs.w + lhs.z * rhs.x,
        lhs.w * rhs.z + lhs.x * rhs.y - lhs.y * rhs.x + lhs.z * rhs.w};
}

static BallCollisionVec3 obb_solver_rotate(BallCollisionQuat3D q, BallCollisionVec3 value) {
    const BallCollisionQuat3D n = obb_solver_quat_normalize(q);
    const BallCollisionQuat3D vector = {0.0, value.x, value.y, value.z};
    const BallCollisionQuat3D conjugate = {n.w, -n.x, -n.y, -n.z};
    const BallCollisionQuat3D rotated = obb_solver_quat_mul(obb_solver_quat_mul(n, vector), conjugate);
    return ball_collision_vec3(rotated.x, rotated.y, rotated.z);
}

static BallCollisionVec3 obb_solver_inverse_rotate(BallCollisionQuat3D q, BallCollisionVec3 value) {
    return obb_solver_rotate((BallCollisionQuat3D){q.w, -q.x, -q.y, -q.z}, value);
}

static BallCollisionVec3 obb_solver_apply_world_inverse_inertia(
    const BallRigidBody3D* body,
    BallCollisionVec3 world_vector) {
    const BallCollisionVec3 local = obb_solver_inverse_rotate(body->orientation, world_vector);
    const BallCollisionVec3 scaled = ball_collision_vec3(
        local.x * body->inverse_inertia.x,
        local.y * body->inverse_inertia.y,
        local.z * body->inverse_inertia.z);
    return obb_solver_rotate(body->orientation, scaled);
}

BallRigid3DObbPairSolverConfig ball_rigid3d_obb_pair_solver_config(double restitution) {
    return (BallRigid3DObbPairSolverConfig){.restitution = restitution, .position_correction_fraction = 1.0};
}

bool ball_rigid3d_obb_pair_solve(
    BallRigidBody3D* body_a,
    BallRigidBody3D* body_b,
    const BallOrientedBoxContactResult3D* contact,
    BallRigid3DObbPairSolverConfig config,
    BallRigid3DObbPairSolveResult* out_result) {
    if (body_a == NULL || body_b == NULL || contact == NULL || out_result == NULL ||
        !ball_rigid_body_validate_3d(body_a) || !ball_rigid_body_validate_3d(body_b) ||
        !ball_contact_manifold_3d_validate(&contact->manifold) ||
        body_a->id != contact->manifold.body_a_id || body_b->id != contact->manifold.body_b_id ||
        !isfinite(config.restitution) || config.restitution < 0.0 || config.restitution > 1.0 ||
        !isfinite(config.position_correction_fraction) || config.position_correction_fraction < 0.0 ||
        config.position_correction_fraction > 1.0) {
        return false;
    }
    const BallCollisionVec3 point = contact->manifold.contact_points_m[0];
    const BallCollisionVec3 normal = ball_collision_geometry_vec3_scale(contact->manifold.normal_from_a_to_b, -1.0);
    const BallCollisionVec3 r_a = ball_collision_geometry_vec3_sub(point, body_a->position_m);
    const BallCollisionVec3 r_b = ball_collision_geometry_vec3_sub(point, body_b->position_m);
    const BallCollisionVec3 velocity_a = ball_collision_geometry_vec3_add(
        body_a->velocity_mps, ball_collision_geometry_vec3_cross(body_a->angular_velocity_radps, r_a));
    const BallCollisionVec3 velocity_b = ball_collision_geometry_vec3_add(
        body_b->velocity_mps, ball_collision_geometry_vec3_cross(body_b->angular_velocity_radps, r_b));
    const double speed_before = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(velocity_a, velocity_b), normal);
    const BallCollisionVec3 ra_cross_n = ball_collision_geometry_vec3_cross(r_a, normal);
    const BallCollisionVec3 rb_cross_n = ball_collision_geometry_vec3_cross(r_b, normal);
    const double effective_inverse_mass = body_a->inverse_mass + body_b->inverse_mass +
        ball_collision_geometry_vec3_dot(
            ball_collision_geometry_vec3_cross(obb_solver_apply_world_inverse_inertia(body_a, ra_cross_n), r_a), normal) +
        ball_collision_geometry_vec3_dot(
            ball_collision_geometry_vec3_cross(obb_solver_apply_world_inverse_inertia(body_b, rb_cross_n), r_b), normal);
    if (!isfinite(effective_inverse_mass) || effective_inverse_mass <= 0.0) {
        return false;
    }
    BallRigid3DObbPairSolveResult result = {
        .contact_point_m = point,
        .normal_from_b_to_a = normal,
        .offset_a_m = r_a,
        .offset_b_m = r_b,
        .penetration_m = contact->manifold.penetration_depth_m,
        .normal_speed_before_mps = speed_before,
        .feature = contact->feature,
        .manifold_point_count = contact->manifold.contact_point_count,
    };
    if (speed_before < 0.0) {
        result.normal_impulse_kg_mps = -(1.0 + config.restitution) * speed_before / effective_inverse_mass;
        const BallCollisionVec3 impulse = ball_collision_geometry_vec3_scale(normal, result.normal_impulse_kg_mps);
        body_a->velocity_mps = ball_collision_geometry_vec3_add(body_a->velocity_mps,
            ball_collision_geometry_vec3_scale(impulse, body_a->inverse_mass));
        body_b->velocity_mps = ball_collision_geometry_vec3_sub(body_b->velocity_mps,
            ball_collision_geometry_vec3_scale(impulse, body_b->inverse_mass));
        result.angular_delta_a_radps = obb_solver_apply_world_inverse_inertia(body_a,
            ball_collision_geometry_vec3_cross(r_a, impulse));
        result.angular_delta_b_radps = obb_solver_apply_world_inverse_inertia(body_b,
            ball_collision_geometry_vec3_cross(r_b, ball_collision_geometry_vec3_scale(impulse, -1.0)));
        body_a->angular_velocity_radps = ball_collision_geometry_vec3_add(body_a->angular_velocity_radps, result.angular_delta_a_radps);
        body_b->angular_velocity_radps = ball_collision_geometry_vec3_add(body_b->angular_velocity_radps, result.angular_delta_b_radps);
        result.response_applied = 1;
        result.angular_response_applied = ball_collision_geometry_vec3_length(result.angular_delta_a_radps) > 0.000001 ||
            ball_collision_geometry_vec3_length(result.angular_delta_b_radps) > 0.000001;
    }
    const double inverse_mass_sum = body_a->inverse_mass + body_b->inverse_mass;
    const double correction = result.penetration_m * config.position_correction_fraction;
    body_a->position_m = ball_collision_geometry_vec3_add(body_a->position_m,
        ball_collision_geometry_vec3_scale(normal, correction * body_a->inverse_mass / inverse_mass_sum));
    body_b->position_m = ball_collision_geometry_vec3_sub(body_b->position_m,
        ball_collision_geometry_vec3_scale(normal, correction * body_b->inverse_mass / inverse_mass_sum));
    const BallCollisionVec3 after_a = ball_collision_geometry_vec3_add(
        body_a->velocity_mps, ball_collision_geometry_vec3_cross(body_a->angular_velocity_radps, r_a));
    const BallCollisionVec3 after_b = ball_collision_geometry_vec3_add(
        body_b->velocity_mps, ball_collision_geometry_vec3_cross(body_b->angular_velocity_radps, r_b));
    result.normal_speed_after_mps = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(after_a, after_b), normal);
    if (!ball_rigid_body_validate_3d(body_a) || !ball_rigid_body_validate_3d(body_b)) {
        return false;
    }
    *out_result = result;
    return true;
}
