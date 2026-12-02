#include "physics/rigid3d/rigid_gravity_frame_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>

BallCollisionVec3 ball_rigid_gravity_z_up_3d(double magnitude_mps2) {
    if (!isfinite(magnitude_mps2) || magnitude_mps2 < 0.0)
        return (BallCollisionVec3){NAN, NAN, NAN};
    return (BallCollisionVec3){0.0, 0.0, -magnitude_mps2};
}

bool ball_rigid_gravity_vector_3d_validate(BallCollisionVec3 gravity_mps2) {
    const double length = ball_collision_geometry_vec3_length(gravity_mps2);
    return isfinite(length) && length > 0.0 && length <= 1000.0;
}

bool ball_rigid_gravity_support_up_3d(
    BallCollisionVec3 gravity_mps2, BallCollisionVec3* output) {
    if (!output || !ball_rigid_gravity_vector_3d_validate(gravity_mps2))
        return false;
    return ball_collision_geometry_vec3_normalize(
        ball_collision_geometry_vec3_scale(gravity_mps2, -1.0), output);
}

bool ball_rigid_gravity_integrate_velocity_3d(
    BallRigidBody3D* body, BallCollisionVec3 gravity_mps2, double dt_s) {
    if (!body || body->is_static || !ball_rigid_body_validate_3d(body) ||
        !ball_rigid_gravity_vector_3d_validate(gravity_mps2) ||
        !isfinite(dt_s) || !(dt_s > 0.0))
        return false;
    body->velocity_mps = ball_collision_geometry_vec3_add(
        body->velocity_mps,
        ball_collision_geometry_vec3_scale(gravity_mps2, dt_s));
    return ball_rigid_body_validate_3d(body);
}

bool ball_rigid_gravity_potential_energy_3d(
    const BallRigidBody3D* body, BallCollisionVec3 gravity_mps2,
    double* output_j) {
    if (!body || !output_j || !ball_rigid_body_validate_3d(body) ||
        !ball_rigid_gravity_vector_3d_validate(gravity_mps2))
        return false;
    const double potential = -body->mass_kg *
        ball_collision_geometry_vec3_dot(gravity_mps2, body->position_m);
    if (!isfinite(potential))
        return false;
    *output_j = potential;
    return true;
}
