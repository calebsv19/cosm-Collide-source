#include "physics/rigid3d/rigid_motion_plane_constraint_3d.h"

#include <math.h>
#include <string.h>

bool ball_rigid3d_motion_plane_constraint_init(
    BallRigid3DMotionPlaneConstraint* constraint,
    BallRigid3DMotionPlane plane,
    const BallRigidBody3D* body) {
    if (constraint == NULL || body == NULL || body->is_static ||
        (plane != BALL_RIGID3D_MOTION_PLANE_XY &&
         plane != BALL_RIGID3D_MOTION_PLANE_YZ &&
         plane != BALL_RIGID3D_MOTION_PLANE_XZ)) return false;
    memset(constraint, 0, sizeof(*constraint));
    constraint->plane = plane;
    constraint->translation_anchor_m = plane == BALL_RIGID3D_MOTION_PLANE_XY
        ? body->position_m.z : plane == BALL_RIGID3D_MOTION_PLANE_YZ
            ? body->position_m.x : body->position_m.y;
    return true;
}

bool ball_rigid3d_motion_plane_constraint_apply(
    BallRigid3DMotionPlaneConstraint* constraint,
    BallRigidBody3D* body) {
    if (constraint == NULL || body == NULL || body->is_static) return false;
    double rejected_linear;
    double rejected_angular;
    if (constraint->plane == BALL_RIGID3D_MOTION_PLANE_XY) {
        rejected_linear = fabs(body->velocity_mps.z);
        rejected_angular = hypot(body->angular_velocity_radps.x,
                                 body->angular_velocity_radps.y);
        body->position_m.z = constraint->translation_anchor_m;
        body->velocity_mps.z = 0.0;
        body->angular_velocity_radps.x = 0.0;
        body->angular_velocity_radps.y = 0.0;
    } else if (constraint->plane == BALL_RIGID3D_MOTION_PLANE_YZ) {
        rejected_linear = fabs(body->velocity_mps.x);
        rejected_angular = hypot(body->angular_velocity_radps.y,
                                 body->angular_velocity_radps.z);
        body->position_m.x = constraint->translation_anchor_m;
        body->velocity_mps.x = 0.0;
        body->angular_velocity_radps.y = 0.0;
        body->angular_velocity_radps.z = 0.0;
    } else if (constraint->plane == BALL_RIGID3D_MOTION_PLANE_XZ) {
        rejected_linear = fabs(body->velocity_mps.y);
        rejected_angular = hypot(body->angular_velocity_radps.x,
                                 body->angular_velocity_radps.z);
        body->position_m.y = constraint->translation_anchor_m;
        body->velocity_mps.y = 0.0;
        body->angular_velocity_radps.x = 0.0;
        body->angular_velocity_radps.z = 0.0;
    } else {
        return false;
    }
    if (rejected_linear > 1.0e-12 || rejected_angular > 1.0e-12)
        ++constraint->correction_steps;
    constraint->peak_rejected_linear_mps = fmax(
        constraint->peak_rejected_linear_mps, rejected_linear);
    constraint->peak_rejected_angular_radps = fmax(
        constraint->peak_rejected_angular_radps, rejected_angular);
    constraint->cumulative_rejected_linear_mps += rejected_linear;
    constraint->cumulative_rejected_angular_radps += rejected_angular;
    return ball_rigid_body_validate_3d(body);
}
