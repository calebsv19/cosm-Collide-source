#ifndef BALL_RIGID_MOTION_PLANE_CONSTRAINT_3D_H
#define BALL_RIGID_MOTION_PLANE_CONSTRAINT_3D_H

#include "physics/rigid3d/rigid_body_3d.h"

typedef enum BallRigid3DMotionPlane {
    BALL_RIGID3D_MOTION_PLANE_XY = 0,
    BALL_RIGID3D_MOTION_PLANE_YZ = 1,
    BALL_RIGID3D_MOTION_PLANE_XZ = 2,
} BallRigid3DMotionPlane;

typedef struct BallRigid3DMotionPlaneConstraint {
    BallRigid3DMotionPlane plane;
    double translation_anchor_m;
    size_t correction_steps;
    double peak_rejected_linear_mps;
    double peak_rejected_angular_radps;
    double cumulative_rejected_linear_mps;
    double cumulative_rejected_angular_radps;
} BallRigid3DMotionPlaneConstraint;

bool ball_rigid3d_motion_plane_constraint_init(
    BallRigid3DMotionPlaneConstraint* constraint,
    BallRigid3DMotionPlane plane,
    const BallRigidBody3D* body);
bool ball_rigid3d_motion_plane_constraint_apply(
    BallRigid3DMotionPlaneConstraint* constraint,
    BallRigidBody3D* body);

#endif
