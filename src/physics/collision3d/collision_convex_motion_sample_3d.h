#ifndef BALL_BOUNCE_COLLISION_CONVEX_MOTION_SAMPLE_3D_H
#define BALL_BOUNCE_COLLISION_CONVEX_MOTION_SAMPLE_3D_H

#include "physics/collision3d/collision_convex_motion_3d.h"

bool ball_collision_convex_motion_3d_angular_travel(
    BallCollisionQuat3D start,
    BallCollisionQuat3D end,
    double* out_radians);
bool ball_collision_convex_motion_3d_sample_shape(
    const BallCollisionConvexMotion3D* motion,
    double fraction,
    BallGjkShape3D* out_shape);

#endif
