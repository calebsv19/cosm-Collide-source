#ifndef BALL_BOUNCE_COLLISION_CONVEX_CAST_ROTATING_3D_H
#define BALL_BOUNCE_COLLISION_CONVEX_CAST_ROTATING_3D_H

#include "physics/collision3d/collision_convex_cast_3d.h"

bool ball_collision_convex_cast_rotating_3d(
    const BallCollisionConvexMotion3D* motion_a,
    const BallCollisionConvexMotion3D* motion_b,
    const BallCollisionConvexCastConfig3D* config,
    BallCollisionConvexCastResult3D* out_result);

#endif
