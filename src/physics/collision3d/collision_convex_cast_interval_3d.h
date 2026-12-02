#ifndef BALL_BOUNCE_COLLISION_CONVEX_CAST_INTERVAL_3D_H
#define BALL_BOUNCE_COLLISION_CONVEX_CAST_INTERVAL_3D_H

#include "physics/collision3d/collision_convex_cast_3d.h"

enum {
    BALL_COLLISION_CONVEX_CAST_INTERVAL_3D_MAX_INTERVALS = 4096,
    BALL_COLLISION_CONVEX_CAST_INTERVAL_3D_MAX_DEPTH = 32
};

/* Bounded recovery for a rotating conservative-advancement iteration limit.
 * Returns true when the result was resolved to HIT or NO_HIT. Returns false
 * with a still-valid ITERATION_LIMIT result when the interval budget cannot
 * prove either outcome. */
bool ball_collision_convex_cast_interval_rescue_3d(
    const BallCollisionConvexMotion3D* motion_a,
    const BallCollisionConvexMotion3D* motion_b,
    const BallCollisionConvexCastConfig3D* config,
    const BallCollisionConvexCastResult3D* exhausted,
    BallCollisionConvexCastResult3D* out_result);

#endif
