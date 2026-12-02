#ifndef BALL_BOUNCE_RIGID_ORIENTED_BOX_BOUNDS_3D_H
#define BALL_BOUNCE_RIGID_ORIENTED_BOX_BOUNDS_3D_H

#include <stdbool.h>

#include "physics/rigid3d/rigid_contact_point_solver_3d.h"

typedef struct BallRigid3DOrientedBoundsResult {
    int contact_count;
    int response_count;
    int correction_count;
    bool inside_bounds_after;
} BallRigid3DOrientedBoundsResult;

bool ball_rigid3d_oriented_box_inside_bounds(
    const BallRigidBody3D* body, BallCollisionVec3 bounds_min_m, BallCollisionVec3 bounds_max_m);
bool ball_rigid3d_resolve_oriented_box_bounds(
    BallRigidBody3D* body, BallCollisionVec3 bounds_min_m, BallCollisionVec3 bounds_max_m,
    double restitution, BallRigid3DOrientedBoundsResult* out_result);

#endif
