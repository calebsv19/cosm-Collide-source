#ifndef BALL_COLLISION_MESH_CONVEX_HULL_3D_H
#define BALL_COLLISION_MESH_CONVEX_HULL_3D_H

#include "physics/collision3d/collision_convex_hull_3d.h"
#include "physics/collision3d/collision_mesh_source_3d.h"

typedef enum BallCollisionMeshHull3DFailure {
    BALL_COLLISION_MESH_HULL_3D_FAILURE_NONE = 0,
    BALL_COLLISION_MESH_HULL_3D_FAILURE_INVALID_SOURCE,
    BALL_COLLISION_MESH_HULL_3D_FAILURE_CAPACITY,
    BALL_COLLISION_MESH_HULL_3D_FAILURE_VOLUME,
    BALL_COLLISION_MESH_HULL_3D_FAILURE_NON_CONVEX
} BallCollisionMeshHull3DFailure;

bool ball_collision_mesh_source_3d_to_fixed_convex_hull(
    const BallCollisionMeshSource3D* source,
    BallCollisionConvexHull3D* out_hull,
    BallCollisionMeshHull3DFailure* out_failure);
const char* ball_collision_mesh_hull_3d_failure_name(BallCollisionMeshHull3DFailure failure);

#endif
