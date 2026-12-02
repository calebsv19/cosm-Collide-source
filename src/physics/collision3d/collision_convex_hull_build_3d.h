#ifndef BALL_COLLISION_CONVEX_HULL_BUILD_3D_H
#define BALL_COLLISION_CONVEX_HULL_BUILD_3D_H

#include "physics/collision3d/collision_convex_asset_3d.h"

typedef enum BallCollisionConvexHullBuild3DFailure {
    BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_NONE = 0,
    BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_INVALID_INPUT,
    BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_ALLOCATION,
    BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_INSUFFICIENT_POINTS,
    BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_COLLINEAR,
    BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_COPLANAR,
    BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_TOPOLOGY,
    BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_ASSET
} BallCollisionConvexHullBuild3DFailure;

bool ball_collision_convex_hull_build_3d_from_points(
    const char* asset_id,
    const BallCollisionVec3* points,
    size_t point_count,
    BallCollisionConvexAsset3D* out_asset,
    BallCollisionConvexHullBuild3DFailure* out_failure);

bool ball_collision_convex_hull_build_3d_from_mesh_source(
    const BallCollisionMeshSource3D* source,
    BallCollisionConvexAsset3D* out_asset,
    BallCollisionConvexHullBuild3DFailure* out_failure);

const char* ball_collision_convex_hull_build_3d_failure_name(
    BallCollisionConvexHullBuild3DFailure failure);

#endif
