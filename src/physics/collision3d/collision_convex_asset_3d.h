#ifndef BALL_COLLISION_CONVEX_ASSET_3D_H
#define BALL_COLLISION_CONVEX_ASSET_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision3d/collision_polyhedron_mass_3d.h"

typedef struct BallCollisionConvexAssetFace3D {
    size_t vertex_indices[3];
    BallCollisionVec3 outward_normal;
} BallCollisionConvexAssetFace3D;

typedef struct BallCollisionConvexAsset3D {
    char asset_id[64];
    size_t vertex_count;
    BallCollisionVec3* local_vertices;
    size_t face_count;
    BallCollisionConvexAssetFace3D* faces;
    size_t neighbor_index_count;
    size_t* neighbor_offsets;
    size_t* neighbor_indices;
    BallCollisionVec3 local_centroid_m;
    BallCollisionAabb3D local_aabb;
    double volume_m3;
    BallCollisionMat3D unit_mass_inertia_center_m2;
} BallCollisionConvexAsset3D;

typedef enum BallCollisionConvexAsset3DFailure {
    BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_NONE = 0,
    BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_INVALID_SOURCE,
    BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_ALLOCATION,
    BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_MASS_PROPERTIES,
    BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_FACE,
    BALL_COLLISION_CONVEX_ASSET_3D_FAILURE_NON_CONVEX
} BallCollisionConvexAsset3DFailure;

void ball_collision_convex_asset_3d_init(BallCollisionConvexAsset3D* asset);
void ball_collision_convex_asset_3d_free(BallCollisionConvexAsset3D* asset);
bool ball_collision_convex_asset_3d_from_mesh_source(
    const BallCollisionMeshSource3D* source,
    BallCollisionConvexAsset3D* out_asset,
    BallCollisionConvexAsset3DFailure* out_failure);
bool ball_collision_convex_asset_3d_validate(const BallCollisionConvexAsset3D* asset);
bool ball_collision_convex_asset_3d_support(
    const BallCollisionConvexAsset3D* asset,
    BallCollisionVec3 local_direction,
    size_t* out_vertex_index,
    BallCollisionVec3* out_local_point);
bool ball_collision_convex_asset_3d_build_adjacency(
    BallCollisionConvexAsset3D* asset);
bool ball_collision_convex_asset_3d_support_accelerated(
    const BallCollisionConvexAsset3D* asset,
    BallCollisionVec3 local_direction,
    size_t seed_vertex_index,
    size_t* out_vertex_index,
    BallCollisionVec3* out_local_point,
    size_t* out_vertices_visited);
const char* ball_collision_convex_asset_3d_failure_name(BallCollisionConvexAsset3DFailure failure);

#endif
