#ifndef BALL_COLLISION_MESH_SOURCE_3D_H
#define BALL_COLLISION_MESH_SOURCE_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "core_mesh_asset.h"
#include "physics/collision3d/collision_geometry_3d.h"

typedef enum BallCollisionMeshSource3DFailure {
    BALL_COLLISION_MESH_SOURCE_3D_FAILURE_NONE = 0,
    BALL_COLLISION_MESH_SOURCE_3D_FAILURE_NULL,
    BALL_COLLISION_MESH_SOURCE_3D_FAILURE_CONTRACT,
    BALL_COLLISION_MESH_SOURCE_3D_FAILURE_CAPACITY,
    BALL_COLLISION_MESH_SOURCE_3D_FAILURE_VERTEX,
    BALL_COLLISION_MESH_SOURCE_3D_FAILURE_TRIANGLE,
    BALL_COLLISION_MESH_SOURCE_3D_FAILURE_DEGENERATE,
    BALL_COLLISION_MESH_SOURCE_3D_FAILURE_BOUNDS,
    BALL_COLLISION_MESH_SOURCE_3D_FAILURE_EDGE_MANIFOLD,
    BALL_COLLISION_MESH_SOURCE_3D_FAILURE_WINDING,
    BALL_COLLISION_MESH_SOURCE_3D_FAILURE_DISCONNECTED,
    BALL_COLLISION_MESH_SOURCE_3D_FAILURE_ALLOCATION
} BallCollisionMeshSource3DFailure;

typedef struct BallCollisionMeshSource3D {
    char asset_id[64];
    const CoreMeshAssetRuntimeVertex* vertices;
    size_t vertex_count;
    const CoreMeshAssetRuntimeTriangle* triangles;
    size_t triangle_count;
    BallCollisionAabb3D local_bounds;
    size_t connected_component_count;
    bool closed_manifold;
    bool consistently_wound;
} BallCollisionMeshSource3D;

enum {
    BALL_COLLISION_MESH_SOURCE_3D_MAX_VERTICES = 1048576,
    BALL_COLLISION_MESH_SOURCE_3D_MAX_TRIANGLES = 3000000
};

bool ball_collision_mesh_source_3d_from_runtime_document(
    const CoreMeshAssetRuntimeDocument* document,
    BallCollisionMeshSource3D* out_source,
    BallCollisionMeshSource3DFailure* out_failure);
bool ball_collision_mesh_source_3d_from_runtime_document_for_decomposition(
    const CoreMeshAssetRuntimeDocument* document,
    BallCollisionMeshSource3D* out_source,
    BallCollisionMeshSource3DFailure* out_failure);
bool ball_collision_mesh_source_3d_from_runtime_document_for_static_surface(
    const CoreMeshAssetRuntimeDocument* document,
    BallCollisionMeshSource3D* out_source,
    BallCollisionMeshSource3DFailure* out_failure);
bool ball_collision_mesh_source_3d_validate(const BallCollisionMeshSource3D* source);
bool ball_collision_mesh_source_3d_validate_for_decomposition(
    const BallCollisionMeshSource3D* source);
bool ball_collision_mesh_source_3d_validate_for_static_surface(
    const BallCollisionMeshSource3D* source);
const char* ball_collision_mesh_source_3d_failure_name(BallCollisionMeshSource3DFailure failure);

#endif
