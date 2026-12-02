#ifndef BALL_COLLISION_STATIC_MESH_BVH_3D_H
#define BALL_COLLISION_STATIC_MESH_BVH_3D_H
#include "physics/collision3d/collision_mesh_source_3d.h"
typedef struct BallCollisionStaticMeshBvhNode3D {
  BallCollisionAabb3D bounds;
  size_t left, right, start, count;
  bool leaf;
} BallCollisionStaticMeshBvhNode3D;
typedef struct BallCollisionStaticMesh3D {
  char asset_id[64];
  const BallCollisionMeshSource3D *source;
  BallCollisionVec3 position_m;
  BallCollisionQuat3D orientation;
  bool one_sided;
  size_t node_count;
  BallCollisionStaticMeshBvhNode3D *nodes;
  size_t *triangle_indices;
} BallCollisionStaticMesh3D;
typedef struct BallCollisionStaticMeshQuery3D {
  size_t nodes_visited, leaves_visited, triangles_considered, triangle_count;
} BallCollisionStaticMeshQuery3D;
void ball_collision_static_mesh_3d_init(BallCollisionStaticMesh3D *mesh);
void ball_collision_static_mesh_3d_free(BallCollisionStaticMesh3D *mesh);
bool ball_collision_static_mesh_3d_build(
    const BallCollisionMeshSource3D *source, BallCollisionVec3 position_m,
    BallCollisionQuat3D orientation, bool one_sided,
    BallCollisionStaticMesh3D *out);
bool ball_collision_static_mesh_3d_query_aabb(
    const BallCollisionStaticMesh3D *mesh,
    const BallCollisionAabb3D *world_bounds, size_t *triangle_indices,
    size_t capacity, BallCollisionStaticMeshQuery3D *out_query);
bool ball_collision_static_mesh_3d_validate(
    const BallCollisionStaticMesh3D *mesh);
bool ball_collision_static_mesh_3d_triangle_world(
    const BallCollisionStaticMesh3D *mesh, size_t triangle_index,
    BallCollisionVec3 out_vertices_m[3], BallCollisionVec3 *out_normal);
#endif
