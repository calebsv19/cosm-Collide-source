#ifndef BALL_COLLISION_STATIC_MESH_CAST_3D_H
#define BALL_COLLISION_STATIC_MESH_CAST_3D_H

#include "physics/collision3d/collision_convex_cast_3d.h"
#include "physics/collision3d/collision_static_mesh_bvh_3d.h"

typedef enum BallCollisionStaticMeshCastFailure3D {
  BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_NONE = 0,
  BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_INVALID_ARGUMENT,
  BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_ENVELOPE,
  BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_ALLOCATION,
  BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_QUERY,
  BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_TRIANGLE,
  BALL_COLLISION_STATIC_MESH_CAST_FAILURE_3D_CAST
} BallCollisionStaticMeshCastFailure3D;

typedef struct BallCollisionStaticMeshCastResult3D {
  BallCollisionStaticMeshCastFailure3D failure_kind;
  bool hit;
  size_t triangle_index;
  double toi_fraction;
  BallCollisionConvexCastResult3D earliest_cast;
  BallCollisionStaticMeshQuery3D broadphase;
  size_t one_sided_rejections;
  size_t triangle_casts;
  int distance_queries;
  int interval_rescue_intervals;
} BallCollisionStaticMeshCastResult3D;

bool ball_collision_static_mesh_cast_3d(
    const BallCollisionConvexMotion3D *moving,
    const BallCollisionStaticMesh3D *mesh,
    const BallCollisionConvexCastConfig3D *config,
    BallCollisionStaticMeshCastResult3D *out_result);

const char *ball_collision_static_mesh_cast_3d_failure_name(
    BallCollisionStaticMeshCastFailure3D failure);

#endif
