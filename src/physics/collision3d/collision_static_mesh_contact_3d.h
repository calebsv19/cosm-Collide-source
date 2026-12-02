#ifndef BALL_COLLISION_STATIC_MESH_CONTACT_3D_H
#define BALL_COLLISION_STATIC_MESH_CONTACT_3D_H

#include "physics/collision3d/collision_gjk_distance_3d.h"
#include "physics/collision3d/collision_static_mesh_bvh_3d.h"

enum { BALL_COLLISION_STATIC_MESH_3D_MAX_CONTACTS = 8 };

typedef struct BallCollisionStaticMeshContactPoint3D {
  BallCollisionVec3 point_m;
  BallCollisionVec3 normal_from_shape_to_mesh;
  double penetration_depth_m;
  size_t triangle_index;
  unsigned long long feature_id;
  size_t welded_triangle_count;
} BallCollisionStaticMeshContactPoint3D;

typedef struct BallCollisionStaticMeshContactPatch3D {
  size_t contact_count;
  BallCollisionStaticMeshContactPoint3D
      contacts[BALL_COLLISION_STATIC_MESH_3D_MAX_CONTACTS];
  BallCollisionStaticMeshQuery3D broadphase;
  size_t triangle_queries;
  size_t one_sided_rejections;
  size_t seam_merges;
  size_t capacity_drops;
} BallCollisionStaticMeshContactPatch3D;

bool ball_collision_static_mesh_contact_patch_3d(
    const BallGjkShape3D *shape, const BallCollisionStaticMesh3D *mesh,
    double contact_margin_m, BallCollisionStaticMeshContactPatch3D *out_patch);

#endif
