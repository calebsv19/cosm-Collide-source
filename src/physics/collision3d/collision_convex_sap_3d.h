#ifndef BALL_COLLISION_CONVEX_SAP_3D_H
#define BALL_COLLISION_CONVEX_SAP_3D_H

#include <stdint.h>

#include "physics/collision3d/collision_convex_broadphase_3d.h"

typedef struct BallCollisionConvexSapProxy3D {
  uint64_t stable_id;
  bool is_static;
  BallGjkShape3D shape;
} BallCollisionConvexSapProxy3D;

typedef struct BallCollisionConvexSapPair3D {
  uint64_t stable_id_a;
  uint64_t stable_id_b;
  size_t source_index_a;
  size_t source_index_b;
} BallCollisionConvexSapPair3D;

typedef enum BallCollisionConvexSapFailure3D {
  BALL_COLLISION_CONVEX_SAP_FAILURE_3D_NONE = 0,
  BALL_COLLISION_CONVEX_SAP_FAILURE_3D_INVALID_ARGUMENT,
  BALL_COLLISION_CONVEX_SAP_FAILURE_3D_INVALID_PROXY,
  BALL_COLLISION_CONVEX_SAP_FAILURE_3D_ALLOCATION,
  BALL_COLLISION_CONVEX_SAP_FAILURE_3D_PAIR_CAPACITY
} BallCollisionConvexSapFailure3D;

typedef struct BallCollisionConvexSapResult3D {
  BallCollisionConvexSapFailure3D failure_kind;
  size_t proxy_count;
  size_t possible_pairs;
  size_t x_interval_pairs;
  size_t yz_aabb_tests;
  size_t static_static_skips;
  size_t rejected_pairs;
  size_t candidate_pairs;
  size_t active_peak;
  bool capacity_exceeded;
} BallCollisionConvexSapResult3D;

bool ball_collision_convex_sap_3d_discover(
    const BallCollisionConvexSapProxy3D *proxies, size_t proxy_count,
    double aabb_padding_m, bool include_static_static,
    BallCollisionConvexSapPair3D *pairs, size_t pair_capacity,
    size_t *out_pair_count, BallCollisionConvexSapResult3D *out_result);

const char *ball_collision_convex_sap_3d_failure_name(
    BallCollisionConvexSapFailure3D failure);

#endif
