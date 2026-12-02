#ifndef BALL_BOUNCE_COLLISION_CONVEX_BROADPHASE_3D_H
#define BALL_BOUNCE_COLLISION_CONVEX_BROADPHASE_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision3d/collision_gjk_3d.h"

enum {
    BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PROXIES = 8,
    BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PAIRS = 28
};

typedef struct BallCollisionConvexBroadphaseProxy3D {
    int source_index;
    int body_id;
    bool is_static;
    BallGjkShape3D shape;
} BallCollisionConvexBroadphaseProxy3D;

typedef struct BallCollisionConvexBroadphasePair3D {
    int source_a_index;
    int source_b_index;
    int body_a_id;
    int body_b_id;
} BallCollisionConvexBroadphasePair3D;

typedef struct BallCollisionConvexBroadphaseConfig3D {
    int pair_capacity;
    double aabb_padding_m;
    bool include_static_static;
} BallCollisionConvexBroadphaseConfig3D;

typedef enum BallCollisionConvexBroadphaseFailureKind3D {
    BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_NONE = 0,
    BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_INVALID_ARGUMENT,
    BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_INVALID_CONFIG,
    BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_INVALID_PROXY,
    BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_AABB_BUILD,
    BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_PAIR_CAPACITY
} BallCollisionConvexBroadphaseFailureKind3D;

typedef struct BallCollisionConvexBroadphaseResult3D {
    BallCollisionConvexBroadphaseFailureKind3D failure_kind;
    int proxy_count;
    int pair_capacity;
    int possible_pairs;
    int pairs_visited;
    int static_static_skips;
    int aabb_tests;
    int rejected_pairs;
    int candidate_pairs;
    int high_water_mark;
    int failure_source_a_index;
    int failure_source_b_index;
    int failure_body_a_id;
    int failure_body_b_id;
    bool capacity_exceeded;
} BallCollisionConvexBroadphaseResult3D;

typedef struct BallCollisionConvexBroadphaseSet3D {
    int pair_count;
    BallCollisionConvexBroadphasePair3D pairs[
        BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PAIRS];
    BallCollisionConvexBroadphaseResult3D result;
} BallCollisionConvexBroadphaseSet3D;

BallCollisionConvexBroadphaseConfig3D
ball_collision_convex_broadphase_3d_default_config(void);
bool ball_collision_convex_broadphase_3d_config_validate(
    const BallCollisionConvexBroadphaseConfig3D* config);
bool ball_collision_convex_broadphase_3d_proxy_validate(
    const BallCollisionConvexBroadphaseProxy3D* proxy);
bool ball_collision_convex_broadphase_3d_shape_aabb(
    const BallGjkShape3D* shape,
    double padding_m,
    BallCollisionAabb3D* out_aabb);
bool ball_collision_convex_broadphase_3d_aabb_overlap(
    const BallCollisionAabb3D* a,
    const BallCollisionAabb3D* b);
bool ball_collision_convex_broadphase_3d_discover(
    const BallCollisionConvexBroadphaseProxy3D* proxies,
    int proxy_count,
    const BallCollisionConvexBroadphaseConfig3D* config,
    BallCollisionConvexBroadphaseSet3D* out_set);
bool ball_collision_convex_broadphase_3d_result_validate(
    const BallCollisionConvexBroadphaseResult3D* result);
bool ball_collision_convex_broadphase_3d_set_validate(
    const BallCollisionConvexBroadphaseSet3D* set);
const char* ball_collision_convex_broadphase_3d_failure_name(
    BallCollisionConvexBroadphaseFailureKind3D failure_kind);
bool ball_collision_convex_broadphase_3d_result_write(
    const BallCollisionConvexBroadphaseResult3D* result,
    char* buffer,
    size_t buffer_size);

#endif
