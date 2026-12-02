#ifndef BALL_BOUNCE_COLLISION_GJK_DISTANCE_3D_H
#define BALL_BOUNCE_COLLISION_GJK_DISTANCE_3D_H

#include "physics/collision3d/collision_gjk_3d.h"

enum {
    BALL_GJK_DISTANCE_3D_DEFAULT_ITERATION_LIMIT = 48,
    BALL_GJK_DISTANCE_3D_MAX_ITERATION_LIMIT = 128
};

typedef enum BallGjkDistanceKind3D {
    BALL_GJK_DISTANCE_3D_INVALID = 0,
    BALL_GJK_DISTANCE_3D_SEPARATED,
    BALL_GJK_DISTANCE_3D_TOUCHING,
    BALL_GJK_DISTANCE_3D_OVERLAP,
    BALL_GJK_DISTANCE_3D_ITERATION_LIMIT
} BallGjkDistanceKind3D;

typedef struct BallGjkDistanceConfig3D {
    int iteration_limit;
    double distance_tolerance_m;
} BallGjkDistanceConfig3D;

typedef struct BallGjkDistanceResult3D {
    BallGjkDistanceKind3D kind;
    int iterations;
    int simplex_count;
    double distance_m;
    BallCollisionVec3 normal_from_a_to_b;
    BallCollisionVec3 closest_point_a_m;
    BallCollisionVec3 closest_point_b_m;
    double support_improvement_m2;
} BallGjkDistanceResult3D;

BallGjkDistanceConfig3D ball_gjk_distance_3d_default_config(void);
const char* ball_gjk_distance_kind_3d_name(BallGjkDistanceKind3D kind);
bool ball_gjk_distance_result_3d_validate(
    const BallGjkDistanceResult3D* result);
bool ball_gjk_distance_3d(
    const BallGjkShape3D* shape_a,
    const BallGjkShape3D* shape_b,
    const BallGjkDistanceConfig3D* config,
    BallGjkDistanceResult3D* out_result);

#endif
