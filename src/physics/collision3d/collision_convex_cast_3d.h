#ifndef BALL_BOUNCE_COLLISION_CONVEX_CAST_3D_H
#define BALL_BOUNCE_COLLISION_CONVEX_CAST_3D_H

#include "physics/collision3d/collision_convex_motion_3d.h"
#include "physics/collision3d/collision_gjk_distance_3d.h"

enum {
    BALL_COLLISION_CONVEX_CAST_3D_DEFAULT_ITERATION_LIMIT = 64,
    BALL_COLLISION_CONVEX_CAST_3D_MAX_ITERATION_LIMIT = 128,
    BALL_COLLISION_CONVEX_CAST_3D_DEFAULT_REFINEMENT_LIMIT = 32,
    BALL_COLLISION_CONVEX_CAST_3D_MAX_REFINEMENT_LIMIT = 64
};

typedef enum BallCollisionConvexCastKind3D {
    BALL_COLLISION_CONVEX_CAST_3D_INVALID = 0,
    BALL_COLLISION_CONVEX_CAST_3D_NO_HIT,
    BALL_COLLISION_CONVEX_CAST_3D_HIT,
    BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING,
    BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP,
    BALL_COLLISION_CONVEX_CAST_3D_ITERATION_LIMIT
} BallCollisionConvexCastKind3D;

typedef enum BallCollisionConvexCastFailure3D {
    BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE = 0,
    BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_ARGUMENT,
    BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_CONFIG,
    BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_MOTION,
    BALL_COLLISION_CONVEX_CAST_FAILURE_3D_UNSUPPORTED_ROTATION,
    BALL_COLLISION_CONVEX_CAST_FAILURE_3D_DISTANCE_QUERY,
    BALL_COLLISION_CONVEX_CAST_FAILURE_3D_DISTANCE_ITERATION_LIMIT,
    BALL_COLLISION_CONVEX_CAST_FAILURE_3D_STAGNATION,
    BALL_COLLISION_CONVEX_CAST_FAILURE_3D_ITERATION_LIMIT
} BallCollisionConvexCastFailure3D;

typedef struct BallCollisionConvexCastConfig3D {
    int cast_iteration_limit;
    int refinement_iteration_limit;
    double target_tolerance_m;
    double time_tolerance_fraction;
    BallGjkDistanceConfig3D distance_config;
} BallCollisionConvexCastConfig3D;

typedef struct BallCollisionConvexCastResult3D {
    BallCollisionConvexCastKind3D kind;
    BallCollisionConvexCastFailure3D failure_kind;
    bool rotational_motion_used;
    bool conservative_advancement_used;
    double toi_fraction;
    double witness_distance_m;
    double separation_before_m;
    BallCollisionVec3 normal_from_a_to_b;
    BallCollisionVec3 witness_point_a_m;
    BallCollisionVec3 witness_point_b_m;
    int cast_iterations;
    int refinement_iterations;
    int distance_queries;
    int total_distance_iterations;
    bool interval_rescue_used;
    int interval_rescue_intervals;
    int interval_rescue_queries;
    double last_advancement_fraction;
    double last_closing_motion_m;
    double angular_travel_a_rad;
    double angular_travel_b_rad;
    double point_motion_bound_m;
} BallCollisionConvexCastResult3D;

BallCollisionConvexCastConfig3D
ball_collision_convex_cast_3d_default_config(void);
bool ball_collision_convex_cast_3d_config_validate(
    const BallCollisionConvexCastConfig3D* config);
const char* ball_collision_convex_cast_3d_kind_name(
    BallCollisionConvexCastKind3D kind);
const char* ball_collision_convex_cast_3d_failure_name(
    BallCollisionConvexCastFailure3D failure);
bool ball_collision_convex_cast_3d_result_validate(
    const BallCollisionConvexCastResult3D* result);
bool ball_collision_convex_cast_3d(
    const BallCollisionConvexMotion3D* motion_a,
    const BallCollisionConvexMotion3D* motion_b,
    const BallCollisionConvexCastConfig3D* config,
    BallCollisionConvexCastResult3D* out_result);

#endif
