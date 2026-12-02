#ifndef BALL_BOUNCE_COLLISION_CONVEX_MOTION_3D_H
#define BALL_BOUNCE_COLLISION_CONVEX_MOTION_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision3d/collision_convex_broadphase_3d.h"

typedef struct BallCollisionConvexMotion3D {
    BallGjkShape3D start_shape;
    BallGjkShape3D end_shape;
} BallCollisionConvexMotion3D;

typedef struct BallCollisionConvexMotionConfig3D {
    double maximum_relative_motion_fraction;
    double aabb_padding_m;
    int gjk_iteration_limit;
} BallCollisionConvexMotionConfig3D;

typedef enum BallCollisionConvexMotionFailure3D {
    BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_NONE = 0,
    BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_ARGUMENT,
    BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_CONFIG,
    BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_MOTION,
    BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_ENVELOPE_BUILD,
    BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_GJK_QUERY,
    BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_GJK_ITERATION_LIMIT
} BallCollisionConvexMotionFailure3D;

typedef struct BallCollisionConvexMotionEnvelope3D {
    BallCollisionAabb3D bounds;
    double bounding_radius_m;
    double center_travel_m;
    double angular_travel_rad;
    double point_travel_bound_m;
} BallCollisionConvexMotionEnvelope3D;

typedef struct BallCollisionConvexMotionPairResult3D {
    BallCollisionConvexMotionFailure3D failure_kind;
    BallGjkIntersectionKind3D start_intersection;
    BallGjkIntersectionKind3D end_intersection;
    BallCollisionConvexMotionEnvelope3D envelope_a;
    BallCollisionConvexMotionEnvelope3D envelope_b;
    bool swept_aabb_overlap;
    bool endpoint_miss_risk;
    bool ccd_required;
    double relative_motion_bound_m;
    double minimum_characteristic_length_m;
    double relative_motion_fraction;
} BallCollisionConvexMotionPairResult3D;

BallCollisionConvexMotionConfig3D
ball_collision_convex_motion_3d_default_config(void);
bool ball_collision_convex_motion_3d_config_validate(
    const BallCollisionConvexMotionConfig3D* config);
bool ball_collision_convex_motion_3d_validate(
    const BallCollisionConvexMotion3D* motion);
bool ball_collision_convex_motion_3d_envelope(
    const BallCollisionConvexMotion3D* motion,
    double padding_m,
    BallCollisionConvexMotionEnvelope3D* out_envelope);
bool ball_collision_convex_motion_pair_3d_classify(
    const BallCollisionConvexMotion3D* motion_a,
    const BallCollisionConvexMotion3D* motion_b,
    const BallCollisionConvexMotionConfig3D* config,
    BallCollisionConvexMotionPairResult3D* out_result);
bool ball_collision_convex_motion_pair_3d_result_validate(
    const BallCollisionConvexMotionPairResult3D* result);
const char* ball_collision_convex_motion_3d_failure_name(
    BallCollisionConvexMotionFailure3D failure_kind);
bool ball_collision_convex_motion_pair_3d_result_write(
    const BallCollisionConvexMotionPairResult3D* result,
    char* buffer,
    size_t buffer_size);

#endif
