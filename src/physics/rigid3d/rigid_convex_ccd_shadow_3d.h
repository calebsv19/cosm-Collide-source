#ifndef BALL_BOUNCE_RIGID_CONVEX_CCD_SHADOW_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CCD_SHADOW_3D_H

#include "physics/collision3d/collision_convex_cast_3d.h"
#include "physics/collision3d/collision_convex_manifold_3d.h"
#include "physics/rigid3d/rigid_convex_body_3d.h"

enum {
    BALL_RIGID3D_CONVEX_CCD_SHADOW_MAX_PROBE_ITERATIONS = 32
};

typedef struct BallRigid3DConvexCcdBodyFrame {
    BallRigidBody3D start_body;
    BallRigidBody3D end_body;
    const BallCollisionConvexHull3D* hull;
} BallRigid3DConvexCcdBodyFrame;

typedef struct BallRigid3DConvexCcdShadowConfig {
    BallCollisionConvexMotionConfig3D motion;
    BallCollisionConvexCastConfig3D cast;
    int penetration_direction_limit;
    int manifold_probe_iteration_limit;
    double initial_manifold_probe_fraction;
    double maximum_manifold_probe_fraction;
} BallRigid3DConvexCcdShadowConfig;

typedef enum BallRigid3DConvexCcdShadowKind {
    BALL_RIGID3D_CONVEX_CCD_SHADOW_INVALID = 0,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_DISCRETE_ONLY,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_NO_HIT,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK
} BallRigid3DConvexCcdShadowKind;

typedef enum BallRigid3DConvexCcdShadowFailure {
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_ARGUMENT,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_CONFIG,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_BODY_FRAME,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_PAIR,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_SHAPE_BUILD
} BallRigid3DConvexCcdShadowFailure;

typedef enum BallRigid3DConvexCcdShadowFallback {
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE = 0,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_MOTION_QUERY,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_MOTION_ITERATION_LIMIT,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_ENDPOINT_PENETRATION,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_ENDPOINT_MANIFOLD,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_UNSUPPORTED_ROTATION,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_CAST_QUERY,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_CAST_ITERATION_LIMIT,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_DISTANCE_ITERATION_LIMIT,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_PENETRATION,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_MANIFOLD,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_EXHAUSTED
} BallRigid3DConvexCcdShadowFallback;

typedef struct BallRigid3DConvexCcdShadowResult {
    BallRigid3DConvexCcdShadowKind kind;
    BallRigid3DConvexCcdShadowFailure failure_kind;
    BallRigid3DConvexCcdShadowFallback fallback_kind;
    int body_a_id;
    int body_b_id;
    bool cast_attempted;
    bool endpoint_penetration_valid;
    bool endpoint_contact;
    bool endpoint_manifold_valid;
    bool toi_manifold_valid;
    bool endpoint_miss_recovered;
    BallCollisionConvexMotionPairResult3D motion;
    BallCollisionConvexCastResult3D cast;
    BallConvexPenetrationResult3D endpoint_penetration;
    BallConvexSupportManifold3D endpoint_manifold;
    BallConvexPenetrationResult3D toi_penetration;
    BallConvexSupportManifold3D toi_manifold;
    double manifold_sample_fraction;
    double manifold_probe_advance_fraction;
    int manifold_probe_iterations;
    double relative_normal_motion_m;
    double cast_manifold_normal_alignment;
    double normal_witness_offset_m;
} BallRigid3DConvexCcdShadowResult;

BallRigid3DConvexCcdShadowConfig
ball_rigid3d_convex_ccd_shadow_default_config(void);
bool ball_rigid3d_convex_ccd_shadow_config_validate(
    const BallRigid3DConvexCcdShadowConfig* config);
bool ball_rigid3d_convex_ccd_body_frame_init(
    const BallRigidBody3D* start_body,
    const BallRigidBody3D* end_body,
    const BallCollisionConvexHull3D* optional_hull,
    BallRigid3DConvexCcdBodyFrame* out_frame);
bool ball_rigid3d_convex_ccd_body_frame_validate(
    const BallRigid3DConvexCcdBodyFrame* frame);
bool ball_rigid3d_convex_ccd_shadow_result_validate(
    const BallRigid3DConvexCcdShadowResult* result);
const char* ball_rigid3d_convex_ccd_shadow_kind_name(
    BallRigid3DConvexCcdShadowKind kind);
const char* ball_rigid3d_convex_ccd_shadow_failure_name(
    BallRigid3DConvexCcdShadowFailure failure);
const char* ball_rigid3d_convex_ccd_shadow_fallback_name(
    BallRigid3DConvexCcdShadowFallback fallback);
bool ball_rigid3d_convex_ccd_shadow_pair(
    const BallRigid3DConvexCcdBodyFrame* body_a,
    const BallRigid3DConvexCcdBodyFrame* body_b,
    const BallRigid3DConvexCcdShadowConfig* config,
    BallRigid3DConvexCcdShadowResult* out_result);

#endif
