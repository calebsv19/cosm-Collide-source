#ifndef BALL_BOUNCE_RIGID_CONVEX_CCD_REENTRY_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CCD_REENTRY_3D_H

#include "physics/rigid3d/rigid_convex_ccd_shadow_3d.h"

enum {
    BALL_RIGID3D_CONVEX_CCD_REENTRY_MAX_SAMPLES = 128
};

typedef enum BallRigid3DConvexCcdReentryKind {
    BALL_RIGID3D_CONVEX_CCD_REENTRY_INVALID = 0,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_NO_SEPARATION,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_NO_CONTACT,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_CONTACT,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_FALLBACK
} BallRigid3DConvexCcdReentryKind;

typedef enum BallRigid3DConvexCcdReentryFailure {
    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_INVALID_ARGUMENT,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_INVALID_BODY_FRAME,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_INVALID_CONFIG,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_MOTION_BUILD,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_MOTION_SAMPLE,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_DISTANCE_QUERY,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_DISTANCE_ITERATION_LIMIT,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_SLICED_FRAME,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_SHADOW_QUERY,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_SAMPLED_RECOVERY,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_UNEXPECTED_SHADOW_KIND,
    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_RESULT_VALIDATION
} BallRigid3DConvexCcdReentryFailure;

typedef struct BallRigid3DConvexCcdReentryResult {
    BallRigid3DConvexCcdReentryKind kind;
    BallRigid3DConvexCcdReentryFailure failure_kind;
    int body_a_id;
    int body_b_id;
    int separation_samples;
    int sampled_contact_queries;
    bool sampled_contact_recovery_used;
    bool manifold_valid;
    double separation_fraction;
    double contact_fraction;
    BallRigid3DConvexCcdShadowResult shadow;
    BallConvexSupportManifold3D manifold;
} BallRigid3DConvexCcdReentryResult;

bool ball_rigid3d_convex_ccd_reentry_result_validate(
    const BallRigid3DConvexCcdReentryResult* result);
const char* ball_rigid3d_convex_ccd_reentry_kind_name(
    BallRigid3DConvexCcdReentryKind kind);
const char* ball_rigid3d_convex_ccd_reentry_failure_name(
    BallRigid3DConvexCcdReentryFailure failure);
bool ball_rigid3d_convex_ccd_reentry_query(
    const BallRigid3DConvexCcdBodyFrame* body_a,
    const BallRigid3DConvexCcdBodyFrame* body_b,
    const BallRigid3DConvexCcdShadowConfig* shadow_config,
    BallRigid3DConvexCcdReentryResult* out_result);

#endif
