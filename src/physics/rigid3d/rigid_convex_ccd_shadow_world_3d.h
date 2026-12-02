#ifndef BALL_BOUNCE_RIGID_CONVEX_CCD_SHADOW_WORLD_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CCD_SHADOW_WORLD_3D_H

#include "physics/rigid3d/rigid_convex_ccd_shadow_3d.h"

enum {
    BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES = 8,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_PAIRS = 28
};

typedef struct BallRigid3DConvexCcdShadowWorldConfig {
    BallRigid3DConvexCcdShadowConfig pair;
    int pair_capacity;
} BallRigid3DConvexCcdShadowWorldConfig;

typedef enum BallRigid3DConvexCcdShadowWorldFailure {
    BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_INVALID_ARGUMENT,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_INVALID_CONFIG,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_BODY_COUNT,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_BODY_FRAME,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_DUPLICATE_BODY_ID,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_PAIR_CAPACITY,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_PAIR_QUERY,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_RESULT_VALIDATION
} BallRigid3DConvexCcdShadowWorldFailure;

typedef struct BallRigid3DConvexCcdShadowWorldResult {
    BallRigid3DConvexCcdShadowWorldFailure failure_kind;
    int failed_body_a_id;
    int failed_body_b_id;
    int body_count;
    int unordered_pair_count;
    int static_pair_skips;
    int evaluated_pair_count;
    int ccd_required_count;
    int cast_attempt_count;
    int interval_rescue_count;
    int interval_rescue_intervals;
    int interval_rescue_queries;
    int discrete_only_count;
    int no_hit_count;
    int initial_contact_count;
    int toi_contact_count;
    int fallback_count;
    int endpoint_contact_count;
    int endpoint_miss_recovered_count;
    int manifold_event_count;
    int earliest_contact_pair_index;
    int earliest_manifold_pair_index;
    double earliest_contact_fraction;
    double earliest_manifold_fraction;
    BallRigid3DConvexCcdShadowResult
        pairs[BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_PAIRS];
} BallRigid3DConvexCcdShadowWorldResult;

BallRigid3DConvexCcdShadowWorldConfig
ball_rigid3d_convex_ccd_shadow_world_default_config(void);
bool ball_rigid3d_convex_ccd_shadow_world_config_validate(
    const BallRigid3DConvexCcdShadowWorldConfig* config);
const char* ball_rigid3d_convex_ccd_shadow_world_failure_name(
    BallRigid3DConvexCcdShadowWorldFailure failure);
bool ball_rigid3d_convex_ccd_shadow_world_result_validate(
    const BallRigid3DConvexCcdShadowWorldResult* result);
bool ball_rigid3d_convex_ccd_shadow_world_run(
    const BallRigid3DConvexCcdBodyFrame* body_frames,
    int body_count,
    const BallRigid3DConvexCcdShadowWorldConfig* config,
    BallRigid3DConvexCcdShadowWorldResult* out_result);

#endif
