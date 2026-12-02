#ifndef BALL_BOUNCE_RIGID_CONVEX_CCD_RUNTIME_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CCD_RUNTIME_3D_H

#include "physics/rigid3d/rigid_convex_ccd_response_3d.h"
#include "physics/rigid3d/rigid_convex_constraint_world_3d.h"

typedef struct BallRigid3DConvexCcdRuntimeConfig {
    bool enable_ccd;
    bool enable_gravity;
    bool fallback_to_endpoint_discrete;
    BallCollisionVec3 gravity_mps2;
    double maximum_angular_step_rad;
    double maximum_collision_energy_growth_j;
    BallRigid3DConvexCcdResponseConfig response;
    BallRigid3DConvexWorldConfig discrete_world;
} BallRigid3DConvexCcdRuntimeConfig;

typedef enum BallRigid3DConvexCcdRuntimeKind {
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_INVALID = 0,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_CCD_COMMITTED,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_NO_ACTION,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_FALLBACK,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_ROTATION_GUARD,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_DISABLED
} BallRigid3DConvexCcdRuntimeKind;

typedef enum BallRigid3DConvexCcdRuntimeFailure {
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_INVALID_ARGUMENT,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_INVALID_CONFIG,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_BODY_COUNT,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_BODY_REF,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_DUPLICATE_BODY,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_CACHE,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_FRAME_ORDER,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_FORCE_INTEGRATION,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_CCD_RESPONSE,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_UNHANDLED_FALLBACK,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_POSITION_INTEGRATION,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_ORIENTATION_INTEGRATION,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_DISCRETE_WORLD_BUILD,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_DISCRETE_WORLD_STEP,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_POST_VALIDATE,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_ENERGY_GROWTH,
    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_RESULT_VALIDATION
} BallRigid3DConvexCcdRuntimeFailure;

typedef struct BallRigid3DConvexCcdRuntimeResult {
    BallRigid3DConvexCcdRuntimeKind kind;
    BallRigid3DConvexCcdRuntimeFailure failure_kind;
    BallRigid3DConvexCcdResponseFailure response_failure_kind;
    BallRigid3DConvexCcdReentryFailure reentry_failure_kind;
    BallRigid3DConvexCcdShadowWorldFailure shadow_failure_kind;
    BallRigid3DConvexCcdShadowFallback fallback_kind;
    BallRigid3DConvexWorldFailureKind discrete_failure_kind;
    int failed_body_a_id;
    int failed_body_b_id;
    int body_count;
    unsigned long frame;
    bool ccd_attempted;
    bool ccd_committed;
    bool endpoint_advanced;
    bool orientation_integrated;
    bool discrete_finalized;
    bool cache_committed;
    int gravity_body_count;
    int orientation_body_count;
    int ccd_subevents;
    int interval_rescue_count;
    int interval_rescue_intervals;
    int interval_rescue_queries;
    int endpoint_misses_recovered;
    int nonclosing_initial_contacts_skipped;
    int reentry_queries;
    int reentry_contacts;
    int reentry_sampled_contact_recoveries;
    int reentry_no_separation;
    int reentry_no_contact;
    int reentry_fallbacks;
    int reentry_separation_samples;
    int discrete_constraints;
    int discrete_manifold_points;
    int warm_started_points;
    double dt_s;
    double maximum_angular_step_rad;
    double initial_kinetic_energy_j;
    double post_force_kinetic_energy_j;
    double final_kinetic_energy_j;
    double collision_energy_delta_j;
    double maximum_penetration_depth_m;
    BallCollisionVec3 initial_linear_momentum_kg_mps;
    BallCollisionVec3 final_linear_momentum_kg_mps;
    BallRigid3DConvexCcdResponseResult response;
    BallRigid3DConvexWorldResult discrete;
} BallRigid3DConvexCcdRuntimeResult;

BallRigid3DConvexCcdRuntimeConfig
ball_rigid3d_convex_ccd_runtime_default_config(void);
bool ball_rigid3d_convex_ccd_runtime_config_validate(
    const BallRigid3DConvexCcdRuntimeConfig* config);
bool ball_rigid3d_convex_ccd_runtime_result_validate(
    const BallRigid3DConvexCcdRuntimeResult* result);
const char* ball_rigid3d_convex_ccd_runtime_kind_name(
    BallRigid3DConvexCcdRuntimeKind kind);
const char* ball_rigid3d_convex_ccd_runtime_failure_name(
    BallRigid3DConvexCcdRuntimeFailure failure);
bool ball_rigid3d_convex_ccd_runtime_step(
    const BallRigid3DConvexCcdResponseBodyRef* body_refs,
    int body_count,
    BallRigid3DContactCache* contact_cache,
    unsigned long frame,
    double dt_s,
    const BallRigid3DConvexCcdRuntimeConfig* config,
    BallRigid3DConvexCcdRuntimeResult* out_result);

#endif
