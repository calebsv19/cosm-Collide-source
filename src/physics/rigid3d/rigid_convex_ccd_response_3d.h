#ifndef BALL_BOUNCE_RIGID_CONVEX_CCD_RESPONSE_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CCD_RESPONSE_3D_H

#include "physics/rigid3d/rigid_convex_ccd_shadow_world_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_reentry_3d.h"
#include "physics/rigid3d/rigid_convex_manifold_solver_3d.h"

enum {
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_MAX_SUBEVENTS = 8
};

typedef struct BallRigid3DConvexCcdResponseBodyRef {
    BallRigidBody3D* body;
    const BallCollisionConvexHull3D* hull;
} BallRigid3DConvexCcdResponseBodyRef;

typedef struct BallRigid3DConvexCcdResponseConfig {
    BallRigid3DConvexCcdShadowWorldConfig shadow;
    BallRigid3DConvexManifoldSolverConfig solver;
    bool combine_body_materials;
    bool derive_contact_anchor_scale;
    int maximum_subevents;
    double minimum_remaining_time_s;
    double initial_contact_closing_epsilon_mps;
    double maximum_kinetic_energy_growth_j;
} BallRigid3DConvexCcdResponseConfig;

typedef enum BallRigid3DConvexCcdResponseKind {
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_INVALID = 0,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_NO_ACTION,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FALLBACK,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_COMMITTED
} BallRigid3DConvexCcdResponseKind;

typedef enum BallRigid3DConvexCcdResponseFailure {
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_INVALID_ARGUMENT,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_INVALID_CONFIG,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_BODY_COUNT,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_BODY_REF,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_DUPLICATE_BODY_ID,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_CACHE,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_FRAME_BUILD,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SHADOW_WORLD,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_REENTRY_QUERY,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_REENTRY_FALLBACK,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SUBEVENT_LIMIT,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SOLVER_PREPARE,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SOLVER_WARM_START,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SOLVER_ITERATE,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SOLVER_FINISH,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_POST_VALIDATE,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_ENERGY_GROWTH,
    BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_RESULT_VALIDATION
} BallRigid3DConvexCcdResponseFailure;

typedef struct BallRigid3DConvexCcdResponseResult {
    BallRigid3DConvexCcdResponseKind kind;
    BallRigid3DConvexCcdResponseFailure failure_kind;
    BallRigid3DConvexCcdShadowWorldFailure shadow_failure_kind;
    BallRigid3DConvexCcdReentryFailure reentry_failure_kind;
    BallRigid3DConvexSolverPrepareFailure solver_prepare_failure;
    BallRigid3DConvexCcdShadowFallback fallback_kind;
    int failed_body_a_id;
    int failed_body_b_id;
    int body_count;
    int shadow_world_queries;
    int shadow_pair_queries;
    int interval_rescue_count;
    int interval_rescue_intervals;
    int interval_rescue_queries;
    int subevents_processed;
    int nonclosing_initial_contacts_skipped;
    int reentry_queries;
    int reentry_contacts;
    int reentry_sampled_contact_recoveries;
    int reentry_no_separation;
    int reentry_no_contact;
    int reentry_fallbacks;
    int reentry_separation_samples;
    int endpoint_misses_recovered;
    int manifolds_solved;
    int manifold_points_solved;
    int solver_iterations;
    int response_constraints;
    int friction_constraints;
    int orientation_integrations;
    int orientation_integrations_deferred;
    bool cache_committed;
    double requested_dt_s;
    double consumed_dt_s;
    double remaining_dt_s;
    double earliest_toi_fraction;
    double latest_event_time_s;
    double solved_impulse_kg_mps;
    double solved_tangent_impulse_kg_mps;
    double max_closing_speed_before_mps;
    double max_closing_speed_after_mps;
    double initial_kinetic_energy_j;
    double final_kinetic_energy_j;
    double kinetic_energy_delta_j;
    BallCollisionVec3 initial_linear_momentum_kg_mps;
    BallCollisionVec3 final_linear_momentum_kg_mps;
} BallRigid3DConvexCcdResponseResult;

BallRigid3DConvexCcdResponseConfig
ball_rigid3d_convex_ccd_response_default_config(void);
bool ball_rigid3d_convex_ccd_response_config_validate(
    const BallRigid3DConvexCcdResponseConfig* config);
bool ball_rigid3d_convex_ccd_response_result_validate(
    const BallRigid3DConvexCcdResponseResult* result);
const char* ball_rigid3d_convex_ccd_response_kind_name(
    BallRigid3DConvexCcdResponseKind kind);
const char* ball_rigid3d_convex_ccd_response_failure_name(
    BallRigid3DConvexCcdResponseFailure failure);
bool ball_rigid3d_convex_ccd_response_step(
    const BallRigid3DConvexCcdResponseBodyRef* body_refs,
    int body_count,
    BallRigid3DContactCache* contact_cache,
    unsigned long frame,
    double dt_s,
    const BallRigid3DConvexCcdResponseConfig* config,
    BallRigid3DConvexCcdResponseResult* out_result);

#endif
