#ifndef BALL_BOUNCE_RIGID_CONVEX_CCD_ROTATION_RUNTIME_STRESS_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CCD_ROTATION_RUNTIME_STRESS_AUDIT_3D_H

#include "physics/rigid3d/rigid_convex_ccd_runtime_3d.h"

#include <stdbool.h>
#include <stddef.h>

typedef enum BallRigid3DRotationRuntimeStressFailureStage {
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_NONE = 0,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_PROFILE,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_CORPUS,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_BODY_BUILD,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_CAST_CLASSIFY,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_RUNTIME,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_RESULT,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_EXPECTATION,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_CONTAINMENT,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_ENERGY,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_MOMENTUM,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_ORDER,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_TRANSLATION,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_ANGULAR_STATE,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_FALLBACK_ATOMICITY,
    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_SUBEVENT_ATOMICITY
} BallRigid3DRotationRuntimeStressFailureStage;

typedef struct BallRigid3DRotationRuntimeStressSummary {
    const char* profile_name;
    unsigned int seed;
    int fixture_count;
    int fixture_variants;
    int frames;
    int expected_contacts;
    int expected_no_hits;
    int ccd_committed_frames;
    int discrete_no_action_frames;
    int discrete_fallback_frames;
    int rotation_guard_frames;
    int subevents;
    int interval_rescue_count;
    int interval_rescue_intervals;
    int interval_rescue_queries;
    int endpoint_misses_recovered;
    int reentry_queries;
    int reentry_contacts;
    int reentry_sampled_contact_recoveries;
    int reentry_no_separation;
    int reentry_no_contact;
    int reentry_fallbacks;
    int reentry_separation_samples;
    int first_reentry_fixture;
    int first_reentry_frame;
    unsigned int first_reentry_seed;
    int first_reentry_variant;
    int first_reentry_contact_fixture;
    int first_reentry_contact_frame;
    unsigned int first_reentry_contact_seed;
    int first_reentry_contact_variant;
    int full_sweep_endpoint_miss_fixtures;
    int substep_endpoint_miss_contact_fixtures;
    int orientation_integrations;
    int constraints;
    int warm_started_points;
    int containment_checks;
    int residual_containment_violations;
    int containment_budget_violations;
    int energy_checks;
    int dynamic_momentum_checks;
    int order_checks;
    int common_translation_checks;
    int angular_state_checks;
    int near_miss_runtime_checks;
    int post_source_interval_contact_fixtures;
    int fallback_atomicity_checks;
    int subevent_atomicity_checks;
    int atomic_diagnostics;
    int cast_iteration_fallback_frames;
    int other_fallback_frames;
    double maximum_pre_solve_penetration_depth_m;
    double maximum_residual_penetration_depth_m;
    double maximum_containment_budget_excess_m;
    int maximum_residual_penetration_fixture;
    int maximum_residual_penetration_frame;
    unsigned int maximum_residual_penetration_seed;
    double maximum_collision_energy_growth_j;
    double maximum_dynamic_momentum_error_kg_mps;
    double maximum_order_state_error;
    double maximum_translation_state_error;
    double maximum_orientation_norm_error;
    int failures;
    BallRigid3DRotationRuntimeStressFailureStage first_failure_stage;
    int first_failure_fixture;
    int first_failure_frame;
    unsigned int first_failure_seed;
    int first_runtime_failure_variant;
    BallRigid3DConvexCcdRuntimeFailure first_runtime_failure_kind;
    BallRigid3DConvexCcdResponseFailure first_response_failure_kind;
    BallRigid3DConvexCcdReentryFailure first_reentry_failure_kind;
} BallRigid3DRotationRuntimeStressSummary;

const char* ball_rigid3d_rotation_runtime_stress_failure_stage_name(
    BallRigid3DRotationRuntimeStressFailureStage stage);
bool ball_rigid3d_rotation_runtime_stress_audit_run(
    const char* profile_name,
    BallRigid3DRotationRuntimeStressSummary* out_summary);
bool ball_rigid3d_rotation_runtime_stress_summary_validate(
    const BallRigid3DRotationRuntimeStressSummary* summary);
bool ball_rigid3d_rotation_runtime_stress_summary_write(
    const BallRigid3DRotationRuntimeStressSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
