#ifndef BALL_BOUNCE_RIGID_CONVEX_TEMPORAL_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_TEMPORAL_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_convex_constraint_world_3d.h"

typedef enum BallRigid3DConvexTemporalAuditFailureStage {
    BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_PROFILE,
    BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_FIXTURE,
    BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_INTEGRATION,
    BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_WORLD,
    BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_BODY_STATE,
    BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_CONTACT_EXPECTATION,
    BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_RESIDUAL_PENETRATION,
    BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_MOMENTUM,
    BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_ENERGY,
    BALL_RIGID3D_CONVEX_TEMPORAL_AUDIT_FAILURE_CONTAINMENT
} BallRigid3DConvexTemporalAuditFailureStage;

typedef struct BallRigid3DConvexTemporalAuditSummary {
    const char* profile_name;
    const char* coordinate_system;
    int shape_families;
    int pair_families;
    int scale_variants;
    int pair_cases;
    int containment_cases;
    int frames;
    int world_steps;
    int contact_frames;
    int response_frames;
    int angular_response_cases;
    int finite_state_checks;
    int residual_penetration_checks;
    int momentum_checks;
    int energy_checks;
    int containment_checks;
    int failures;
    BallRigid3DConvexTemporalAuditFailureStage first_failure_stage;
    BallRigid3DConvexWorldFailureKind first_world_failure;
    int first_failure_case;
    int first_failure_frame;
    double maximum_penetration_depth_m;
    double maximum_residual_penetration_m;
    double maximum_linear_speed_mps;
    double maximum_angular_speed_radps;
    double maximum_momentum_drift_kg_mps;
    double maximum_energy_ratio;
    double minimum_containment_margin_m;
} BallRigid3DConvexTemporalAuditSummary;

const char* ball_rigid3d_convex_temporal_audit_failure_stage_name(
    BallRigid3DConvexTemporalAuditFailureStage stage);
bool ball_rigid3d_convex_temporal_audit_summary_validate(
    const BallRigid3DConvexTemporalAuditSummary* summary);
bool ball_rigid3d_convex_temporal_audit_run(
    const char* profile_name,
    BallRigid3DConvexTemporalAuditSummary* out_summary);
bool ball_rigid3d_convex_temporal_audit_summary_write(
    const BallRigid3DConvexTemporalAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
