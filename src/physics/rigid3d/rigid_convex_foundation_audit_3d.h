#ifndef BALL_BOUNCE_RIGID_CONVEX_FOUNDATION_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_FOUNDATION_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_convex_constraint_world_3d.h"

typedef enum BallRigid3DConvexFoundationAuditFailureStage {
    BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_PROFILE,
    BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_FIXTURE,
    BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_GJK,
    BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_PENETRATION,
    BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_MANIFOLD,
    BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_SWAP_PARITY,
    BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_TRANSLATION_PARITY,
    BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_WORLD,
    BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_BODY_STATE,
    BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_MOMENTUM,
    BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_ENERGY,
    BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_ORDER_PARITY,
    BALL_RIGID3D_CONVEX_FOUNDATION_AUDIT_FAILURE_DIAGNOSTIC
} BallRigid3DConvexFoundationAuditFailureStage;

typedef struct BallRigid3DConvexFoundationAuditSummary {
    const char* profile_name;
    int shape_families;
    int pair_families;
    int transform_variants;
    int classification_cases;
    int separated_cases;
    int touching_cases;
    int overlap_cases;
    int gjk_queries;
    int penetration_queries;
    int manifold_queries;
    int swap_checks;
    int translation_checks;
    int impact_cases;
    int impact_responses;
    int angular_response_cases;
    int order_parity_checks;
    int finite_state_checks;
    int energy_checks;
    int momentum_checks;
    int diagnostic_injections;
    int diagnostic_matches;
    int failures;
    BallRigid3DConvexFoundationAuditFailureStage first_failure_stage;
    int first_failure_case;
    double maximum_depth_parity_error_m;
    double maximum_normal_parity_error;
    double maximum_translation_point_error_m;
    double maximum_order_state_error;
    double maximum_momentum_drift_kg_mps;
    double maximum_energy_ratio;
} BallRigid3DConvexFoundationAuditSummary;

const char* ball_rigid3d_convex_foundation_audit_failure_stage_name(
    BallRigid3DConvexFoundationAuditFailureStage stage);
bool ball_rigid3d_convex_foundation_audit_summary_validate(
    const BallRigid3DConvexFoundationAuditSummary* summary);
bool ball_rigid3d_convex_foundation_audit_run(
    const char* profile_name,
    BallRigid3DConvexFoundationAuditSummary* out_summary);
bool ball_rigid3d_convex_foundation_audit_summary_write(
    const BallRigid3DConvexFoundationAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
