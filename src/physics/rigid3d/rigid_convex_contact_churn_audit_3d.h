#ifndef BALL_BOUNCE_RIGID_CONVEX_CONTACT_CHURN_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CONTACT_CHURN_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_convex_constraint_world_3d.h"

typedef enum BallRigid3DConvexContactChurnAuditFailureStage {
    BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_PROFILE,
    BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_FIXTURE,
    BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_DENSE,
    BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_SPARSE,
    BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_ATOMIC_RECOVERY,
    BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_RETIREMENT,
    BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_REENTRY,
    BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_STALE_BINDING,
    BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_ORDER_PARITY
} BallRigid3DConvexContactChurnAuditFailureStage;

typedef struct BallRigid3DConvexContactChurnAuditSummary {
    const char* profile_name;
    int order_variants;
    int runs;
    int world_steps;
    int dense_steps;
    int sparse_steps;
    int full_capacity_steps;
    int zero_constraint_steps;
    int retirement_checks;
    int reentry_checks;
    int stale_binding_rejections;
    int atomic_failure_checks;
    int same_frame_recoveries;
    int order_parity_checks;
    int maximum_constraints;
    unsigned long pair_hits;
    unsigned long pair_misses;
    unsigned long pair_evictions;
    unsigned long point_retirements;
    unsigned long new_points;
    int failures;
    BallRigid3DConvexContactChurnAuditFailureStage first_failure_stage;
    BallRigid3DConvexWorldFailureKind first_world_failure;
    int first_failure_order;
    int first_failure_frame;
} BallRigid3DConvexContactChurnAuditSummary;

const char* ball_rigid3d_convex_contact_churn_audit_failure_stage_name(
    BallRigid3DConvexContactChurnAuditFailureStage stage);
bool ball_rigid3d_convex_contact_churn_audit_summary_validate(
    const BallRigid3DConvexContactChurnAuditSummary* summary);
bool ball_rigid3d_convex_contact_churn_audit_run(
    const char* profile_name,
    BallRigid3DConvexContactChurnAuditSummary* out_summary);
bool ball_rigid3d_convex_contact_churn_audit_summary_write(
    const BallRigid3DConvexContactChurnAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
