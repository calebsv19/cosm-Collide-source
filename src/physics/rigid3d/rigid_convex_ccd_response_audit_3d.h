#ifndef BALL_BOUNCE_RIGID_CONVEX_CCD_RESPONSE_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CCD_RESPONSE_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>

typedef struct BallRigid3DConvexCcdResponseAuditSummary {
    const char* profile_name;
    int runs;
    int committed_runs;
    int central_impact_checks;
    int box_impact_checks;
    int hull_impact_checks;
    int dynamic_pair_checks;
    int registration_order_checks;
    int multievent_checks;
    int no_action_checks;
    int fallback_checks;
    int subevent_limit_checks;
    int invalid_injections;
    int atomic_diagnostics;
    int total_subevents;
    int total_shadow_queries;
    int total_pair_queries;
    int endpoint_misses_recovered;
    int nonclosing_initial_skips;
    int orientation_integrations;
    int orientation_integrations_deferred;
    double maximum_energy_growth_j;
    double maximum_dynamic_pair_momentum_error_kg_mps;
    double maximum_order_state_error;
    double maximum_boundary_penetration_m;
    int failures;
    const char* first_failure_stage;
    int first_fixture;
} BallRigid3DConvexCcdResponseAuditSummary;

bool ball_rigid3d_convex_ccd_response_audit_run(
    const char* profile_name,
    BallRigid3DConvexCcdResponseAuditSummary* out_summary);
bool ball_rigid3d_convex_ccd_response_audit_summary_validate(
    const BallRigid3DConvexCcdResponseAuditSummary* summary);
bool ball_rigid3d_convex_ccd_response_audit_summary_write(
    const BallRigid3DConvexCcdResponseAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
