#ifndef BALL_BOUNCE_RIGID_CONVEX_CCD_RUNTIME_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CCD_RUNTIME_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>

typedef struct BallRigid3DConvexCcdRuntimeAuditSummary {
    const char* profile_name;
    const char* coordinate_system;
    int fixture_runs;
    int frames;
    int ccd_committed_frames;
    int discrete_no_action_frames;
    int discrete_fallback_frames;
    int discrete_rotation_guard_frames;
    int discrete_disabled_frames;
    int ccd_subevents;
    int reentry_sampled_contact_recoveries;
    int endpoint_misses_recovered;
    int orientation_integrations;
    int discrete_constraints;
    int warm_started_points;
    int high_speed_wall_checks;
    int endpoint_tunneling_controls;
    int wedge_angular_checks;
    int multi_event_checks;
    int gravity_resting_checks;
    int registration_order_checks;
    int fallback_handoff_checks;
    int unhandled_fallback_checks;
    int rotational_sweep_checks;
    int rotational_endpoint_miss_checks;
    int rotation_guard_checks;
    int frame_order_checks;
    int invalid_injections;
    int atomic_diagnostics;
    double maximum_ccd_boundary_penetration_m;
    double maximum_resting_height_error_m;
    double maximum_resting_speed_mps;
    double maximum_order_state_error;
    double maximum_collision_energy_growth_j;
    double rotational_toi_fraction;
    double rotational_final_angular_speed_radps;
    int failures;
    const char* first_failure_stage;
    int first_fixture;
    int first_frame;
} BallRigid3DConvexCcdRuntimeAuditSummary;

bool ball_rigid3d_convex_ccd_runtime_audit_run(
    const char* profile_name,
    BallRigid3DConvexCcdRuntimeAuditSummary* out_summary);
bool ball_rigid3d_convex_ccd_runtime_audit_summary_validate(
    const BallRigid3DConvexCcdRuntimeAuditSummary* summary);
bool ball_rigid3d_convex_ccd_runtime_audit_summary_write(
    const BallRigid3DConvexCcdRuntimeAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
