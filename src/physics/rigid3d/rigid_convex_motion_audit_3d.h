#ifndef BALL_BOUNCE_RIGID_CONVEX_MOTION_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_MOTION_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>

typedef enum BallRigid3DConvexMotionAuditFailureStage {
    BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_PROFILE,
    BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_FIXTURE,
    BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_CLASSIFY,
    BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_ENVELOPE_CONTAINMENT,
    BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_EXPECTATION,
    BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_ATOMIC_DIAGNOSTIC
} BallRigid3DConvexMotionAuditFailureStage;

typedef struct BallRigid3DConvexMotionAuditSummary {
    const char* profile_name;
    int fixture_count;
    int sampled_frames_per_fixture;
    int sampled_queries;
    int envelope_containment_checks;
    int swept_candidates;
    int endpoint_miss_risks;
    int sampled_transient_contacts;
    int ccd_required_cases;
    int endpoint_contact_cases;
    int discrete_safe_cases;
    int sphere_motion_cases;
    int box_motion_cases;
    int hull_motion_cases;
    int rotating_motion_cases;
    int invalid_injections;
    int atomic_diagnostics;
    double maximum_relative_motion_fraction;
    double maximum_angular_travel_rad;
    int failures;
    BallRigid3DConvexMotionAuditFailureStage first_failure_stage;
    int first_failure_fixture;
    int first_failure_frame;
} BallRigid3DConvexMotionAuditSummary;

const char* ball_rigid3d_convex_motion_audit_failure_stage_name(
    BallRigid3DConvexMotionAuditFailureStage stage);
bool ball_rigid3d_convex_motion_audit_run(
    const char* profile_name,
    BallRigid3DConvexMotionAuditSummary* out_summary);
bool ball_rigid3d_convex_motion_audit_summary_validate(
    const BallRigid3DConvexMotionAuditSummary* summary);
bool ball_rigid3d_convex_motion_audit_summary_write(
    const BallRigid3DConvexMotionAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
