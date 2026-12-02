#ifndef BALL_BOUNCE_RIGID_CONVEX_CAST_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CAST_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>

typedef enum BallRigid3DConvexCastAuditFailureStage {
    BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_PROFILE,
    BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_FIXTURE,
    BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_QUERY,
    BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_KIND,
    BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_ORACLE,
    BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_REVERSAL,
    BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_TRANSLATION,
    BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_WITNESS,
    BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_DIAGNOSTIC
} BallRigid3DConvexCastAuditFailureStage;

typedef struct BallRigid3DConvexCastAuditSummary {
    const char* profile_name;
    int fixture_count;
    int cast_queries;
    int hit_results;
    int no_hit_results;
    int initial_touching_results;
    int initial_overlap_results;
    int oracle_comparisons;
    int oracle_matches;
    int reversal_checks;
    int translation_checks;
    int witness_checks;
    int sphere_cases;
    int box_cases;
    int hull_cases;
    int invalid_injections;
    int atomic_diagnostics;
    int forced_iteration_limits;
    int forced_distance_iteration_limits;
    int total_distance_queries;
    int total_distance_iterations;
    int maximum_cast_iterations;
    int maximum_refinement_iterations;
    double maximum_toi_error;
    double maximum_witness_distance_m;
    int failures;
    BallRigid3DConvexCastAuditFailureStage first_failure_stage;
    int first_failure_fixture;
} BallRigid3DConvexCastAuditSummary;

const char* ball_rigid3d_convex_cast_audit_failure_stage_name(
    BallRigid3DConvexCastAuditFailureStage stage);
bool ball_rigid3d_convex_cast_audit_run(
    const char* profile_name,
    BallRigid3DConvexCastAuditSummary* out_summary);
bool ball_rigid3d_convex_cast_audit_summary_validate(
    const BallRigid3DConvexCastAuditSummary* summary);
bool ball_rigid3d_convex_cast_audit_summary_write(
    const BallRigid3DConvexCastAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
