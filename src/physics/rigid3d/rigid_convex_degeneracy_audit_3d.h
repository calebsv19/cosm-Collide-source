#ifndef BALL_BOUNCE_RIGID_CONVEX_DEGENERACY_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_DEGENERACY_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision3d/collision_convex_manifold_3d.h"

typedef enum BallRigid3DConvexDegeneracyAuditFailureStage {
    BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_PROFILE,
    BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_FIXTURE,
    BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_GJK,
    BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_PENETRATION,
    BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_MANIFOLD,
    BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_SWAP,
    BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_TRANSLATION,
    BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_ITERATION_RECOVERY,
    BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_INVALID_INPUT,
    BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_RESULT_VALIDATION
} BallRigid3DConvexDegeneracyAuditFailureStage;

typedef struct BallRigid3DConvexDegeneracyAuditSummary {
    const char* profile_name;
    int case_families;
    int translation_variants;
    int ordered_queries;
    int gjk_checks;
    int penetration_checks;
    int manifold_checks;
    int separated_checks;
    int touching_checks;
    int overlap_checks;
    int near_parallel_checks;
    int coincident_center_checks;
    int epsilon_band_checks;
    int swap_checks;
    int translation_checks;
    int iteration_limit_checks;
    int recovery_checks;
    int oversized_budget_checks;
    int invalid_input_checks;
    int atomic_output_checks;
    int malformed_result_checks;
    int maximum_gjk_iterations;
    int maximum_tested_directions;
    double maximum_depth_swap_error_m;
    double maximum_depth_translation_error_m;
    double maximum_point_translation_error_m;
    int failures;
    BallRigid3DConvexDegeneracyAuditFailureStage first_failure_stage;
    int first_failure_case;
    int first_failure_translation;
} BallRigid3DConvexDegeneracyAuditSummary;

const char* ball_rigid3d_convex_degeneracy_audit_failure_stage_name(
    BallRigid3DConvexDegeneracyAuditFailureStage stage);
bool ball_rigid3d_convex_degeneracy_audit_summary_validate(
    const BallRigid3DConvexDegeneracyAuditSummary* summary);
bool ball_rigid3d_convex_degeneracy_audit_run(
    const char* profile_name,
    BallRigid3DConvexDegeneracyAuditSummary* out_summary);
bool ball_rigid3d_convex_degeneracy_audit_summary_write(
    const BallRigid3DConvexDegeneracyAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
