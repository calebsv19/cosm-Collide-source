#ifndef BALL_BOUNCE_RIGID_CONVEX_PERTURBATION_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_PERTURBATION_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "physics/collision3d/collision_convex_broadphase_3d.h"
#include "physics/collision3d/collision_convex_manifold_3d.h"

typedef enum BallRigid3DConvexPerturbationAuditFailureStage {
    BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_PROFILE,
    BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_FIXTURE,
    BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_BROADPHASE,
    BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_GJK,
    BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_PENETRATION,
    BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_MANIFOLD,
    BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_SWAP,
    BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_TRANSLATION,
    BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_SCALE,
    BALL_RIGID3D_CONVEX_PERTURBATION_AUDIT_FAILURE_QUATERNION_SIGN
} BallRigid3DConvexPerturbationAuditFailureStage;

typedef struct BallRigid3DConvexPerturbationAuditSummary {
    const char* profile_name;
    uint64_t master_seed;
    int shape_families;
    int pair_families;
    int samples_per_pair;
    int variants_per_sample;
    int base_cases;
    int query_variants;
    int separated_variants;
    int overlap_variants;
    int broadphase_checks;
    int broadphase_candidates;
    int broadphase_rejections;
    int gjk_checks;
    int penetration_checks;
    int manifold_checks;
    int swap_checks;
    int translation_checks;
    int scale_checks;
    int quaternion_sign_checks;
    int replay_records;
    int maximum_gjk_iterations;
    int maximum_tested_directions;
    double maximum_depth_error_m;
    double maximum_normal_error;
    double maximum_point_error_m;
    int failures;
    BallRigid3DConvexPerturbationAuditFailureStage first_failure_stage;
    uint64_t first_failure_seed;
    int first_failure_pair;
    int first_failure_sample;
    int first_failure_variant;
} BallRigid3DConvexPerturbationAuditSummary;

const char* ball_rigid3d_convex_perturbation_audit_failure_stage_name(
    BallRigid3DConvexPerturbationAuditFailureStage stage);
bool ball_rigid3d_convex_perturbation_audit_summary_validate(
    const BallRigid3DConvexPerturbationAuditSummary* summary);
bool ball_rigid3d_convex_perturbation_audit_run(
    const char* profile_name,
    BallRigid3DConvexPerturbationAuditSummary* out_summary);
bool ball_rigid3d_convex_perturbation_audit_summary_write(
    const BallRigid3DConvexPerturbationAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
