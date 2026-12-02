#ifndef BALL_BOUNCE_RIGID_CONVEX_DIFFERENTIAL_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_DIFFERENTIAL_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "physics/collision3d/collision_convex_penetration_3d.h"
#include "physics/collision3d/collision_polytope_sat_oracle_3d.h"

enum {
    /* Catch numerically fragile simplex walks well before GJK's production
     * emergency iteration limit. */
    BALL_RIGID3D_CONVEX_DIFFERENTIAL_GJK_STABILITY_LIMIT = 16
};

typedef enum BallRigid3DConvexDifferentialAuditFailureStage {
    BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_PROFILE,
    BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_FIXTURE,
    BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_ORACLE,
    BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_GJK,
    BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_PENETRATION,
    BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_CLASSIFICATION,
    BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_DEPTH,
    BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_NORMAL,
    BALL_RIGID3D_CONVEX_DIFFERENTIAL_AUDIT_FAILURE_METAMORPHIC
} BallRigid3DConvexDifferentialAuditFailureStage;

typedef struct BallRigid3DConvexDifferentialAuditSummary {
    const char* profile_name;
    uint64_t master_seed;
    int shape_families;
    int pair_families;
    int samples_per_pair;
    int variants_per_sample;
    int base_cases;
    int query_variants;
    int separated_variants;
    int touching_variants;
    int overlap_variants;
    int oracle_checks;
    int gjk_checks;
    int penetration_checks;
    int classification_matches;
    int depth_checks;
    int unique_normal_checks;
    int ambiguous_normal_cases;
    int swap_checks;
    int translation_checks;
    int scale_checks;
    int quaternion_sign_checks;
    int maximum_oracle_axes;
    int maximum_oracle_face_axes;
    int maximum_oracle_edge_cross_axes;
    int maximum_gjk_iterations;
    int gjk_iteration_limit_hits;
    uint64_t maximum_gjk_seed;
    int maximum_gjk_pair;
    int maximum_gjk_sample;
    int maximum_gjk_variant;
    int maximum_penetration_directions;
    double maximum_depth_error_m;
    double maximum_normal_error;
    double maximum_metamorphic_depth_error_m;
    int replay_records;
    int failures;
    BallRigid3DConvexDifferentialAuditFailureStage first_failure_stage;
    uint64_t first_failure_seed;
    int first_failure_pair;
    int first_failure_sample;
    int first_failure_variant;
} BallRigid3DConvexDifferentialAuditSummary;

const char* ball_rigid3d_convex_differential_audit_failure_stage_name(
    BallRigid3DConvexDifferentialAuditFailureStage stage);
bool ball_rigid3d_convex_differential_audit_summary_validate(
    const BallRigid3DConvexDifferentialAuditSummary* summary);
bool ball_rigid3d_convex_differential_audit_run(
    const char* profile_name,
    BallRigid3DConvexDifferentialAuditSummary* out_summary);
bool ball_rigid3d_convex_differential_audit_summary_write(
    const BallRigid3DConvexDifferentialAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
