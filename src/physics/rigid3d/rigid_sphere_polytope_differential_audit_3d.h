#ifndef BALL_BOUNCE_RIGID_SPHERE_POLYTOPE_DIFFERENTIAL_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_SPHERE_POLYTOPE_DIFFERENTIAL_AUDIT_3D_H

#include "physics/collision3d/collision_convex_penetration_3d.h"
#include "physics/collision3d/collision_sphere_polytope_oracle_3d.h"

#include <stddef.h>
#include <stdint.h>

enum {
    BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_GJK_STABILITY_LIMIT = 16
};

typedef enum BallRigid3DSpherePolytopeDifferentialFailureStage {
    BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_NONE = 0,
    BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_PROFILE,
    BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_FIXTURE,
    BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_ORACLE,
    BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_GJK,
    BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_PENETRATION,
    BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_CLASSIFICATION,
    BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_DEPTH,
    BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_NORMAL,
    BALL_RIGID3D_SPHERE_POLYTOPE_DIFFERENTIAL_FAILURE_METAMORPHIC
} BallRigid3DSpherePolytopeDifferentialFailureStage;

typedef struct BallRigid3DSpherePolytopeDifferentialSummary {
    const char* profile_name;
    uint64_t master_seed;
    int polytope_families;
    int samples_per_family;
    int variants_per_sample;
    int base_cases;
    int query_variants;
    int separated_variants;
    int touching_variants;
    int overlap_variants;
    int outside_center_variants;
    int inside_center_variants;
    int face_feature_variants;
    int edge_feature_variants;
    int vertex_feature_variants;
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
    int maximum_tested_triangles;
    int maximum_gjk_iterations;
    int maximum_unrecovered_gjk_iterations;
    int gjk_analytic_recoveries;
    int gjk_iteration_limit_hits;
    uint64_t maximum_gjk_seed;
    int maximum_gjk_family;
    int maximum_gjk_sample;
    int maximum_gjk_variant;
    int maximum_penetration_directions;
    double maximum_depth_error_m;
    double maximum_normal_error;
    double maximum_metamorphic_depth_error_m;
    int replay_records;
    int failures;
    BallRigid3DSpherePolytopeDifferentialFailureStage first_failure_stage;
    uint64_t first_failure_seed;
    int first_failure_family;
    int first_failure_sample;
    int first_failure_variant;
} BallRigid3DSpherePolytopeDifferentialSummary;

const char* ball_rigid3d_sphere_polytope_differential_failure_stage_name(
    BallRigid3DSpherePolytopeDifferentialFailureStage stage);
bool ball_rigid3d_sphere_polytope_differential_summary_validate(
    const BallRigid3DSpherePolytopeDifferentialSummary* summary);
bool ball_rigid3d_sphere_polytope_differential_audit_run(
    const char* profile_name,
    BallRigid3DSpherePolytopeDifferentialSummary* out_summary);
bool ball_rigid3d_sphere_polytope_differential_summary_write(
    const BallRigid3DSpherePolytopeDifferentialSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
