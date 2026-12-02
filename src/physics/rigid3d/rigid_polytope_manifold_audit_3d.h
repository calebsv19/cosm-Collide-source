#ifndef BALL_BOUNCE_RIGID_POLYTOPE_MANIFOLD_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_POLYTOPE_MANIFOLD_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum BallRigid3DPolytopeManifoldAuditFailureStage {
    BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_NONE = 0,
    BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_PROFILE,
    BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_FIXTURE,
    BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_SAT,
    BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_ORACLE,
    BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_PENETRATION,
    BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_MANIFOLD,
    BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_FEATURE,
    BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_POINT_SET,
    BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_REDUCTION,
    BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_SOLVER,
    BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_TORQUE,
    BALL_RIGID3D_POLYTOPE_MANIFOLD_AUDIT_FAILURE_TEMPORAL
} BallRigid3DPolytopeManifoldAuditFailureStage;

typedef struct BallRigid3DPolytopeManifoldAuditSummary {
    const char* profile_name;
    uint64_t master_seed;
    int pair_families;
    int samples_per_pair;
    int variants_per_sample;
    int base_cases;
    int matrix_queries;
    int temporal_queries;
    int total_queries;
    int face_queries;
    int edge_edge_queries;
    int ambiguous_axis_queries;
    int swap_checks;
    int translation_checks;
    int scale_checks;
    int quaternion_sign_checks;
    int exact_point_set_checks;
    int reduced_point_set_checks;
    int point_membership_checks;
    int centroid_coverage_checks;
    int area_coverage_checks;
    int solver_checks;
    int aggregate_torque_checks;
    int temporal_feature_transitions;
    double minimum_reduced_area_ratio;
    double maximum_point_error_m;
    double maximum_centroid_error_m;
    double maximum_depth_error_m;
    double maximum_aggregate_torque_error_radps;
    double maximum_temporal_point_delta_m;
    int replay_records;
    int failures;
    BallRigid3DPolytopeManifoldAuditFailureStage first_failure_stage;
    uint64_t first_failure_seed;
    int first_failure_pair;
    int first_failure_sample;
    int first_failure_variant;
    int first_failure_frame;
} BallRigid3DPolytopeManifoldAuditSummary;

const char* ball_rigid3d_polytope_manifold_audit_failure_stage_name(
    BallRigid3DPolytopeManifoldAuditFailureStage stage);
bool ball_rigid3d_polytope_manifold_audit_summary_validate(
    const BallRigid3DPolytopeManifoldAuditSummary* summary);
bool ball_rigid3d_polytope_manifold_audit_run(
    const char* profile_name,
    BallRigid3DPolytopeManifoldAuditSummary* out_summary);
bool ball_rigid3d_polytope_manifold_audit_summary_write(
    const BallRigid3DPolytopeManifoldAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
