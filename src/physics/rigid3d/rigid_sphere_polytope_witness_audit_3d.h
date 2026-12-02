#ifndef BALL_BOUNCE_RIGID_SPHERE_POLYTOPE_WITNESS_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_SPHERE_POLYTOPE_WITNESS_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>

typedef enum BallRigid3DSpherePolytopeWitnessFailureStage {
    BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_NONE = 0,
    BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_PROFILE,
    BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_FIXTURE,
    BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_ORACLE,
    BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_PENETRATION,
    BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_MANIFOLD,
    BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_FEATURE,
    BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_WITNESS,
    BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_LEVER_ARM,
    BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_SOLVER,
    BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_TORQUE,
    BALL_RIGID3D_SPHERE_POLYTOPE_WITNESS_FAILURE_TEMPORAL
} BallRigid3DSpherePolytopeWitnessFailureStage;

typedef struct BallRigid3DSpherePolytopeWitnessSummary {
    const char* profile_name;
    int polytope_families;
    int feature_modes;
    int variants_per_case;
    int base_cases;
    int matrix_queries;
    int temporal_queries;
    int total_queries;
    int face_queries;
    int edge_queries;
    int vertex_queries;
    int swap_checks;
    int translation_checks;
    int scale_checks;
    int quaternion_sign_checks;
    int oracle_checks;
    int penetration_checks;
    int manifold_checks;
    int witness_checks;
    int lever_arm_checks;
    int solver_checks;
    int torque_checks;
    int sphere_zero_torque_checks;
    int temporal_transition_checks;
    double maximum_witness_error_m;
    double maximum_tangential_error_m;
    double maximum_lever_error_m;
    double maximum_sphere_torque_arm_m;
    double maximum_angular_delta_error_radps;
    double maximum_temporal_delta_error_m;
    int replay_records;
    int failures;
    BallRigid3DSpherePolytopeWitnessFailureStage first_failure_stage;
    int first_failure_family;
    int first_failure_feature;
    int first_failure_variant;
    int first_failure_frame;
} BallRigid3DSpherePolytopeWitnessSummary;

const char* ball_rigid3d_sphere_polytope_witness_failure_stage_name(
    BallRigid3DSpherePolytopeWitnessFailureStage stage);
bool ball_rigid3d_sphere_polytope_witness_summary_validate(
    const BallRigid3DSpherePolytopeWitnessSummary* summary);
bool ball_rigid3d_sphere_polytope_witness_audit_run(
    const char* profile_name,
    BallRigid3DSpherePolytopeWitnessSummary* out_summary);
bool ball_rigid3d_sphere_polytope_witness_summary_write(
    const BallRigid3DSpherePolytopeWitnessSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
