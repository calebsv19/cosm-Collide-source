#ifndef BALL_BOUNCE_RIGID_CONVEX_CCD_ROTATION_STRESS_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CCD_ROTATION_STRESS_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>

typedef enum BallRigid3DRotationStressFailureStage {
    BALL_RIGID3D_ROTATION_STRESS_FAILURE_NONE = 0,
    BALL_RIGID3D_ROTATION_STRESS_FAILURE_PROFILE,
    BALL_RIGID3D_ROTATION_STRESS_FAILURE_FIXTURE,
    BALL_RIGID3D_ROTATION_STRESS_FAILURE_ORACLE,
    BALL_RIGID3D_ROTATION_STRESS_FAILURE_CAST,
    BALL_RIGID3D_ROTATION_STRESS_FAILURE_DETERMINISM,
    BALL_RIGID3D_ROTATION_STRESS_FAILURE_REVERSAL,
    BALL_RIGID3D_ROTATION_STRESS_FAILURE_TRANSLATION,
    BALL_RIGID3D_ROTATION_STRESS_FAILURE_TOI,
    BALL_RIGID3D_ROTATION_STRESS_FAILURE_WITNESS,
    BALL_RIGID3D_ROTATION_STRESS_FAILURE_DIAGNOSTIC
} BallRigid3DRotationStressFailureStage;

typedef struct BallRigid3DRotationStressSummary {
    const char* profile_name;
    unsigned int seed;
    int fixture_count;
    int cast_queries;
    int oracle_queries;
    int oracle_hits;
    int oracle_no_hits;
    int oracle_matches;
    int deterministic_repeats;
    int reversal_checks;
    int common_translation_checks;
    int multi_axis_checks;
    int mixed_shape_checks;
    int combined_motion_checks;
    int dynamic_pair_checks;
    int endpoint_miss_checks;
    int near_miss_checks;
    int grazing_checks;
    int box_cases;
    int hull_cases;
    int sphere_cases;
    int invalid_injections;
    int atomic_diagnostics;
    int forced_cast_limit_rescues;
    int forced_distance_iteration_limits;
    int total_cast_iterations;
    int total_refinement_iterations;
    int total_distance_queries;
    int total_distance_iterations;
    int maximum_cast_iterations;
    int maximum_refinement_iterations;
    double maximum_toi_error;
    double maximum_witness_distance_m;
    double maximum_point_motion_bound_m;
    int failures;
    BallRigid3DRotationStressFailureStage first_failure_stage;
    int first_failure_fixture;
    unsigned int first_failure_seed;
} BallRigid3DRotationStressSummary;

const char* ball_rigid3d_rotation_stress_failure_stage_name(
    BallRigid3DRotationStressFailureStage stage);
bool ball_rigid3d_rotation_stress_audit_run(
    const char* profile_name,
    BallRigid3DRotationStressSummary* out_summary);
bool ball_rigid3d_rotation_stress_summary_validate(
    const BallRigid3DRotationStressSummary* summary);
bool ball_rigid3d_rotation_stress_summary_write(
    const BallRigid3DRotationStressSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
