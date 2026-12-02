#ifndef BALL_RIGID_IMPORTED_COMPOUND_DIAGNOSTICS_3D_H
#define BALL_RIGID_IMPORTED_COMPOUND_DIAGNOSTICS_3D_H

#include "physics/rigid3d/rigid_convex_manifold_solver_3d.h"

typedef struct BallRigid3DImportedCompoundDiagnostics {
    double initial_mechanical_energy_j;
    double current_mechanical_energy_j;
    double minimum_mechanical_energy_j;
    double maximum_mechanical_energy_j;
    double maximum_step_energy_growth_j;
    double current_kinetic_energy_j;
    double peak_kinetic_energy_j;
    double current_linear_speed_mps;
    double peak_linear_speed_mps;
    double current_angular_speed_radps;
    double peak_angular_speed_radps;
    double late_peak_angular_speed_radps;
    size_t energy_growth_frames;
    size_t manifold_frames;
    size_t multi_point_manifold_frames;
    size_t maximum_manifold_points;
    size_t warm_started_frames;
    size_t friction_frames;
    size_t sticking_points;
    size_t sliding_points;
    size_t friction_clamped_points;
    size_t exact_cache_matches;
    size_t anchor_cache_matches;
    size_t new_cache_points;
    size_t normal_resets;
    size_t position_correction_frames;
    double cumulative_position_correction_m;
    double maximum_position_correction_m;
    size_t contact_damping_frames;
    double contact_damping_energy_removed_j;
    double maximum_support_span_m;
} BallRigid3DImportedCompoundDiagnostics;

void ball_rigid3d_imported_compound_diagnostics_reset(
    BallRigid3DImportedCompoundDiagnostics* diagnostics,
    const BallRigidBody3D* body,
    BallCollisionVec3 gravity_mps2);
void ball_rigid3d_imported_compound_diagnostics_sample(
    BallRigid3DImportedCompoundDiagnostics* diagnostics,
    const BallRigidBody3D* body,
    BallCollisionVec3 gravity_mps2,
    int frame,
    int late_window_start_frame,
    int manifold_points,
    double support_span_m,
    const BallRigid3DConvexManifoldSolverResult* optional_solver_result,
    const BallRigid3DContactCache* contact_cache);
double ball_rigid3d_imported_compound_kinetic_energy_j(const BallRigidBody3D* body);
double ball_rigid3d_imported_compound_mechanical_energy_j(
    const BallRigidBody3D* body,
    BallCollisionVec3 gravity_mps2);

#endif
