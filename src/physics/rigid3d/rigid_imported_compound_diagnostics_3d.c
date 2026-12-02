#include "physics/rigid3d/rigid_imported_compound_diagnostics_3d.h"

#include <math.h>
#include <string.h>

static BallCollisionQuat3D conjugate(BallCollisionQuat3D q) {
    return (BallCollisionQuat3D){q.w, -q.x, -q.y, -q.z};
}

static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = {q.x, q.y, q.z};
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u, uv);
    return ball_collision_geometry_vec3_add(v,
        ball_collision_geometry_vec3_add(
            ball_collision_geometry_vec3_scale(uv, 2.0*q.w),
            ball_collision_geometry_vec3_scale(uuv, 2.0)));
}

double ball_rigid3d_imported_compound_kinetic_energy_j(const BallRigidBody3D* body) {
    if (body == NULL || body->is_static) return 0.0;
    const BallCollisionVec3 local_angular = rotate(
        conjugate(body->orientation), body->angular_velocity_radps);
    const double linear = 0.5 * body->mass_kg *
        ball_collision_geometry_vec3_dot(body->velocity_mps, body->velocity_mps);
    const double angular = 0.5 * (
        body->inertia_kg_m2.x*local_angular.x*local_angular.x +
        body->inertia_kg_m2.y*local_angular.y*local_angular.y +
        body->inertia_kg_m2.z*local_angular.z*local_angular.z);
    return linear + angular;
}

double ball_rigid3d_imported_compound_mechanical_energy_j(
    const BallRigidBody3D* body,
    BallCollisionVec3 gravity_mps2) {
    if (body == NULL || body->is_static) return 0.0;
    return ball_rigid3d_imported_compound_kinetic_energy_j(body) -
        body->mass_kg * ball_collision_geometry_vec3_dot(gravity_mps2, body->position_m);
}

void ball_rigid3d_imported_compound_diagnostics_reset(
    BallRigid3DImportedCompoundDiagnostics* diagnostics,
    const BallRigidBody3D* body,
    BallCollisionVec3 gravity_mps2) {
    if (diagnostics == NULL || body == NULL) return;
    memset(diagnostics, 0, sizeof(*diagnostics));
    const double mechanical = ball_rigid3d_imported_compound_mechanical_energy_j(
        body, gravity_mps2);
    diagnostics->initial_mechanical_energy_j = mechanical;
    diagnostics->current_mechanical_energy_j = mechanical;
    diagnostics->minimum_mechanical_energy_j = mechanical;
    diagnostics->maximum_mechanical_energy_j = mechanical;
    diagnostics->current_kinetic_energy_j =
        ball_rigid3d_imported_compound_kinetic_energy_j(body);
    diagnostics->peak_kinetic_energy_j = diagnostics->current_kinetic_energy_j;
}

void ball_rigid3d_imported_compound_diagnostics_sample(
    BallRigid3DImportedCompoundDiagnostics* diagnostics,
    const BallRigidBody3D* body,
    BallCollisionVec3 gravity_mps2,
    int frame,
    int late_window_start_frame,
    int manifold_points,
    double support_span_m,
    const BallRigid3DConvexManifoldSolverResult* solver,
    const BallRigid3DContactCache* cache) {
    if (diagnostics == NULL || body == NULL || cache == NULL) return;
    const double previous = diagnostics->current_mechanical_energy_j;
    const double mechanical = ball_rigid3d_imported_compound_mechanical_energy_j(
        body, gravity_mps2);
    const double kinetic = ball_rigid3d_imported_compound_kinetic_energy_j(body);
    const double linear_speed = ball_collision_geometry_vec3_length(body->velocity_mps);
    const double angular_speed = ball_collision_geometry_vec3_length(
        body->angular_velocity_radps);
    diagnostics->current_mechanical_energy_j = mechanical;
    diagnostics->current_kinetic_energy_j = kinetic;
    diagnostics->current_linear_speed_mps = linear_speed;
    diagnostics->current_angular_speed_radps = angular_speed;
    diagnostics->minimum_mechanical_energy_j = fmin(
        diagnostics->minimum_mechanical_energy_j, mechanical);
    diagnostics->maximum_mechanical_energy_j = fmax(
        diagnostics->maximum_mechanical_energy_j, mechanical);
    diagnostics->peak_kinetic_energy_j = fmax(diagnostics->peak_kinetic_energy_j, kinetic);
    diagnostics->peak_linear_speed_mps = fmax(
        diagnostics->peak_linear_speed_mps, linear_speed);
    diagnostics->peak_angular_speed_radps = fmax(
        diagnostics->peak_angular_speed_radps, angular_speed);
    if (frame >= late_window_start_frame)
        diagnostics->late_peak_angular_speed_radps = fmax(
            diagnostics->late_peak_angular_speed_radps, angular_speed);
    const double energy_growth = mechanical - previous;
    if (energy_growth > 1.0e-9) {
        ++diagnostics->energy_growth_frames;
        diagnostics->maximum_step_energy_growth_j = fmax(
            diagnostics->maximum_step_energy_growth_j, energy_growth);
    }
    if (manifold_points > 0) {
        ++diagnostics->manifold_frames;
        if (manifold_points >= 2) ++diagnostics->multi_point_manifold_frames;
        if ((size_t)manifold_points > diagnostics->maximum_manifold_points)
            diagnostics->maximum_manifold_points = (size_t)manifold_points;
        diagnostics->maximum_support_span_m = fmax(
            diagnostics->maximum_support_span_m, support_span_m);
    }
    if (solver != NULL) {
        if (solver->warm_started_points > 0) ++diagnostics->warm_started_frames;
        if (solver->friction_applied) ++diagnostics->friction_frames;
        diagnostics->sticking_points += (size_t)solver->sticking_points;
        diagnostics->sliding_points += (size_t)solver->sliding_points;
        diagnostics->friction_clamped_points += (size_t)solver->friction_clamped_points;
        diagnostics->exact_cache_matches += (size_t)solver->exact_cache_matches;
        diagnostics->anchor_cache_matches += (size_t)solver->anchor_cache_matches;
        diagnostics->new_cache_points += (size_t)solver->new_cache_points;
        if (solver->correction_applied) {
            ++diagnostics->position_correction_frames;
            diagnostics->cumulative_position_correction_m +=
                solver->position_correction_m;
            diagnostics->maximum_position_correction_m = fmax(
                diagnostics->maximum_position_correction_m,
                solver->position_correction_m);
        }
    }
    diagnostics->normal_resets = (size_t)cache->diagnostics.normal_resets;
}
