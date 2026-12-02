#include "physics/rigid2d/rigid_solver_2d.h"

#include <math.h>
#include <stdio.h>

#include "physics/rigid2d/rigid_core_adapter_2d.h"

BallRigidSolverConfig2D ball_rigid_solver_config_default(void) {
    return ball_rigid_core_adapter_solver_config_from_core(core_rigid2d_solver_config_default());
}

bool ball_rigid_solver_apply_contact(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    BallRigidSolverResult2D* out_result) {
    if (out_result == NULL) {
        return false;
    }

    BallRigidSolverResult2D result = {0};
    *out_result = result;
    return ball_rigid_core_adapter_solver_apply_contact(body_a, body_b, manifold, config, out_result);
}

bool ball_rigid_solver_apply_contact_angular(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    double dt_seconds,
    BallRigidSolverAngularResult2D* out_result) {
    if (out_result == NULL) {
        return false;
    }

    BallRigidSolverAngularResult2D result = {0};
    *out_result = result;
    return ball_rigid_core_adapter_solver_apply_contact_angular(
        body_a,
        body_b,
        manifold,
        config,
        dt_seconds,
        out_result);
}

bool ball_rigid_solver_apply_contact_friction(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    double dt_seconds,
    BallRigidSolverFrictionResult2D* out_result) {
    if (out_result == NULL) {
        return false;
    }

    BallRigidSolverFrictionResult2D result = {0};
    *out_result = result;
    return ball_rigid_core_adapter_solver_apply_contact_friction(
        body_a,
        body_b,
        manifold,
        config,
        dt_seconds,
        out_result);
}

bool ball_rigid_solver_result_write_summary(
    const BallRigidSolverResult2D* result,
    int body_a_id,
    int body_b_id,
    char* buffer,
    size_t buffer_size) {
    if (result == NULL ||
        body_a_id < 0 ||
        body_b_id < 0 ||
        body_a_id == body_b_id ||
        buffer == NULL ||
        buffer_size == 0 ||
        !isfinite(result->normal_speed_before_mps) ||
        !isfinite(result->normal_impulse_kg_mps) ||
        !isfinite(result->correction_depth_m) ||
        !isfinite(result->position_correction_a_m.x) ||
        !isfinite(result->position_correction_a_m.y) ||
        !isfinite(result->position_correction_b_m.x) ||
        !isfinite(result->position_correction_b_m.y)) {
        return false;
    }

    const int written = snprintf(
        buffer,
        buffer_size,
        "solve body_a=%d body_b=%d normal_speed=%.3fm/s impulse=%.3fkg_mps correction_depth=%.3fm correction_a=(%.3f,%.3f)m correction_b=(%.3f,%.3f)m applied_impulse=%d applied_position=%d applied_friction=%d",
        body_a_id,
        body_b_id,
        result->normal_speed_before_mps,
        result->normal_impulse_kg_mps,
        result->correction_depth_m,
        result->position_correction_a_m.x,
        result->position_correction_a_m.y,
        result->position_correction_b_m.x,
        result->position_correction_b_m.y,
        result->impulse_applied ? 1 : 0,
        result->positional_correction_applied ? 1 : 0,
        result->friction_applied ? 1 : 0);

    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_rigid_solver_angular_result_write_summary(
    const BallRigidSolverAngularResult2D* result,
    int body_a_id,
    int body_b_id,
    char* buffer,
    size_t buffer_size) {
    if (result == NULL ||
        body_a_id < 0 ||
        body_b_id < 0 ||
        body_a_id == body_b_id ||
        buffer == NULL ||
        buffer_size == 0 ||
        !isfinite(result->normal_speed_before_mps) ||
        !isfinite(result->normal_impulse_kg_mps) ||
        !isfinite(result->angular_denominator) ||
        !isfinite(result->contact_offset_a_cross_normal) ||
        !isfinite(result->contact_offset_b_cross_normal) ||
        !isfinite(result->angular_impulse_a_radps) ||
        !isfinite(result->angular_impulse_b_radps) ||
        !isfinite(result->angle_delta_a_rad) ||
        !isfinite(result->angle_delta_b_rad) ||
        !isfinite(result->correction_depth_m) ||
        !isfinite(result->contact_point_m.x) ||
        !isfinite(result->contact_point_m.y) ||
        !isfinite(result->position_correction_a_m.x) ||
        !isfinite(result->position_correction_a_m.y) ||
        !isfinite(result->position_correction_b_m.x) ||
        !isfinite(result->position_correction_b_m.y)) {
        return false;
    }

    const int written = snprintf(
        buffer,
        buffer_size,
        "angular_solve body_a=%d body_b=%d contact=(%.3f,%.3f)m normal_speed=%.3fm/s impulse=%.3fkg_mps angular_denominator=%.3f rna=%.3f rnb=%.3f angular_impulse_a=%.3frad/s angular_impulse_b=%.3frad/s angle_delta_a=%.3frad angle_delta_b=%.3frad correction_depth=%.3fm correction_a=(%.3f,%.3f)m correction_b=(%.3f,%.3f)m applied_impulse=%d applied_position=%d integrated_angle=%d",
        body_a_id,
        body_b_id,
        result->contact_point_m.x,
        result->contact_point_m.y,
        result->normal_speed_before_mps,
        result->normal_impulse_kg_mps,
        result->angular_denominator,
        result->contact_offset_a_cross_normal,
        result->contact_offset_b_cross_normal,
        result->angular_impulse_a_radps,
        result->angular_impulse_b_radps,
        result->angle_delta_a_rad,
        result->angle_delta_b_rad,
        result->correction_depth_m,
        result->position_correction_a_m.x,
        result->position_correction_a_m.y,
        result->position_correction_b_m.x,
        result->position_correction_b_m.y,
        result->impulse_applied ? 1 : 0,
        result->positional_correction_applied ? 1 : 0,
        result->angle_integrated ? 1 : 0);

    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_rigid_solver_friction_result_write_summary(
    const BallRigidSolverFrictionResult2D* result,
    int body_a_id,
    int body_b_id,
    char* buffer,
    size_t buffer_size) {
    if (result == NULL ||
        body_a_id < 0 ||
        body_b_id < 0 ||
        body_a_id == body_b_id ||
        buffer == NULL ||
        buffer_size == 0 ||
        !isfinite(result->tangent_speed_before_mps) ||
        !isfinite(result->tangent_impulse_kg_mps) ||
        !isfinite(result->max_tangent_impulse_kg_mps) ||
        !isfinite(result->tangent_denominator) ||
        !isfinite(result->contact_offset_a_cross_tangent) ||
        !isfinite(result->contact_offset_b_cross_tangent) ||
        !isfinite(result->angular_friction_a_radps) ||
        !isfinite(result->angular_friction_b_radps) ||
        !isfinite(result->tangent.x) ||
        !isfinite(result->tangent.y)) {
        return false;
    }

    const int written = snprintf(
        buffer,
        buffer_size,
        "friction_solve body_a=%d body_b=%d tangent=(%.3f,%.3f) tangent_speed=%.3fm/s tangent_impulse=%.3fkg_mps max_tangent_impulse=%.3fkg_mps tangent_denominator=%.3f rta=%.3f rtb=%.3f angular_friction_a=%.3frad/s angular_friction_b=%.3frad/s applied_friction=%d friction_clamped=%d",
        body_a_id,
        body_b_id,
        result->tangent.x,
        result->tangent.y,
        result->tangent_speed_before_mps,
        result->tangent_impulse_kg_mps,
        result->max_tangent_impulse_kg_mps,
        result->tangent_denominator,
        result->contact_offset_a_cross_tangent,
        result->contact_offset_b_cross_tangent,
        result->angular_friction_a_radps,
        result->angular_friction_b_radps,
        result->friction_applied ? 1 : 0,
        result->friction_clamped ? 1 : 0);

    return written >= 0 && (size_t)written < buffer_size;
}
