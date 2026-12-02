#ifndef BALL_BOUNCE_RIGID_SOLVER_2D_H
#define BALL_BOUNCE_RIGID_SOLVER_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision2d/collision_manifold_2d.h"
#include "physics/rigid2d/rigid_body_2d.h"

typedef struct BallRigidSolverConfig2D {
    double restitution;
    double positional_correction_percent;
    double positional_slop_m;
    bool enable_friction;
    double friction_coefficient;
} BallRigidSolverConfig2D;

typedef struct BallRigidSolverResult2D {
    bool impulse_applied;
    bool positional_correction_applied;
    bool friction_applied;
    double normal_speed_before_mps;
    double normal_impulse_kg_mps;
    double correction_depth_m;
    BallCollisionVec2 position_correction_a_m;
    BallCollisionVec2 position_correction_b_m;
} BallRigidSolverResult2D;

typedef struct BallRigidSolverAngularResult2D {
    bool impulse_applied;
    bool positional_correction_applied;
    bool angle_integrated;
    double normal_speed_before_mps;
    double normal_impulse_kg_mps;
    double angular_denominator;
    double contact_offset_a_cross_normal;
    double contact_offset_b_cross_normal;
    double angular_impulse_a_radps;
    double angular_impulse_b_radps;
    double angle_delta_a_rad;
    double angle_delta_b_rad;
    double correction_depth_m;
    BallCollisionVec2 contact_point_m;
    BallCollisionVec2 position_correction_a_m;
    BallCollisionVec2 position_correction_b_m;
} BallRigidSolverAngularResult2D;

typedef struct BallRigidSolverFrictionResult2D {
    BallRigidSolverAngularResult2D normal;
    bool friction_applied;
    bool friction_clamped;
    double tangent_speed_before_mps;
    double tangent_impulse_kg_mps;
    double max_tangent_impulse_kg_mps;
    double tangent_denominator;
    double contact_offset_a_cross_tangent;
    double contact_offset_b_cross_tangent;
    double angular_friction_a_radps;
    double angular_friction_b_radps;
    BallCollisionVec2 tangent;
} BallRigidSolverFrictionResult2D;

BallRigidSolverConfig2D ball_rigid_solver_config_default(void);

bool ball_rigid_solver_apply_contact(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    BallRigidSolverResult2D* out_result);

bool ball_rigid_solver_apply_contact_angular(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    double dt_seconds,
    BallRigidSolverAngularResult2D* out_result);

bool ball_rigid_solver_apply_contact_friction(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    double dt_seconds,
    BallRigidSolverFrictionResult2D* out_result);

bool ball_rigid_solver_result_write_summary(
    const BallRigidSolverResult2D* result,
    int body_a_id,
    int body_b_id,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_solver_angular_result_write_summary(
    const BallRigidSolverAngularResult2D* result,
    int body_a_id,
    int body_b_id,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_solver_friction_result_write_summary(
    const BallRigidSolverFrictionResult2D* result,
    int body_a_id,
    int body_b_id,
    char* buffer,
    size_t buffer_size);

#endif
