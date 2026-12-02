#ifndef BALL_BOUNCE_RIGID_CORE_ADAPTER_2D_H
#define BALL_BOUNCE_RIGID_CORE_ADAPTER_2D_H

#include <stdbool.h>

#include "core_rigid2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"

CoreRigid2DMaterial ball_rigid_core_adapter_material_to_core(BallRigidBodyMaterial2D material);
BallRigidBodyMaterial2D ball_rigid_core_adapter_material_from_core(CoreRigid2DMaterial material);

CoreRigid2DSolverConfig ball_rigid_core_adapter_solver_config_to_core(BallRigidSolverConfig2D config);
BallRigidSolverConfig2D ball_rigid_core_adapter_solver_config_from_core(CoreRigid2DSolverConfig config);

bool ball_rigid_core_adapter_body_to_core(const BallRigidBody2D* body, CoreRigid2DBody* out_body);
bool ball_rigid_core_adapter_body_from_core(const CoreRigid2DBody* body, BallRigidBody2D* out_body);

double ball_rigid_core_adapter_compute_circle_inertia(double mass_kg, double radius_m);
double ball_rigid_core_adapter_compute_box_inertia(double mass_kg, double half_width_m, double half_height_m);
double ball_rigid_core_adapter_compute_polygon_inertia(
    double mass_kg,
    const BallCollisionVec2* vertices,
    int vertex_count);
double ball_rigid_core_adapter_compute_shape_inertia(double mass_kg, const BallCollisionShape2D* shape);

bool ball_rigid_core_adapter_body_init_dynamic(
    BallRigidBody2D* out_body,
    int id,
    BallCollisionShape2D shape,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double mass_kg,
    BallRigidBodyMaterial2D material);
bool ball_rigid_core_adapter_body_init_static(
    BallRigidBody2D* out_body,
    int id,
    BallCollisionShape2D shape,
    BallCollisionVec2 position_m,
    double angle_rad,
    BallRigidBodyMaterial2D material);
bool ball_rigid_core_adapter_body_set_mass(BallRigidBody2D* body, double mass_kg);

bool ball_rigid_core_adapter_solver_apply_contact(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    BallRigidSolverResult2D* out_result);
bool ball_rigid_core_adapter_solver_apply_contact_angular(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    double dt_seconds,
    BallRigidSolverAngularResult2D* out_result);
bool ball_rigid_core_adapter_solver_apply_contact_friction(
    BallRigidBody2D* body_a,
    BallRigidBody2D* body_b,
    const BallContactManifold2D* manifold,
    BallRigidSolverConfig2D config,
    double dt_seconds,
    BallRigidSolverFrictionResult2D* out_result);

#endif
