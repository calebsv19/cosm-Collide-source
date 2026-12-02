#ifndef BALL_BOUNCE_RIGID_BODY_2D_H
#define BALL_BOUNCE_RIGID_BODY_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision2d/collision_shapes_2d.h"

typedef struct BallRigidBodyMaterial2D {
    double restitution;
    double friction;
} BallRigidBodyMaterial2D;

typedef struct BallRigidBody2D {
    int id;
    BallCollisionShape2D shape;
    BallCollisionVec2 position_m;
    BallCollisionVec2 velocity_mps;
    double angle_rad;
    double angular_velocity_radps;
    double mass_kg;
    double inverse_mass;
    double inertia_kg_m2;
    double inverse_inertia;
    BallRigidBodyMaterial2D material;
    bool is_static;
    bool lock_rotation;
} BallRigidBody2D;

BallRigidBodyMaterial2D ball_rigid_body_material_default(void);
BallRigidBodyMaterial2D ball_rigid_body_material(double restitution, double friction);

double ball_rigid_body_compute_circle_inertia(double mass_kg, double radius_m);
double ball_rigid_body_compute_box_inertia(double mass_kg, double half_width_m, double half_height_m);
double ball_rigid_body_compute_polygon_inertia(
    double mass_kg,
    const BallCollisionVec2* vertices,
    int vertex_count);
double ball_rigid_body_compute_shape_inertia(double mass_kg, const BallCollisionShape2D* shape);

bool ball_rigid_body_init_dynamic(
    BallRigidBody2D* out_body,
    int id,
    BallCollisionShape2D shape,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double mass_kg,
    BallRigidBodyMaterial2D material);

bool ball_rigid_body_init_dynamic_shape(
    BallRigidBody2D* out_body,
    int id,
    const BallCollisionShape2D* shape,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double mass_kg,
    BallRigidBodyMaterial2D material);

bool ball_rigid_body_init_static(
    BallRigidBody2D* out_body,
    int id,
    BallCollisionShape2D shape,
    BallCollisionVec2 position_m,
    double angle_rad,
    BallRigidBodyMaterial2D material);

bool ball_rigid_body_set_mass(BallRigidBody2D* body, double mass_kg);
bool ball_rigid_body_validate(const BallRigidBody2D* body);
bool ball_rigid_body_write_summary(const BallRigidBody2D* body, char* buffer, size_t buffer_size);

#endif
