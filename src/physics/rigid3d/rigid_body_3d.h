#ifndef BALL_BOUNCE_RIGID_BODY_3D_H
#define BALL_BOUNCE_RIGID_BODY_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision3d/collision_shapes_3d.h"

typedef struct BallRigidBodyMaterial3D {
    double restitution;
    double friction;
} BallRigidBodyMaterial3D;

typedef struct BallRigidBody3D {
    int id;
    BallCollisionShape3D shape;
    BallCollisionVec3 position_m;
    BallCollisionQuat3D orientation;
    BallCollisionVec3 velocity_mps;
    BallCollisionVec3 angular_velocity_radps;
    double mass_kg;
    double inverse_mass;
    BallCollisionVec3 inertia_kg_m2;
    BallCollisionVec3 inverse_inertia;
    BallRigidBodyMaterial3D material;
    bool is_static;
} BallRigidBody3D;

typedef enum BallRigidBody3DValidationFailure {
    BALL_RIGID_BODY_3D_VALIDATION_NONE = 0,
    BALL_RIGID_BODY_3D_VALIDATION_NULL,
    BALL_RIGID_BODY_3D_VALIDATION_SHAPE,
    BALL_RIGID_BODY_3D_VALIDATION_POSITION,
    BALL_RIGID_BODY_3D_VALIDATION_ORIENTATION,
    BALL_RIGID_BODY_3D_VALIDATION_VELOCITY,
    BALL_RIGID_BODY_3D_VALIDATION_ANGULAR_VELOCITY,
    BALL_RIGID_BODY_3D_VALIDATION_MATERIAL,
    BALL_RIGID_BODY_3D_VALIDATION_STATIC_MASS,
    BALL_RIGID_BODY_3D_VALIDATION_STATIC_INVERSE_MASS,
    BALL_RIGID_BODY_3D_VALIDATION_STATIC_INVERSE_INERTIA,
    BALL_RIGID_BODY_3D_VALIDATION_DYNAMIC_MASS,
    BALL_RIGID_BODY_3D_VALIDATION_DYNAMIC_INVERSE_MASS,
    BALL_RIGID_BODY_3D_VALIDATION_DYNAMIC_INERTIA,
    BALL_RIGID_BODY_3D_VALIDATION_DYNAMIC_INVERSE_INERTIA
} BallRigidBody3DValidationFailure;

BallRigidBodyMaterial3D ball_rigid_body_material_3d_default(void);
BallRigidBodyMaterial3D ball_rigid_body_material_3d(double restitution, double friction);

BallCollisionVec3 ball_rigid_body_compute_sphere_inertia_3d(double mass_kg, double radius_m);
BallCollisionVec3 ball_rigid_body_compute_box_inertia_3d(double mass_kg, BallCollisionVec3 half_extents_m);
BallCollisionVec3 ball_rigid_body_compute_shape_inertia_3d(double mass_kg, const BallCollisionShape3D* shape);

bool ball_rigid_body_init_dynamic_3d(
    BallRigidBody3D* out_body,
    int id,
    BallCollisionShape3D shape,
    BallCollisionVec3 position_m,
    BallCollisionVec3 velocity_mps,
    double mass_kg,
    BallRigidBodyMaterial3D material);

bool ball_rigid_body_init_static_3d(
    BallRigidBody3D* out_body,
    int id,
    BallCollisionShape3D shape,
    BallCollisionVec3 position_m,
    BallCollisionQuat3D orientation,
    BallRigidBodyMaterial3D material);

bool ball_rigid_body_validate_3d(const BallRigidBody3D* body);
bool ball_rigid_body_integrate_orientation_3d(
    BallRigidBody3D* body,
    double dt_s);
BallRigidBody3DValidationFailure ball_rigid_body_validation_failure_3d(
    const BallRigidBody3D* body);
const char* ball_rigid_body_validation_failure_name_3d(
    BallRigidBody3DValidationFailure failure);
bool ball_rigid_body_write_summary_3d(const BallRigidBody3D* body, char* buffer, size_t buffer_size);

#endif
