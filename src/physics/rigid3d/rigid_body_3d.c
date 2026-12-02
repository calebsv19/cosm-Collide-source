#include "physics/rigid3d/rigid_body_3d.h"

#include <math.h>
#include <stdio.h>

static bool rigid3d_finite(double value) {
    return isfinite(value);
}

static bool rigid3d_vec3_finite(BallCollisionVec3 value) {
    return rigid3d_finite(value.x) && rigid3d_finite(value.y) && rigid3d_finite(value.z);
}

static bool rigid3d_quat_finite(BallCollisionQuat3D value) {
    return rigid3d_finite(value.w) &&
        rigid3d_finite(value.x) &&
        rigid3d_finite(value.y) &&
        rigid3d_finite(value.z);
}

static BallCollisionVec3 rigid3d_inverse_inertia(BallCollisionVec3 inertia) {
    return ball_collision_vec3(
        inertia.x > 0.0 ? 1.0 / inertia.x : 0.0,
        inertia.y > 0.0 ? 1.0 / inertia.y : 0.0,
        inertia.z > 0.0 ? 1.0 / inertia.z : 0.0);
}

static BallCollisionQuat3D rigid3d_quat_mul(
    BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

BallRigidBodyMaterial3D ball_rigid_body_material_3d_default(void) {
    return ball_rigid_body_material_3d(0.2, 0.5);
}

BallRigidBodyMaterial3D ball_rigid_body_material_3d(double restitution, double friction) {
    return (BallRigidBodyMaterial3D){restitution, friction};
}

BallCollisionVec3 ball_rigid_body_compute_sphere_inertia_3d(double mass_kg, double radius_m) {
    if (!(mass_kg > 0.0) || !(radius_m > 0.0)) {
        return ball_collision_vec3(0.0, 0.0, 0.0);
    }
    const double inertia = 0.4 * mass_kg * radius_m * radius_m;
    return ball_collision_vec3(inertia, inertia, inertia);
}

BallCollisionVec3 ball_rigid_body_compute_box_inertia_3d(double mass_kg, BallCollisionVec3 half_extents_m) {
    if (!(mass_kg > 0.0) ||
        !(half_extents_m.x > 0.0) ||
        !(half_extents_m.y > 0.0) ||
        !(half_extents_m.z > 0.0)) {
        return ball_collision_vec3(0.0, 0.0, 0.0);
    }
    return ball_collision_vec3(
        (mass_kg / 3.0) * (half_extents_m.y * half_extents_m.y + half_extents_m.z * half_extents_m.z),
        (mass_kg / 3.0) * (half_extents_m.x * half_extents_m.x + half_extents_m.z * half_extents_m.z),
        (mass_kg / 3.0) * (half_extents_m.x * half_extents_m.x + half_extents_m.y * half_extents_m.y));
}

BallCollisionVec3 ball_rigid_body_compute_shape_inertia_3d(double mass_kg, const BallCollisionShape3D* shape) {
    if (!ball_collision_shape_3d_validate(shape) || !(mass_kg > 0.0)) {
        return ball_collision_vec3(0.0, 0.0, 0.0);
    }
    if (shape->kind == BALL_COLLISION_SHAPE_3D_SPHERE) {
        return ball_rigid_body_compute_sphere_inertia_3d(mass_kg, shape->data.sphere.radius_m);
    }
    if (shape->kind == BALL_COLLISION_SHAPE_3D_BOX) {
        return ball_rigid_body_compute_box_inertia_3d(mass_kg, shape->data.box.half_extents_m);
    }
    return ball_collision_vec3(0.0, 0.0, 0.0);
}

bool ball_rigid_body_init_dynamic_3d(
    BallRigidBody3D* out_body,
    int id,
    BallCollisionShape3D shape,
    BallCollisionVec3 position_m,
    BallCollisionVec3 velocity_mps,
    double mass_kg,
    BallRigidBodyMaterial3D material) {
    if (out_body == NULL ||
        !ball_collision_shape_3d_validate(&shape) ||
        shape.kind == BALL_COLLISION_SHAPE_3D_PLANE ||
        !rigid3d_vec3_finite(position_m) ||
        !rigid3d_vec3_finite(velocity_mps) ||
        !(mass_kg > 0.0)) {
        return false;
    }
    const BallCollisionVec3 inertia = ball_rigid_body_compute_shape_inertia_3d(mass_kg, &shape);
    if (!(inertia.x > 0.0) || !(inertia.y > 0.0) || !(inertia.z > 0.0)) {
        return false;
    }
    *out_body = (BallRigidBody3D){
        .id = id,
        .shape = shape,
        .position_m = position_m,
        .orientation = ball_collision_quat3d_identity(),
        .velocity_mps = velocity_mps,
        .angular_velocity_radps = ball_collision_vec3(0.0, 0.0, 0.0),
        .mass_kg = mass_kg,
        .inverse_mass = 1.0 / mass_kg,
        .inertia_kg_m2 = inertia,
        .inverse_inertia = rigid3d_inverse_inertia(inertia),
        .material = material,
        .is_static = false,
    };
    return ball_rigid_body_validate_3d(out_body);
}

bool ball_rigid_body_init_static_3d(
    BallRigidBody3D* out_body,
    int id,
    BallCollisionShape3D shape,
    BallCollisionVec3 position_m,
    BallCollisionQuat3D orientation,
    BallRigidBodyMaterial3D material) {
    if (out_body == NULL ||
        !ball_collision_shape_3d_validate(&shape) ||
        !rigid3d_vec3_finite(position_m) ||
        !rigid3d_quat_finite(orientation)) {
        return false;
    }
    *out_body = (BallRigidBody3D){
        .id = id,
        .shape = shape,
        .position_m = position_m,
        .orientation = orientation,
        .velocity_mps = ball_collision_vec3(0.0, 0.0, 0.0),
        .angular_velocity_radps = ball_collision_vec3(0.0, 0.0, 0.0),
        .mass_kg = 0.0,
        .inverse_mass = 0.0,
        .inertia_kg_m2 = ball_collision_vec3(0.0, 0.0, 0.0),
        .inverse_inertia = ball_collision_vec3(0.0, 0.0, 0.0),
        .material = material,
        .is_static = true,
    };
    return ball_rigid_body_validate_3d(out_body);
}

BallRigidBody3DValidationFailure ball_rigid_body_validation_failure_3d(
    const BallRigidBody3D* body) {
    if (body == NULL) return BALL_RIGID_BODY_3D_VALIDATION_NULL;
    if (!ball_collision_shape_3d_validate(&body->shape))
        return BALL_RIGID_BODY_3D_VALIDATION_SHAPE;
    if (!rigid3d_vec3_finite(body->position_m))
        return BALL_RIGID_BODY_3D_VALIDATION_POSITION;
    if (!rigid3d_quat_finite(body->orientation))
        return BALL_RIGID_BODY_3D_VALIDATION_ORIENTATION;
    if (!rigid3d_vec3_finite(body->velocity_mps))
        return BALL_RIGID_BODY_3D_VALIDATION_VELOCITY;
    if (!rigid3d_vec3_finite(body->angular_velocity_radps))
        return BALL_RIGID_BODY_3D_VALIDATION_ANGULAR_VELOCITY;
    if (!rigid3d_finite(body->material.restitution) ||
        !rigid3d_finite(body->material.friction) ||
        body->material.restitution < 0.0 ||
        body->material.friction < 0.0)
        return BALL_RIGID_BODY_3D_VALIDATION_MATERIAL;
    if (body->is_static) {
        if (body->mass_kg != 0.0) return BALL_RIGID_BODY_3D_VALIDATION_STATIC_MASS;
        if (body->inverse_mass != 0.0)
            return BALL_RIGID_BODY_3D_VALIDATION_STATIC_INVERSE_MASS;
        if (body->inverse_inertia.x != 0.0 || body->inverse_inertia.y != 0.0 ||
            body->inverse_inertia.z != 0.0)
            return BALL_RIGID_BODY_3D_VALIDATION_STATIC_INVERSE_INERTIA;
        return BALL_RIGID_BODY_3D_VALIDATION_NONE;
    }
    if (!(body->mass_kg > 0.0)) return BALL_RIGID_BODY_3D_VALIDATION_DYNAMIC_MASS;
    if (!(body->inverse_mass > 0.0))
        return BALL_RIGID_BODY_3D_VALIDATION_DYNAMIC_INVERSE_MASS;
    if (!(body->inertia_kg_m2.x > 0.0) || !(body->inertia_kg_m2.y > 0.0) ||
        !(body->inertia_kg_m2.z > 0.0))
        return BALL_RIGID_BODY_3D_VALIDATION_DYNAMIC_INERTIA;
    if (!(body->inverse_inertia.x > 0.0) || !(body->inverse_inertia.y > 0.0) ||
        !(body->inverse_inertia.z > 0.0))
        return BALL_RIGID_BODY_3D_VALIDATION_DYNAMIC_INVERSE_INERTIA;
    return BALL_RIGID_BODY_3D_VALIDATION_NONE;
}

const char* ball_rigid_body_validation_failure_name_3d(
    BallRigidBody3DValidationFailure failure) {
    switch (failure) {
        case BALL_RIGID_BODY_3D_VALIDATION_NONE: return "none";
        case BALL_RIGID_BODY_3D_VALIDATION_NULL: return "null";
        case BALL_RIGID_BODY_3D_VALIDATION_SHAPE: return "shape";
        case BALL_RIGID_BODY_3D_VALIDATION_POSITION: return "position";
        case BALL_RIGID_BODY_3D_VALIDATION_ORIENTATION: return "orientation";
        case BALL_RIGID_BODY_3D_VALIDATION_VELOCITY: return "velocity";
        case BALL_RIGID_BODY_3D_VALIDATION_ANGULAR_VELOCITY: return "angular_velocity";
        case BALL_RIGID_BODY_3D_VALIDATION_MATERIAL: return "material";
        case BALL_RIGID_BODY_3D_VALIDATION_STATIC_MASS: return "static_mass";
        case BALL_RIGID_BODY_3D_VALIDATION_STATIC_INVERSE_MASS: return "static_inverse_mass";
        case BALL_RIGID_BODY_3D_VALIDATION_STATIC_INVERSE_INERTIA:
            return "static_inverse_inertia";
        case BALL_RIGID_BODY_3D_VALIDATION_DYNAMIC_MASS: return "dynamic_mass";
        case BALL_RIGID_BODY_3D_VALIDATION_DYNAMIC_INVERSE_MASS:
            return "dynamic_inverse_mass";
        case BALL_RIGID_BODY_3D_VALIDATION_DYNAMIC_INERTIA: return "dynamic_inertia";
        case BALL_RIGID_BODY_3D_VALIDATION_DYNAMIC_INVERSE_INERTIA:
            return "dynamic_inverse_inertia";
    }
    return "unknown";
}

bool ball_rigid_body_validate_3d(const BallRigidBody3D* body) {
    return ball_rigid_body_validation_failure_3d(body) ==
        BALL_RIGID_BODY_3D_VALIDATION_NONE;
}

bool ball_rigid_body_integrate_orientation_3d(
    BallRigidBody3D* body, double dt_s) {
    if (!ball_rigid_body_validate_3d(body) || !isfinite(dt_s) || dt_s < 0.0)
        return false;
    if (body->is_static || dt_s == 0.0) return true;
    const double speed = sqrt(
        body->angular_velocity_radps.x * body->angular_velocity_radps.x +
        body->angular_velocity_radps.y * body->angular_velocity_radps.y +
        body->angular_velocity_radps.z * body->angular_velocity_radps.z);
    if (!(speed > 0.0)) return true;
    const double half_angle = 0.5 * speed * dt_s;
    const double scale = sin(half_angle) / speed;
    const BallCollisionQuat3D delta = {
        cos(half_angle),
        body->angular_velocity_radps.x * scale,
        body->angular_velocity_radps.y * scale,
        body->angular_velocity_radps.z * scale};
    const BallCollisionQuat3D q = rigid3d_quat_mul(delta, body->orientation);
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (!(length > 0.0) || !isfinite(length)) return false;
    body->orientation = (BallCollisionQuat3D){
        q.w/length, q.x/length, q.y/length, q.z/length};
    return ball_rigid_body_validate_3d(body);
}

bool ball_rigid_body_write_summary_3d(const BallRigidBody3D* body, char* buffer, size_t buffer_size) {
    if (!ball_rigid_body_validate_3d(body) || buffer == NULL || buffer_size == 0) {
        return false;
    }
    const int written = snprintf(
        buffer,
        buffer_size,
        "rigid3d_body id=%d shape=%s static=%d pos=(%.3f,%.3f,%.3f)m vel=(%.3f,%.3f,%.3f)mps angular=(%.3f,%.3f,%.3f)radps mass=%.3fkg inv_mass=%.3f inertia=(%.3f,%.3f,%.3f)kg_m2 inv_inertia=(%.3f,%.3f,%.3f)",
        body->id,
        ball_collision_shape_kind_3d_name(body->shape.kind),
        body->is_static ? 1 : 0,
        body->position_m.x,
        body->position_m.y,
        body->position_m.z,
        body->velocity_mps.x,
        body->velocity_mps.y,
        body->velocity_mps.z,
        body->angular_velocity_radps.x,
        body->angular_velocity_radps.y,
        body->angular_velocity_radps.z,
        body->mass_kg,
        body->inverse_mass,
        body->inertia_kg_m2.x,
        body->inertia_kg_m2.y,
        body->inertia_kg_m2.z,
        body->inverse_inertia.x,
        body->inverse_inertia.y,
        body->inverse_inertia.z);
    return written >= 0 && (size_t)written < buffer_size;
}
