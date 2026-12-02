#include "physics/rigid2d/rigid_body_2d.h"

#include <math.h>
#include <stdio.h>

#include "physics/rigid2d/rigid_core_adapter_2d.h"

static bool ball_rigid_body_is_finite_vec2(BallCollisionVec2 value) {
    return isfinite(value.x) && isfinite(value.y);
}

static bool ball_rigid_body_material_validate(BallRigidBodyMaterial2D material) {
    return isfinite(material.restitution) &&
           material.restitution >= 0.0 &&
           isfinite(material.friction) &&
           material.friction >= 0.0;
}

static const char* ball_rigid_body_type_name(const BallRigidBody2D* body) {
    return body->is_static ? "static" : "dynamic";
}

BallRigidBodyMaterial2D ball_rigid_body_material_default(void) {
    return ball_rigid_body_material(0.8, 0.5);
}

BallRigidBodyMaterial2D ball_rigid_body_material(double restitution, double friction) {
    BallRigidBodyMaterial2D material = {restitution, friction};
    return material;
}

double ball_rigid_body_compute_circle_inertia(double mass_kg, double radius_m) {
    return ball_rigid_core_adapter_compute_circle_inertia(mass_kg, radius_m);
}

double ball_rigid_body_compute_box_inertia(double mass_kg, double half_width_m, double half_height_m) {
    return ball_rigid_core_adapter_compute_box_inertia(mass_kg, half_width_m, half_height_m);
}

double ball_rigid_body_compute_polygon_inertia(
    double mass_kg,
    const BallCollisionVec2* vertices,
    int vertex_count) {
    return ball_rigid_core_adapter_compute_polygon_inertia(mass_kg, vertices, vertex_count);
}

double ball_rigid_body_compute_shape_inertia(double mass_kg, const BallCollisionShape2D* shape) {
    return ball_rigid_core_adapter_compute_shape_inertia(mass_kg, shape);
}

bool ball_rigid_body_init_dynamic(
    BallRigidBody2D* out_body,
    int id,
    BallCollisionShape2D shape,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double mass_kg,
    BallRigidBodyMaterial2D material) {
    return ball_rigid_core_adapter_body_init_dynamic(out_body, id, shape, position_m, velocity_mps, mass_kg, material);
}

bool ball_rigid_body_init_dynamic_shape(
    BallRigidBody2D* out_body,
    int id,
    const BallCollisionShape2D* shape,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double mass_kg,
    BallRigidBodyMaterial2D material) {
    if (shape == NULL) {
        return false;
    }
    return ball_rigid_core_adapter_body_init_dynamic(
        out_body,
        id,
        *shape,
        position_m,
        velocity_mps,
        mass_kg,
        material);
}

bool ball_rigid_body_init_static(
    BallRigidBody2D* out_body,
    int id,
    BallCollisionShape2D shape,
    BallCollisionVec2 position_m,
    double angle_rad,
    BallRigidBodyMaterial2D material) {
    return ball_rigid_core_adapter_body_init_static(out_body, id, shape, position_m, angle_rad, material);
}

bool ball_rigid_body_set_mass(BallRigidBody2D* body, double mass_kg) {
    return ball_rigid_core_adapter_body_set_mass(body, mass_kg);
}

bool ball_rigid_body_validate(const BallRigidBody2D* body) {
    if (body == NULL ||
        !ball_collision_shape_validate(&body->shape) ||
        !ball_rigid_body_is_finite_vec2(body->position_m) ||
        !ball_rigid_body_is_finite_vec2(body->velocity_mps) ||
        !isfinite(body->angle_rad) ||
        !isfinite(body->angular_velocity_radps) ||
        !ball_rigid_body_material_validate(body->material)) {
        return false;
    }

    CoreRigid2DBody core_body = {0};
    return ball_rigid_core_adapter_body_to_core(body, &core_body) &&
           core_rigid2d_body_validate(&core_body);
}

bool ball_rigid_body_write_summary(const BallRigidBody2D* body, char* buffer, size_t buffer_size) {
    if (!ball_rigid_body_validate(body) || buffer == NULL || buffer_size == 0) {
        return false;
    }

    const int written = snprintf(
        buffer,
        buffer_size,
        "body id=%d type=%s shape=%s pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s mass=%.3fkg inv_mass=%.3f inertia=%.3fkg_m2 inv_inertia=%.3f restitution=%.3f friction=%.3f lock_rotation=%d",
        body->id,
        ball_rigid_body_type_name(body),
        ball_collision_shape_kind_name(body->shape.kind),
        body->position_m.x,
        body->position_m.y,
        body->velocity_mps.x,
        body->velocity_mps.y,
        body->angle_rad,
        body->angular_velocity_radps,
        body->mass_kg,
        body->inverse_mass,
        body->inertia_kg_m2,
        body->inverse_inertia,
        body->material.restitution,
        body->material.friction,
        body->lock_rotation ? 1 : 0);

    return written >= 0 && (size_t)written < buffer_size;
}
