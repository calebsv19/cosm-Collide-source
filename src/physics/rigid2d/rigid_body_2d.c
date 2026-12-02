#include "physics/rigid2d/rigid_body_2d.h"

#include <math.h>
#include <stdio.h>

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
    if (!isfinite(mass_kg) || mass_kg <= 0.0 || !isfinite(radius_m) || radius_m <= 0.0) {
        return 0.0;
    }
    return 0.5 * mass_kg * radius_m * radius_m;
}

double ball_rigid_body_compute_box_inertia(double mass_kg, double half_width_m, double half_height_m) {
    if (!isfinite(mass_kg) || mass_kg <= 0.0 ||
        !isfinite(half_width_m) || half_width_m <= 0.0 ||
        !isfinite(half_height_m) || half_height_m <= 0.0) {
        return 0.0;
    }
    return (mass_kg * (half_width_m * half_width_m + half_height_m * half_height_m)) / 3.0;
}

double ball_rigid_body_compute_polygon_inertia(
    double mass_kg,
    const BallCollisionVec2* vertices,
    int vertex_count) {
    if (!isfinite(mass_kg) || mass_kg <= 0.0 ||
        vertices == NULL ||
        vertex_count < 3 ||
        vertex_count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
        return 0.0;
    }

    double signed_cross_sum = 0.0;
    double centroid_x_sum = 0.0;
    double centroid_y_sum = 0.0;
    double inertia_sum = 0.0;
    for (int i = 0; i < vertex_count; ++i) {
        const BallCollisionVec2 a = vertices[i];
        const BallCollisionVec2 b = vertices[(i + 1) % vertex_count];
        if (!ball_rigid_body_is_finite_vec2(a) || !ball_rigid_body_is_finite_vec2(b)) {
            return 0.0;
        }

        const double cross = a.x * b.y - b.x * a.y;
        const double term = a.x * a.x + a.y * a.y + a.x * b.x + a.y * b.y + b.x * b.x + b.y * b.y;
        if (!isfinite(cross) || !isfinite(term)) {
            return 0.0;
        }

        signed_cross_sum += cross;
        centroid_x_sum += (a.x + b.x) * cross;
        centroid_y_sum += (a.y + b.y) * cross;
        inertia_sum += cross * term;
    }

    const double signed_area = 0.5 * signed_cross_sum;
    if (!isfinite(signed_area) || fabs(signed_area) <= 1.0e-12 || !isfinite(inertia_sum)) {
        return 0.0;
    }

    const double centroid_x = centroid_x_sum / (3.0 * signed_cross_sum);
    const double centroid_y = centroid_y_sum / (3.0 * signed_cross_sum);
    const double inertia_about_origin = mass_kg * fabs(inertia_sum) / (12.0 * fabs(signed_area));
    const double centroid_shift = mass_kg * (centroid_x * centroid_x + centroid_y * centroid_y);
    const double inertia_about_centroid = inertia_about_origin - centroid_shift;
    if (!isfinite(inertia_about_centroid) || inertia_about_centroid <= 0.0) {
        return 0.0;
    }
    return inertia_about_centroid;
}

double ball_rigid_body_compute_shape_inertia(double mass_kg, const BallCollisionShape2D* shape) {
    if (!ball_collision_shape_validate(shape)) {
        return 0.0;
    }

    switch (shape->kind) {
        case BALL_COLLISION_SHAPE_CIRCLE:
            return ball_rigid_body_compute_circle_inertia(mass_kg, shape->data.circle.radius_m);
        case BALL_COLLISION_SHAPE_BOX:
            return ball_rigid_body_compute_box_inertia(
                mass_kg,
                shape->data.box.half_width_m,
                shape->data.box.half_height_m);
        case BALL_COLLISION_SHAPE_CONVEX_POLYGON:
            return ball_rigid_body_compute_polygon_inertia(
                mass_kg,
                shape->data.polygon.vertices,
                shape->data.polygon.vertex_count);
        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return 0.0;
    }
}

bool ball_rigid_body_init_dynamic(
    BallRigidBody2D* out_body,
    int id,
    BallCollisionShape2D shape,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double mass_kg,
    BallRigidBodyMaterial2D material) {
    return ball_rigid_body_init_dynamic_shape(out_body, id, &shape, position_m, velocity_mps, mass_kg, material);
}

bool ball_rigid_body_init_dynamic_shape(
    BallRigidBody2D* out_body,
    int id,
    const BallCollisionShape2D* shape,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps,
    double mass_kg,
    BallRigidBodyMaterial2D material) {
    if (out_body == NULL ||
        !ball_collision_shape_validate(shape) ||
        !ball_rigid_body_is_finite_vec2(position_m) ||
        !ball_rigid_body_is_finite_vec2(velocity_mps) ||
        !ball_rigid_body_material_validate(material)) {
        return false;
    }

    const double inertia = ball_rigid_body_compute_shape_inertia(mass_kg, shape);
    if (!isfinite(mass_kg) || mass_kg <= 0.0 || !isfinite(inertia) || inertia <= 0.0) {
        return false;
    }

    BallRigidBody2D body = {0};
    body.id = id;
    body.shape = *shape;
    body.position_m = position_m;
    body.velocity_mps = velocity_mps;
    body.angle_rad = 0.0;
    body.angular_velocity_radps = 0.0;
    body.mass_kg = mass_kg;
    body.inverse_mass = 1.0 / mass_kg;
    body.inertia_kg_m2 = inertia;
    body.inverse_inertia = 1.0 / inertia;
    body.material = material;
    body.is_static = false;
    body.lock_rotation = false;

    *out_body = body;
    return true;
}

bool ball_rigid_body_init_static(
    BallRigidBody2D* out_body,
    int id,
    BallCollisionShape2D shape,
    BallCollisionVec2 position_m,
    double angle_rad,
    BallRigidBodyMaterial2D material) {
    if (out_body == NULL ||
        !ball_collision_shape_validate(&shape) ||
        !ball_rigid_body_is_finite_vec2(position_m) ||
        !isfinite(angle_rad) ||
        !ball_rigid_body_material_validate(material)) {
        return false;
    }

    BallRigidBody2D body = {0};
    body.id = id;
    body.shape = shape;
    body.position_m = position_m;
    body.velocity_mps = ball_collision_vec2(0.0, 0.0);
    body.angle_rad = angle_rad;
    body.angular_velocity_radps = 0.0;
    body.mass_kg = 0.0;
    body.inverse_mass = 0.0;
    body.inertia_kg_m2 = 0.0;
    body.inverse_inertia = 0.0;
    body.material = material;
    body.is_static = true;
    body.lock_rotation = true;

    *out_body = body;
    return true;
}

bool ball_rigid_body_set_mass(BallRigidBody2D* body, double mass_kg) {
    if (body == NULL || body->is_static || !ball_collision_shape_validate(&body->shape)) {
        return false;
    }

    const double inertia = ball_rigid_body_compute_shape_inertia(mass_kg, &body->shape);
    if (!isfinite(mass_kg) || mass_kg <= 0.0 || !isfinite(inertia) || inertia <= 0.0) {
        return false;
    }

    body->mass_kg = mass_kg;
    body->inverse_mass = 1.0 / mass_kg;
    body->inertia_kg_m2 = inertia;
    body->inverse_inertia = body->lock_rotation ? 0.0 : 1.0 / inertia;
    return true;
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

    if (body->is_static) {
        return body->mass_kg == 0.0 &&
               body->inverse_mass == 0.0 &&
               body->inertia_kg_m2 == 0.0 &&
               body->inverse_inertia == 0.0;
    }

    if (!isfinite(body->mass_kg) || body->mass_kg <= 0.0 ||
        !isfinite(body->inverse_mass) || body->inverse_mass <= 0.0 ||
        !isfinite(body->inertia_kg_m2) || body->inertia_kg_m2 <= 0.0 ||
        !isfinite(body->inverse_inertia) || body->inverse_inertia < 0.0) {
        return false;
    }

    if (body->lock_rotation && body->inverse_inertia != 0.0) {
        return false;
    }
    if (!body->lock_rotation && body->inverse_inertia <= 0.0) {
        return false;
    }

    return true;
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
