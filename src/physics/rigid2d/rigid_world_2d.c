#include "physics/rigid2d/rigid_world_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "app/ball_bounce_sim_types.h"

static int ball_rigid_world_resolved_capacity(int requested_capacity) {
    if (requested_capacity <= 0) {
        return BALL_RIGID_WORLD_MAX_BODIES;
    }
    if (requested_capacity > BALL_RIGID_WORLD_MAX_BODIES) {
        return 0;
    }
    return requested_capacity;
}

static bool ball_rigid_world_append(char* buffer, size_t buffer_size, size_t* offset, const char* text) {
    if (buffer == NULL || offset == NULL || *offset >= buffer_size) {
        return false;
    }

    const int written = snprintf(buffer + *offset, buffer_size - *offset, "%s", text);
    if (written < 0 || (size_t)written >= buffer_size - *offset) {
        return false;
    }

    *offset += (size_t)written;
    return true;
}

static bool ball_rigid_world_append_diagnostic_box_fixture(BallRigidWorld2D* world, const struct WorldState* source) {
    if (world == NULL ||
        source == NULL ||
        world->body_count >= world->body_capacity ||
        !isfinite(source->room_width_m) ||
        !isfinite(source->room_height_m) ||
        source->room_width_m <= 0.0 ||
        source->room_height_m <= 0.0) {
        return false;
    }

    const double half_width_m = 0.45;
    const double half_height_m = 0.25;
    const double mass_kg = 0.80;
    const BallCollisionShape2D shape = ball_collision_shape_box(half_width_m, half_height_m);
    const double inertia = ball_rigid_body_compute_box_inertia(mass_kg, half_width_m, half_height_m);
    if (!ball_collision_shape_validate(&shape) || inertia <= 0.0) {
        return false;
    }

    BallRigidBody2D body = {0};
    body.id = source->ball_count;
    body.shape = shape;
    body.position_m = ball_collision_vec2(source->room_width_m * 0.5, source->room_height_m * 0.5);
    body.velocity_mps = ball_collision_vec2(0.0, 0.0);
    body.angle_rad = 0.0;
    body.angular_velocity_radps = 0.0;
    body.mass_kg = mass_kg;
    body.inverse_mass = 1.0 / mass_kg;
    body.inertia_kg_m2 = inertia;
    body.inverse_inertia = 1.0 / inertia;
    body.material = ball_rigid_body_material(source->restitution, 1.0 - source->pair_tangent_damping);
    body.is_static = false;
    body.lock_rotation = false;

    if (!ball_rigid_body_validate(&body)) {
        return false;
    }

    world->bodies[world->body_count] = body;
    ++world->body_count;
    return true;
}

bool ball_rigid_world_init(BallRigidWorld2D* world, int body_capacity) {
    if (world == NULL) {
        return false;
    }

    const int resolved_capacity = ball_rigid_world_resolved_capacity(body_capacity);
    if (resolved_capacity <= 0) {
        return false;
    }

    memset(world, 0, sizeof(*world));
    world->body_capacity = resolved_capacity;
    return true;
}

void ball_rigid_world_clear(BallRigidWorld2D* world) {
    if (world == NULL) {
        return;
    }

    const int capacity = world->body_capacity;
    memset(world->bodies, 0, sizeof(world->bodies));
    world->body_count = 0;
    world->body_capacity = capacity;
}

void ball_rigid_world_free(BallRigidWorld2D* world) {
    if (world == NULL) {
        return;
    }
    memset(world, 0, sizeof(*world));
}

bool ball_rigid_world_add_body(BallRigidWorld2D* world, const BallRigidBody2D* body) {
    if (world == NULL ||
        body == NULL ||
        !ball_rigid_body_validate(body) ||
        world->body_capacity <= 0 ||
        world->body_capacity > BALL_RIGID_WORLD_MAX_BODIES ||
        world->body_count < 0 ||
        world->body_count >= world->body_capacity) {
        return false;
    }

    world->bodies[world->body_count] = *body;
    ++world->body_count;
    return true;
}

bool ball_rigid_world_load_from_world_state(BallRigidWorld2D* world, const struct WorldState* source) {
    if (world == NULL ||
        source == NULL ||
        source->ball_count < 0 ||
        source->ball_count > MAX_BALLS ||
        source->ball_count + 1 > world->body_capacity) {
        return false;
    }

    ball_rigid_world_clear(world);

    const BallRigidBodyMaterial2D material =
        ball_rigid_body_material(source->restitution, 1.0 - source->pair_tangent_damping);

    for (int i = 0; i < source->ball_count; ++i) {
        const BallState* ball = &source->balls[i];
        BallRigidBody2D body = {0};
        const BallCollisionShape2D shape = ball_collision_shape_circle(ball->radius_m);
        const double inertia = ball_rigid_body_compute_circle_inertia(ball->mass_kg, ball->radius_m);
        if (!ball_collision_shape_validate(&shape) ||
            ball->mass_kg <= 0.0 ||
            inertia <= 0.0 ||
            world->body_count >= world->body_capacity) {
            ball_rigid_world_clear(world);
            return false;
        }
        body.id = i;
        body.shape = shape;
        body.position_m = ball_collision_vec2(ball->position_x_m, ball->position_y_m);
        body.velocity_mps = ball_collision_vec2(ball->velocity_x_mps, ball->velocity_y_mps);
        body.angle_rad = 0.0;
        body.angular_velocity_radps = 0.0;
        body.mass_kg = ball->mass_kg;
        body.inverse_mass = 1.0 / ball->mass_kg;
        body.inertia_kg_m2 = inertia;
        body.inverse_inertia = 1.0 / inertia;
        body.material = material;
        body.is_static = false;
        body.lock_rotation = false;
        world->bodies[world->body_count] = body;
        ++world->body_count;
    }

    if (!ball_rigid_world_append_diagnostic_box_fixture(world, source)) {
        ball_rigid_world_clear(world);
        return false;
    }

    return true;
}

bool ball_rigid_world_validate(const BallRigidWorld2D* world) {
    if (world == NULL ||
        world->body_capacity <= 0 ||
        world->body_capacity > BALL_RIGID_WORLD_MAX_BODIES ||
        world->body_count < 0 ||
        world->body_count > world->body_capacity) {
        return false;
    }

    for (int i = 0; i < world->body_count; ++i) {
        if (!ball_rigid_body_validate(&world->bodies[i])) {
            return false;
        }
    }

    return true;
}

bool ball_rigid_world_write_summary(const BallRigidWorld2D* world, char* buffer, size_t buffer_size) {
    if (!ball_rigid_world_validate(world) || buffer == NULL || buffer_size == 0) {
        return false;
    }

    size_t offset = 0;
    int written = snprintf(
        buffer,
        buffer_size,
        "rigid_world bodies=%d capacity=%d",
        world->body_count,
        world->body_capacity);
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }
    offset = (size_t)written;

    for (int i = 0; i < world->body_count; ++i) {
        char body_summary[512];
        if (!ball_rigid_body_write_summary(&world->bodies[i], body_summary, sizeof(body_summary))) {
            return false;
        }
        if (!ball_rigid_world_append(buffer, buffer_size, &offset, "\n")) {
            return false;
        }
        if (!ball_rigid_world_append(buffer, buffer_size, &offset, body_summary)) {
            return false;
        }
    }

    return true;
}
