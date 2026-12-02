#include "physics/bridge2d/wall_response_bridge_2d.h"

#include <math.h>
#include <stdio.h>

static bool ball_wall_response_bridge_room_validate(double room_width_m, double room_height_m) {
    return isfinite(room_width_m) &&
           room_width_m > 0.0 &&
           isfinite(room_height_m) &&
           room_height_m > 0.0;
}

static bool ball_wall_response_bridge_material_validate(double restitution, double wall_tangent_damping) {
    return isfinite(restitution) &&
           restitution >= 0.0 &&
           isfinite(wall_tangent_damping) &&
           wall_tangent_damping >= 0.0 &&
           wall_tangent_damping <= 1.0;
}

static bool ball_wall_response_bridge_wall_shape(
    int wall_index,
    double room_width_m,
    double room_height_m,
    BallCollisionShape2D* out_shape,
    BallCollisionVec2* out_position_m) {
    if (out_shape == NULL ||
        out_position_m == NULL ||
        !ball_wall_response_bridge_room_validate(room_width_m, room_height_m)) {
        return false;
    }

    const double wall_half_thickness_m = 0.01;
    switch (wall_index) {
        case BALL_ROOM_WALL_LEFT:
            *out_shape = ball_collision_shape_box(wall_half_thickness_m, room_height_m * 0.5);
            *out_position_m = ball_collision_vec2(0.0, room_height_m * 0.5);
            return true;
        case BALL_ROOM_WALL_RIGHT:
            *out_shape = ball_collision_shape_box(wall_half_thickness_m, room_height_m * 0.5);
            *out_position_m = ball_collision_vec2(room_width_m, room_height_m * 0.5);
            return true;
        case BALL_ROOM_WALL_FLOOR:
            *out_shape = ball_collision_shape_box(room_width_m * 0.5, wall_half_thickness_m);
            *out_position_m = ball_collision_vec2(room_width_m * 0.5, 0.0);
            return true;
        case BALL_ROOM_WALL_CEILING:
            *out_shape = ball_collision_shape_box(room_width_m * 0.5, wall_half_thickness_m);
            *out_position_m = ball_collision_vec2(room_width_m * 0.5, room_height_m);
            return true;
        default:
            return false;
    }
}

bool ball_wall_response_bridge_prepare(
    BallWallResponseBridge2D* out_bridge,
    const BallState* ball,
    int ball_body_id,
    int wall_index,
    double room_width_m,
    double room_height_m,
    double restitution,
    double wall_tangent_damping) {
    if (out_bridge == NULL ||
        ball == NULL ||
        ball_body_id < 0 ||
        wall_index < 0 ||
        wall_index >= BALL_ROOM_WALL_COUNT ||
        !ball_wall_response_bridge_room_validate(room_width_m, room_height_m) ||
        !ball_wall_response_bridge_material_validate(restitution, wall_tangent_damping) ||
        !isfinite(ball->position_x_m) ||
        !isfinite(ball->position_y_m) ||
        !isfinite(ball->velocity_x_mps) ||
        !isfinite(ball->velocity_y_mps) ||
        !isfinite(ball->radius_m) ||
        ball->radius_m <= 0.0 ||
        !isfinite(ball->mass_kg) ||
        ball->mass_kg <= 0.0) {
        return false;
    }

    BallContactManifold2D manifolds[BALL_ROOM_WALL_COUNT];
    const int contact_count = ball_contact_circle_room_walls(
        ball_body_id,
        BALL_WALL_RESPONSE_BRIDGE_WALL_BODY_ID_BASE,
        ball_collision_vec2(ball->position_x_m, ball->position_y_m),
        ball->radius_m,
        room_width_m,
        room_height_m,
        manifolds,
        BALL_ROOM_WALL_COUNT);
    if (contact_count < 0) {
        return false;
    }

    BallContactManifold2D selected_manifold = ball_contact_manifold_zero();
    bool found_contact = false;
    for (int i = 0; i < contact_count; ++i) {
        if (manifolds[i].body_b_id == BALL_WALL_RESPONSE_BRIDGE_WALL_BODY_ID_BASE + wall_index) {
            selected_manifold = manifolds[i];
            found_contact = true;
            break;
        }
    }
    if (!found_contact) {
        return false;
    }

    const BallRigidBodyMaterial2D material =
        ball_rigid_body_material(restitution, 1.0 - wall_tangent_damping);
    BallRigidBody2D circle_body;
    if (!ball_rigid_body_init_dynamic(
            &circle_body,
            ball_body_id,
            ball_collision_shape_circle(ball->radius_m),
            ball_collision_vec2(ball->position_x_m, ball->position_y_m),
            ball_collision_vec2(ball->velocity_x_mps, ball->velocity_y_mps),
            ball->mass_kg,
            material)) {
        return false;
    }

    BallCollisionShape2D wall_shape = {0};
    BallCollisionVec2 wall_position_m = ball_collision_vec2(0.0, 0.0);
    if (!ball_wall_response_bridge_wall_shape(
            wall_index,
            room_width_m,
            room_height_m,
            &wall_shape,
            &wall_position_m)) {
        return false;
    }

    BallRigidBody2D wall_body;
    if (!ball_rigid_body_init_static(
            &wall_body,
            BALL_WALL_RESPONSE_BRIDGE_WALL_BODY_ID_BASE + wall_index,
            wall_shape,
            wall_position_m,
            0.0,
            material)) {
        return false;
    }

    BallRigidSolverConfig2D solver_config = ball_rigid_solver_config_default();
    solver_config.restitution = restitution;
    solver_config.enable_friction = false;
    solver_config.friction_coefficient = 0.0;

    BallWallResponseBridge2D bridge = {0};
    bridge.wall_index = wall_index;
    bridge.manifold = selected_manifold;
    bridge.circle_body = circle_body;
    bridge.wall_body = wall_body;
    bridge.solver_config = solver_config;

    *out_bridge = bridge;
    return true;
}

bool ball_wall_response_bridge_write_summary(
    const BallWallResponseBridge2D* bridge,
    char* buffer,
    size_t buffer_size) {
    if (bridge == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        bridge->wall_index < 0 ||
        bridge->wall_index >= BALL_ROOM_WALL_COUNT ||
        !ball_contact_manifold_validate(&bridge->manifold) ||
        !ball_rigid_body_validate(&bridge->circle_body) ||
        !ball_rigid_body_validate(&bridge->wall_body) ||
        !isfinite(bridge->solver_config.restitution) ||
        !isfinite(bridge->solver_config.positional_correction_percent) ||
        !isfinite(bridge->solver_config.positional_slop_m)) {
        return false;
    }

    const int written = snprintf(
        buffer,
        buffer_size,
        "wall_bridge wall=%d circle_body=%d wall_body=%d circle_pos=(%.3f,%.3f)m circle_vel=(%.3f,%.3f)m/s normal=(%.3f,%.3f) penetration=%.3fm contact=(%.3f,%.3f)m restitution=%.3f correction_percent=%.3f mutates_runtime=0",
        bridge->wall_index,
        bridge->circle_body.id,
        bridge->wall_body.id,
        bridge->circle_body.position_m.x,
        bridge->circle_body.position_m.y,
        bridge->circle_body.velocity_mps.x,
        bridge->circle_body.velocity_mps.y,
        bridge->manifold.normal_from_a_to_b.x,
        bridge->manifold.normal_from_a_to_b.y,
        bridge->manifold.penetration_depth_m,
        bridge->manifold.contact_points_m[0].x,
        bridge->manifold.contact_points_m[0].y,
        bridge->solver_config.restitution,
        bridge->solver_config.positional_correction_percent);

    return written >= 0 && (size_t)written < buffer_size;
}
