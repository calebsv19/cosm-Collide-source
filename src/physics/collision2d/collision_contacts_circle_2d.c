// SPDX-License-Identifier: Apache-2.0

#include "physics/collision2d/collision_contacts_2d.h"

#include <math.h>
#include <stddef.h>

#ifdef BALL_COLLISION2D_USE_CORE_CIRCLE_DEFAULT
#include "physics/collision2d/collision_core_adapter_2d.h"
#endif

static bool ball_contact_circle_room_inputs_validate(
    int circle_body_id,
    int wall_body_id_base,
    BallCollisionVec2 circle_center_m,
    double circle_radius_m,
    double room_width_m,
    double room_height_m,
    const BallContactManifold2D* out_manifolds,
    int manifold_capacity) {
    return circle_body_id >= 0 &&
           wall_body_id_base >= 0 &&
           isfinite(circle_center_m.x) &&
           isfinite(circle_center_m.y) &&
           isfinite(circle_radius_m) &&
           circle_radius_m > 0.0 &&
           isfinite(room_width_m) &&
           room_width_m > 0.0 &&
           isfinite(room_height_m) &&
           room_height_m > 0.0 &&
           out_manifolds != NULL &&
           manifold_capacity >= BALL_ROOM_WALL_COUNT;
}

static bool ball_contact_circle_circle_inputs_validate(
    int body_a_id,
    int body_b_id,
    BallCollisionVec2 center_a_m,
    double radius_a_m,
    BallCollisionVec2 center_b_m,
    double radius_b_m,
    const BallContactManifold2D* out_manifold) {
    return body_a_id >= 0 &&
           body_b_id >= 0 &&
           body_a_id != body_b_id &&
           isfinite(center_a_m.x) &&
           isfinite(center_a_m.y) &&
           isfinite(center_b_m.x) &&
           isfinite(center_b_m.y) &&
           isfinite(radius_a_m) &&
           radius_a_m > 0.0 &&
           isfinite(radius_b_m) &&
           radius_b_m > 0.0 &&
           out_manifold != NULL;
}

static bool ball_contact_circle_room_append(
    BallContactManifold2D* out_manifolds,
    int* count,
    int circle_body_id,
    int wall_body_id,
    BallCollisionVec2 normal_from_circle_to_wall,
    double penetration_depth_m,
    BallCollisionVec2 contact_point_m) {
    if (out_manifolds == NULL || count == NULL || *count < 0 || *count >= BALL_ROOM_WALL_COUNT) {
        return false;
    }

    if (!ball_contact_manifold_init(
            &out_manifolds[*count],
            circle_body_id,
            wall_body_id,
            BALL_COLLISION_SHAPE_CIRCLE,
            BALL_COLLISION_SHAPE_BOX,
            normal_from_circle_to_wall,
            penetration_depth_m,
            &contact_point_m,
            1)) {
        return false;
    }

    ++(*count);
    return true;
}

int ball_contact_circle_room_walls(
    int circle_body_id,
    int wall_body_id_base,
    BallCollisionVec2 circle_center_m,
    double circle_radius_m,
    double room_width_m,
    double room_height_m,
    BallContactManifold2D* out_manifolds,
    int manifold_capacity) {
    if (!ball_contact_circle_room_inputs_validate(
            circle_body_id,
            wall_body_id_base,
            circle_center_m,
            circle_radius_m,
            room_width_m,
            room_height_m,
            out_manifolds,
            manifold_capacity)) {
        return -1;
    }

    int count = 0;

    const double left_depth = circle_radius_m - circle_center_m.x;
    if (left_depth >= 0.0) {
        if (!ball_contact_circle_room_append(
                out_manifolds,
                &count,
                circle_body_id,
                wall_body_id_base + BALL_ROOM_WALL_LEFT,
                ball_collision_vec2(-1.0, 0.0),
                left_depth,
                ball_collision_vec2(0.0, circle_center_m.y))) {
            return -1;
        }
    }

    const double right_depth = circle_center_m.x + circle_radius_m - room_width_m;
    if (right_depth >= 0.0) {
        if (!ball_contact_circle_room_append(
                out_manifolds,
                &count,
                circle_body_id,
                wall_body_id_base + BALL_ROOM_WALL_RIGHT,
                ball_collision_vec2(1.0, 0.0),
                right_depth,
                ball_collision_vec2(room_width_m, circle_center_m.y))) {
            return -1;
        }
    }

    const double floor_depth = circle_radius_m - circle_center_m.y;
    if (floor_depth >= 0.0) {
        if (!ball_contact_circle_room_append(
                out_manifolds,
                &count,
                circle_body_id,
                wall_body_id_base + BALL_ROOM_WALL_FLOOR,
                ball_collision_vec2(0.0, -1.0),
                floor_depth,
                ball_collision_vec2(circle_center_m.x, 0.0))) {
            return -1;
        }
    }

    const double ceiling_depth = circle_center_m.y + circle_radius_m - room_height_m;
    if (ceiling_depth >= 0.0) {
        if (!ball_contact_circle_room_append(
                out_manifolds,
                &count,
                circle_body_id,
                wall_body_id_base + BALL_ROOM_WALL_CEILING,
                ball_collision_vec2(0.0, 1.0),
                ceiling_depth,
                ball_collision_vec2(circle_center_m.x, room_height_m))) {
            return -1;
        }
    }

    return count;
}

int ball_contact_circle_circle(
    int body_a_id,
    int body_b_id,
    BallCollisionVec2 center_a_m,
    double radius_a_m,
    BallCollisionVec2 center_b_m,
    double radius_b_m,
    BallContactManifold2D* out_manifold) {
    if (!ball_contact_circle_circle_inputs_validate(
            body_a_id,
            body_b_id,
            center_a_m,
            radius_a_m,
            center_b_m,
            radius_b_m,
            out_manifold)) {
        return -1;
    }

#ifdef BALL_COLLISION2D_USE_CORE_CIRCLE_DEFAULT
    return ball_collision_core_adapter_contact_circle_circle(
        body_a_id,
        body_b_id,
        center_a_m,
        radius_a_m,
        center_b_m,
        radius_b_m,
        out_manifold);
#else
    const double delta_x = center_b_m.x - center_a_m.x;
    const double delta_y = center_b_m.y - center_a_m.y;
    const double distance_sq = delta_x * delta_x + delta_y * delta_y;
    const double combined_radius_m = radius_a_m + radius_b_m;
    const double combined_radius_sq = combined_radius_m * combined_radius_m;

    if (distance_sq > combined_radius_sq || distance_sq <= 0.0) {
        return 0;
    }

    const double distance_m = sqrt(distance_sq);
    const BallCollisionVec2 normal_from_a_to_b = ball_collision_vec2(
        delta_x / distance_m,
        delta_y / distance_m);
    const double penetration_depth_m = combined_radius_m - distance_m;
    const BallCollisionVec2 surface_a_m = ball_collision_vec2(
        center_a_m.x + normal_from_a_to_b.x * radius_a_m,
        center_a_m.y + normal_from_a_to_b.y * radius_a_m);
    const BallCollisionVec2 surface_b_m = ball_collision_vec2(
        center_b_m.x - normal_from_a_to_b.x * radius_b_m,
        center_b_m.y - normal_from_a_to_b.y * radius_b_m);
    const BallCollisionVec2 contact_point_m = ball_collision_vec2(
        (surface_a_m.x + surface_b_m.x) * 0.5,
        (surface_a_m.y + surface_b_m.y) * 0.5);

    if (!ball_contact_manifold_init(
            out_manifold,
            body_a_id,
            body_b_id,
            BALL_COLLISION_SHAPE_CIRCLE,
            BALL_COLLISION_SHAPE_CIRCLE,
            normal_from_a_to_b,
            penetration_depth_m,
            &contact_point_m,
            1)) {
        return -1;
    }

    return 1;
#endif
}
