#include "physics/collision2d/collision_contacts_2d.h"

#include <math.h>
#include <stddef.h>

#if defined(BALL_COLLISION2D_USE_CORE_BOX_DEFAULT) || \
    defined(BALL_COLLISION2D_USE_CORE_POLYGON_DEFAULT)
#include "physics/collision2d/collision_core_adapter_2d.h"
#endif
#include "physics/collision2d/collision_geometry_2d.h"

static bool ball_contact_box_floor_inputs_validate(
    int box_body_id,
    int floor_body_id,
    BallCollisionVec2 box_center_m,
    double box_half_width_m,
    double box_half_height_m,
    double floor_y_m,
    const BallContactManifold2D* out_manifold) {
    return box_body_id >= 0 &&
           floor_body_id >= 0 &&
           box_body_id != floor_body_id &&
           isfinite(box_center_m.x) &&
           isfinite(box_center_m.y) &&
           isfinite(box_half_width_m) &&
           box_half_width_m > 0.0 &&
           isfinite(box_half_height_m) &&
           box_half_height_m > 0.0 &&
           isfinite(floor_y_m) &&
           out_manifold != NULL;
}

static bool ball_contact_box_box_inputs_validate(
    int body_a_id,
    int body_b_id,
    BallCollisionVec2 center_a_m,
    double half_width_a_m,
    double half_height_a_m,
    BallCollisionVec2 center_b_m,
    double half_width_b_m,
    double half_height_b_m,
    const BallContactManifold2D* out_manifold) {
    return body_a_id >= 0 &&
           body_b_id >= 0 &&
           body_a_id != body_b_id &&
           isfinite(center_a_m.x) &&
           isfinite(center_a_m.y) &&
           isfinite(center_b_m.x) &&
           isfinite(center_b_m.y) &&
           isfinite(half_width_a_m) &&
           half_width_a_m > 0.0 &&
           isfinite(half_height_a_m) &&
           half_height_a_m > 0.0 &&
           isfinite(half_width_b_m) &&
           half_width_b_m > 0.0 &&
           isfinite(half_height_b_m) &&
           half_height_b_m > 0.0 &&
           out_manifold != NULL;
}

static bool ball_contact_box_room_inputs_validate(
    int box_body_id,
    int wall_body_id_base,
    BallCollisionVec2 box_center_m,
    double box_half_width_m,
    double box_half_height_m,
    double room_width_m,
    double room_height_m,
    const BallContactManifold2D* out_manifolds,
    int manifold_capacity) {
    return box_body_id >= 0 &&
           wall_body_id_base >= 0 &&
           isfinite(box_center_m.x) &&
           isfinite(box_center_m.y) &&
           isfinite(box_half_width_m) &&
           box_half_width_m > 0.0 &&
           isfinite(box_half_height_m) &&
           box_half_height_m > 0.0 &&
           isfinite(room_width_m) &&
           room_width_m > 0.0 &&
           isfinite(room_height_m) &&
           room_height_m > 0.0 &&
           out_manifolds != NULL &&
           manifold_capacity >= BALL_ROOM_WALL_COUNT;
}

static bool ball_contact_polygon_room_inputs_validate(
    int polygon_body_id,
    int wall_body_id_base,
    const BallCollisionVec2* local_vertices,
    int vertex_count,
    BallCollisionVec2 polygon_position_m,
    double polygon_angle_rad,
    double room_width_m,
    double room_height_m,
    const BallContactManifold2D* out_manifolds,
    int manifold_capacity) {
    if (polygon_body_id < 0 ||
        wall_body_id_base < 0 ||
        local_vertices == NULL ||
        vertex_count < 3 ||
        vertex_count > BALL_COLLISION_MAX_POLYGON_VERTICES ||
        !isfinite(polygon_position_m.x) ||
        !isfinite(polygon_position_m.y) ||
        !isfinite(polygon_angle_rad) ||
        !isfinite(room_width_m) ||
        room_width_m <= 0.0 ||
        !isfinite(room_height_m) ||
        room_height_m <= 0.0 ||
        out_manifolds == NULL ||
        manifold_capacity < BALL_ROOM_WALL_COUNT) {
        return false;
    }

    for (int i = 0; i < vertex_count; ++i) {
        if (!isfinite(local_vertices[i].x) || !isfinite(local_vertices[i].y)) {
            return false;
        }
    }

    return ball_collision_geometry_polygon_is_convex(local_vertices, vertex_count);
}

static bool ball_contact_polygon_pair_inputs_validate(
    int body_a_id,
    int body_b_id,
    const BallCollisionVec2* local_vertices_a,
    int vertex_count_a,
    BallCollisionVec2 position_a_m,
    double angle_a_rad,
    const BallCollisionVec2* local_vertices_b,
    int vertex_count_b,
    BallCollisionVec2 position_b_m,
    double angle_b_rad,
    const BallContactManifold2D* out_manifold) {
    if (body_a_id < 0 ||
        body_b_id < 0 ||
        body_a_id == body_b_id ||
        local_vertices_a == NULL ||
        local_vertices_b == NULL ||
        vertex_count_a < 3 ||
        vertex_count_a > BALL_COLLISION_MAX_POLYGON_VERTICES ||
        vertex_count_b < 3 ||
        vertex_count_b > BALL_COLLISION_MAX_POLYGON_VERTICES ||
        !isfinite(position_a_m.x) ||
        !isfinite(position_a_m.y) ||
        !isfinite(position_b_m.x) ||
        !isfinite(position_b_m.y) ||
        !isfinite(angle_a_rad) ||
        !isfinite(angle_b_rad) ||
        out_manifold == NULL) {
        return false;
    }

    for (int i = 0; i < vertex_count_a; ++i) {
        if (!isfinite(local_vertices_a[i].x) || !isfinite(local_vertices_a[i].y)) {
            return false;
        }
    }
    for (int i = 0; i < vertex_count_b; ++i) {
        if (!isfinite(local_vertices_b[i].x) || !isfinite(local_vertices_b[i].y)) {
            return false;
        }
    }

    return ball_collision_geometry_polygon_is_convex(local_vertices_a, vertex_count_a) &&
           ball_collision_geometry_polygon_is_convex(local_vertices_b, vertex_count_b);
}

static bool ball_contact_box_room_append(
    BallContactManifold2D* out_manifolds,
    int* count,
    int box_body_id,
    int wall_body_id,
    BallCollisionVec2 normal_from_box_to_wall,
    double penetration_depth_m,
    BallCollisionVec2 contact_point_a_m,
    BallCollisionVec2 contact_point_b_m) {
    const BallCollisionVec2 contact_points_m[2] = {
        contact_point_a_m,
        contact_point_b_m,
    };

    if (out_manifolds == NULL || count == NULL || *count < 0 || *count >= BALL_ROOM_WALL_COUNT) {
        return false;
    }

    if (!ball_contact_manifold_init(
            &out_manifolds[*count],
            box_body_id,
            wall_body_id,
            BALL_COLLISION_SHAPE_BOX,
            BALL_COLLISION_SHAPE_BOX,
            normal_from_box_to_wall,
            penetration_depth_m,
            contact_points_m,
            2)) {
        return false;
    }

    ++(*count);
    return true;
}

static bool ball_contact_polygon_room_append(
    BallContactManifold2D* out_manifolds,
    int* count,
    int polygon_body_id,
    int wall_body_id,
    BallCollisionVec2 normal_from_polygon_to_wall,
    double penetration_depth_m,
    const BallCollisionVec2* contact_points_m,
    int contact_point_count) {
    if (out_manifolds == NULL ||
        count == NULL ||
        *count < 0 ||
        *count >= BALL_ROOM_WALL_COUNT ||
        contact_points_m == NULL ||
        contact_point_count <= 0 ||
        contact_point_count > BALL_CONTACT_MAX_POINTS_2D) {
        return false;
    }

    if (!ball_contact_manifold_init(
            &out_manifolds[*count],
            polygon_body_id,
            wall_body_id,
            BALL_COLLISION_SHAPE_CONVEX_POLYGON,
            BALL_COLLISION_SHAPE_BOX,
            normal_from_polygon_to_wall,
            penetration_depth_m,
            contact_points_m,
            contact_point_count)) {
        return false;
    }

    ++(*count);
    return true;
}

static int ball_contact_polygon_wall_points(
    const BallCollisionVec2* world_vertices,
    int vertex_count,
    int wall_index,
    double room_width_m,
    double room_height_m,
    BallCollisionVec2* out_points) {
    BallCollisionVec2 candidates[BALL_COLLISION_MAX_POLYGON_VERTICES];
    int candidate_count = 0;
    const double epsilon = 1.0e-9;

    if (world_vertices == NULL || out_points == NULL) {
        return 0;
    }

    for (int i = 0; i < vertex_count; ++i) {
        const BallCollisionVec2 vertex = world_vertices[i];
        bool selected = false;
        BallCollisionVec2 point = vertex;

        switch (wall_index) {
            case BALL_ROOM_WALL_LEFT:
                selected = vertex.x <= 0.0 + epsilon;
                point.x = 0.0;
                break;
            case BALL_ROOM_WALL_RIGHT:
                selected = vertex.x >= room_width_m - epsilon;
                point.x = room_width_m;
                break;
            case BALL_ROOM_WALL_FLOOR:
                selected = vertex.y <= 0.0 + epsilon;
                point.y = 0.0;
                break;
            case BALL_ROOM_WALL_CEILING:
                selected = vertex.y >= room_height_m - epsilon;
                point.y = room_height_m;
                break;
            default:
                selected = false;
                break;
        }

        if (selected && candidate_count < BALL_COLLISION_MAX_POLYGON_VERTICES) {
            candidates[candidate_count++] = point;
        }
    }

    if (candidate_count <= 0) {
        return 0;
    }
    if (candidate_count == 1) {
        out_points[0] = candidates[0];
        return 1;
    }

    int min_index = 0;
    int max_index = 0;
    for (int i = 1; i < candidate_count; ++i) {
        const double value = (wall_index == BALL_ROOM_WALL_LEFT || wall_index == BALL_ROOM_WALL_RIGHT)
            ? candidates[i].y
            : candidates[i].x;
        const double min_value = (wall_index == BALL_ROOM_WALL_LEFT || wall_index == BALL_ROOM_WALL_RIGHT)
            ? candidates[min_index].y
            : candidates[min_index].x;
        const double max_value = (wall_index == BALL_ROOM_WALL_LEFT || wall_index == BALL_ROOM_WALL_RIGHT)
            ? candidates[max_index].y
            : candidates[max_index].x;
        if (value < min_value) {
            min_index = i;
        }
        if (value > max_value) {
            max_index = i;
        }
    }

    out_points[0] = candidates[min_index];
    out_points[1] = candidates[max_index];
    return min_index == max_index ? 1 : 2;
}

#ifndef BALL_COLLISION2D_USE_CORE_POLYGON_DEFAULT
static BallCollisionVec2 ball_contact_vec2_negate(BallCollisionVec2 value) {
    return ball_collision_vec2(-value.x, -value.y);
}

static BallCollisionVec2 ball_contact_polygon_centroid_average(
    const BallCollisionVec2* vertices,
    int vertex_count) {
    BallCollisionVec2 sum = ball_collision_vec2(0.0, 0.0);
    if (vertices == NULL || vertex_count <= 0) {
        return sum;
    }

    for (int i = 0; i < vertex_count; ++i) {
        sum.x += vertices[i].x;
        sum.y += vertices[i].y;
    }
    return ball_collision_vec2(sum.x / (double)vertex_count, sum.y / (double)vertex_count);
}

static double ball_contact_projection_overlap(
    BallCollisionProjection2D projection_a,
    BallCollisionProjection2D projection_b) {
    return fmin(projection_a.max, projection_b.max) - fmax(projection_a.min, projection_b.min);
}

static bool ball_contact_polygon_pair_axis_overlap(
    const BallCollisionVec2* world_vertices_a,
    int vertex_count_a,
    const BallCollisionVec2* world_vertices_b,
    int vertex_count_b,
    BallCollisionVec2 centroid_delta,
    BallCollisionVec2 axis,
    double* out_overlap_m,
    BallCollisionVec2* out_axis_from_a_to_b) {
    BallCollisionVec2 oriented_axis = axis;
    BallCollisionProjection2D projection_a = {0};
    BallCollisionProjection2D projection_b = {0};

    if (out_overlap_m == NULL || out_axis_from_a_to_b == NULL) {
        return false;
    }
    if (ball_collision_geometry_vec2_dot(centroid_delta, oriented_axis) < 0.0) {
        oriented_axis = ball_contact_vec2_negate(oriented_axis);
    }
    if (!ball_collision_geometry_project_points(
            world_vertices_a,
            vertex_count_a,
            oriented_axis,
            &projection_a) ||
        !ball_collision_geometry_project_points(
            world_vertices_b,
            vertex_count_b,
            oriented_axis,
            &projection_b)) {
        return false;
    }

    *out_overlap_m = ball_contact_projection_overlap(projection_a, projection_b);
    *out_axis_from_a_to_b = oriented_axis;
    return true;
}

static int ball_contact_polygon_support_points(
    const BallCollisionVec2* vertices,
    int vertex_count,
    BallCollisionVec2 direction,
    BallCollisionVec2 tangent,
    BallCollisionVec2* out_points) {
    const double epsilon = 1.0e-9;
    double best_projection = 0.0;
    int candidate_count = 0;

    if (vertices == NULL || vertex_count <= 0 || out_points == NULL) {
        return 0;
    }

    best_projection = ball_collision_geometry_vec2_dot(vertices[0], direction);
    for (int i = 1; i < vertex_count; ++i) {
        const double projection = ball_collision_geometry_vec2_dot(vertices[i], direction);
        if (projection > best_projection) {
            best_projection = projection;
        }
    }

    for (int i = 0; i < vertex_count; ++i) {
        const double projection = ball_collision_geometry_vec2_dot(vertices[i], direction);
        if (fabs(projection - best_projection) <= epsilon &&
            candidate_count < BALL_CONTACT_MAX_POINTS_2D) {
            out_points[candidate_count++] = vertices[i];
        }
    }

    if (candidate_count == 2 &&
        ball_collision_geometry_vec2_dot(out_points[1], tangent) <
            ball_collision_geometry_vec2_dot(out_points[0], tangent)) {
        const BallCollisionVec2 swap = out_points[0];
        out_points[0] = out_points[1];
        out_points[1] = swap;
    }

    return candidate_count;
}

static int ball_contact_polygon_pair_points(
    const BallCollisionVec2* world_vertices_a,
    int vertex_count_a,
    const BallCollisionVec2* world_vertices_b,
    int vertex_count_b,
    BallCollisionVec2 normal_from_a_to_b,
    BallCollisionVec2* out_points) {
    BallCollisionVec2 support_a[BALL_CONTACT_MAX_POINTS_2D];
    BallCollisionVec2 support_b[BALL_CONTACT_MAX_POINTS_2D];
    const BallCollisionVec2 tangent = ball_collision_vec2(-normal_from_a_to_b.y, normal_from_a_to_b.x);
    const int count_a = ball_contact_polygon_support_points(
        world_vertices_a,
        vertex_count_a,
        normal_from_a_to_b,
        tangent,
        support_a);
    const int count_b = ball_contact_polygon_support_points(
        world_vertices_b,
        vertex_count_b,
        ball_contact_vec2_negate(normal_from_a_to_b),
        tangent,
        support_b);
    int count = count_a < count_b ? count_a : count_b;

    if (out_points == NULL || count <= 0) {
        return 0;
    }
    if (count > BALL_CONTACT_MAX_POINTS_2D) {
        count = BALL_CONTACT_MAX_POINTS_2D;
    }

    for (int i = 0; i < count; ++i) {
        out_points[i] = ball_collision_vec2(
            (support_a[i].x + support_b[i].x) * 0.5,
            (support_a[i].y + support_b[i].y) * 0.5);
    }

    return count;
}
#endif

int ball_contact_box_floor(
    int box_body_id,
    int floor_body_id,
    BallCollisionVec2 box_center_m,
    double box_half_width_m,
    double box_half_height_m,
    double floor_y_m,
    BallContactManifold2D* out_manifold) {
    if (!ball_contact_box_floor_inputs_validate(
            box_body_id,
            floor_body_id,
            box_center_m,
            box_half_width_m,
            box_half_height_m,
            floor_y_m,
            out_manifold)) {
        return -1;
    }

    const double box_bottom_y_m = box_center_m.y - box_half_height_m;
    const double penetration_depth_m = floor_y_m - box_bottom_y_m;
    if (penetration_depth_m < 0.0) {
        return 0;
    }

    const BallCollisionVec2 contact_points_m[2] = {
        ball_collision_vec2(box_center_m.x - box_half_width_m, floor_y_m),
        ball_collision_vec2(box_center_m.x + box_half_width_m, floor_y_m),
    };

    if (!ball_contact_manifold_init(
            out_manifold,
            box_body_id,
            floor_body_id,
            BALL_COLLISION_SHAPE_BOX,
            BALL_COLLISION_SHAPE_BOX,
            ball_collision_vec2(0.0, -1.0),
            penetration_depth_m,
            contact_points_m,
            2)) {
        return -1;
    }

    return 1;
}

int ball_contact_box_box_axis_aligned(
    int body_a_id,
    int body_b_id,
    BallCollisionVec2 center_a_m,
    double half_width_a_m,
    double half_height_a_m,
    BallCollisionVec2 center_b_m,
    double half_width_b_m,
    double half_height_b_m,
    BallContactManifold2D* out_manifold) {
    if (!ball_contact_box_box_inputs_validate(
            body_a_id,
            body_b_id,
            center_a_m,
            half_width_a_m,
            half_height_a_m,
            center_b_m,
            half_width_b_m,
            half_height_b_m,
            out_manifold)) {
        return -1;
    }

#ifdef BALL_COLLISION2D_USE_CORE_BOX_DEFAULT
    return ball_collision_core_adapter_contact_box_box_axis_aligned(
        body_a_id,
        body_b_id,
        center_a_m,
        half_width_a_m,
        half_height_a_m,
        center_b_m,
        half_width_b_m,
        half_height_b_m,
        out_manifold);
#else
    const double a_min_x = center_a_m.x - half_width_a_m;
    const double a_max_x = center_a_m.x + half_width_a_m;
    const double a_min_y = center_a_m.y - half_height_a_m;
    const double a_max_y = center_a_m.y + half_height_a_m;
    const double b_min_x = center_b_m.x - half_width_b_m;
    const double b_max_x = center_b_m.x + half_width_b_m;
    const double b_min_y = center_b_m.y - half_height_b_m;
    const double b_max_y = center_b_m.y + half_height_b_m;

    const double overlap_x = fmin(a_max_x, b_max_x) - fmax(a_min_x, b_min_x);
    const double overlap_y = fmin(a_max_y, b_max_y) - fmax(a_min_y, b_min_y);
    if (overlap_x < 0.0 || overlap_y < 0.0) {
        return 0;
    }

    BallCollisionVec2 normal = ball_collision_vec2(0.0, 0.0);
    BallCollisionVec2 contact_points_m[2];
    double penetration_depth_m = 0.0;

    if (overlap_x <= overlap_y) {
        const double contact_x = center_b_m.x >= center_a_m.x
            ? ((a_max_x + b_min_x) * 0.5)
            : ((a_min_x + b_max_x) * 0.5);
        const double min_y = fmax(a_min_y, b_min_y);
        const double max_y = fmin(a_max_y, b_max_y);
        normal = center_b_m.x >= center_a_m.x
            ? ball_collision_vec2(1.0, 0.0)
            : ball_collision_vec2(-1.0, 0.0);
        penetration_depth_m = overlap_x;
        contact_points_m[0] = ball_collision_vec2(contact_x, min_y);
        contact_points_m[1] = ball_collision_vec2(contact_x, max_y);
    } else {
        const double contact_y = center_b_m.y >= center_a_m.y
            ? ((a_max_y + b_min_y) * 0.5)
            : ((a_min_y + b_max_y) * 0.5);
        const double min_x = fmax(a_min_x, b_min_x);
        const double max_x = fmin(a_max_x, b_max_x);
        normal = center_b_m.y >= center_a_m.y
            ? ball_collision_vec2(0.0, 1.0)
            : ball_collision_vec2(0.0, -1.0);
        penetration_depth_m = overlap_y;
        contact_points_m[0] = ball_collision_vec2(min_x, contact_y);
        contact_points_m[1] = ball_collision_vec2(max_x, contact_y);
    }

    if (!ball_contact_manifold_init(
            out_manifold,
            body_a_id,
            body_b_id,
            BALL_COLLISION_SHAPE_BOX,
            BALL_COLLISION_SHAPE_BOX,
            normal,
            penetration_depth_m,
            contact_points_m,
            2)) {
        return -1;
    }

    return 1;
#endif
}

int ball_contact_convex_polygon_polygon(
    int body_a_id,
    int body_b_id,
    const BallCollisionVec2* local_vertices_a,
    int vertex_count_a,
    BallCollisionVec2 position_a_m,
    double angle_a_rad,
    const BallCollisionVec2* local_vertices_b,
    int vertex_count_b,
    BallCollisionVec2 position_b_m,
    double angle_b_rad,
    BallContactManifold2D* out_manifold) {
    if (!ball_contact_polygon_pair_inputs_validate(
            body_a_id,
            body_b_id,
            local_vertices_a,
            vertex_count_a,
            position_a_m,
            angle_a_rad,
            local_vertices_b,
            vertex_count_b,
            position_b_m,
            angle_b_rad,
            out_manifold)) {
        return -1;
    }

#ifdef BALL_COLLISION2D_USE_CORE_POLYGON_DEFAULT
    return ball_collision_core_adapter_contact_convex_polygon_polygon(
        body_a_id,
        body_b_id,
        local_vertices_a,
        vertex_count_a,
        position_a_m,
        angle_a_rad,
        local_vertices_b,
        vertex_count_b,
        position_b_m,
        angle_b_rad,
        out_manifold);
#else
    BallCollisionVec2 world_vertices_a[BALL_COLLISION_MAX_POLYGON_VERTICES];
    BallCollisionVec2 world_vertices_b[BALL_COLLISION_MAX_POLYGON_VERTICES];
    BallCollisionVec2 best_axis = ball_collision_vec2(0.0, 0.0);
    double best_overlap_m = 0.0;
    bool best_axis_set = false;

    if (ball_collision_geometry_transform_polygon(
            local_vertices_a,
            vertex_count_a,
            position_a_m,
            angle_a_rad,
            world_vertices_a,
            BALL_COLLISION_MAX_POLYGON_VERTICES) != vertex_count_a ||
        ball_collision_geometry_transform_polygon(
            local_vertices_b,
            vertex_count_b,
            position_b_m,
            angle_b_rad,
            world_vertices_b,
            BALL_COLLISION_MAX_POLYGON_VERTICES) != vertex_count_b) {
        return -1;
    }

    const BallCollisionVec2 centroid_a = ball_contact_polygon_centroid_average(
        world_vertices_a,
        vertex_count_a);
    const BallCollisionVec2 centroid_b = ball_contact_polygon_centroid_average(
        world_vertices_b,
        vertex_count_b);
    const BallCollisionVec2 centroid_delta = ball_collision_geometry_vec2_sub(centroid_b, centroid_a);

    for (int polygon_index = 0; polygon_index < 2; ++polygon_index) {
        const BallCollisionVec2* vertices = polygon_index == 0 ? world_vertices_a : world_vertices_b;
        const int vertex_count = polygon_index == 0 ? vertex_count_a : vertex_count_b;
        for (int edge_index = 0; edge_index < vertex_count; ++edge_index) {
            BallCollisionVec2 axis = ball_collision_vec2(0.0, 0.0);
            BallCollisionVec2 oriented_axis = ball_collision_vec2(0.0, 0.0);
            double overlap_m = 0.0;

            if (!ball_collision_geometry_polygon_edge_left_normal(
                    vertices,
                    vertex_count,
                    edge_index,
                    &axis) ||
                !ball_contact_polygon_pair_axis_overlap(
                    world_vertices_a,
                    vertex_count_a,
                    world_vertices_b,
                    vertex_count_b,
                    centroid_delta,
                    axis,
                    &overlap_m,
                    &oriented_axis)) {
                return -1;
            }
            if (overlap_m < 0.0) {
                return 0;
            }
            if (!best_axis_set || overlap_m < best_overlap_m) {
                best_axis = oriented_axis;
                best_overlap_m = overlap_m;
                best_axis_set = true;
            }
        }
    }

    if (!best_axis_set) {
        return -1;
    }

    BallCollisionVec2 contact_points_m[BALL_CONTACT_MAX_POINTS_2D];
    const int contact_point_count = ball_contact_polygon_pair_points(
        world_vertices_a,
        vertex_count_a,
        world_vertices_b,
        vertex_count_b,
        best_axis,
        contact_points_m);
    if (contact_point_count <= 0) {
        return -1;
    }

    if (!ball_contact_manifold_init(
            out_manifold,
            body_a_id,
            body_b_id,
            BALL_COLLISION_SHAPE_CONVEX_POLYGON,
            BALL_COLLISION_SHAPE_CONVEX_POLYGON,
            best_axis,
            best_overlap_m,
            contact_points_m,
            contact_point_count)) {
        return -1;
    }

    return 1;
#endif
}

int ball_contact_box_room_walls(
    int box_body_id,
    int wall_body_id_base,
    BallCollisionVec2 box_center_m,
    double box_half_width_m,
    double box_half_height_m,
    double room_width_m,
    double room_height_m,
    BallContactManifold2D* out_manifolds,
    int manifold_capacity) {
    if (!ball_contact_box_room_inputs_validate(
            box_body_id,
            wall_body_id_base,
            box_center_m,
            box_half_width_m,
            box_half_height_m,
            room_width_m,
            room_height_m,
            out_manifolds,
            manifold_capacity)) {
        return -1;
    }

    int count = 0;

    const double left_depth_m = box_half_width_m - box_center_m.x;
    if (left_depth_m >= 0.0) {
        if (!ball_contact_box_room_append(
                out_manifolds,
                &count,
                box_body_id,
                wall_body_id_base + BALL_ROOM_WALL_LEFT,
                ball_collision_vec2(-1.0, 0.0),
                left_depth_m,
                ball_collision_vec2(0.0, box_center_m.y - box_half_height_m),
                ball_collision_vec2(0.0, box_center_m.y + box_half_height_m))) {
            return -1;
        }
    }

    const double right_depth_m = box_center_m.x + box_half_width_m - room_width_m;
    if (right_depth_m >= 0.0) {
        if (!ball_contact_box_room_append(
                out_manifolds,
                &count,
                box_body_id,
                wall_body_id_base + BALL_ROOM_WALL_RIGHT,
                ball_collision_vec2(1.0, 0.0),
                right_depth_m,
                ball_collision_vec2(room_width_m, box_center_m.y - box_half_height_m),
                ball_collision_vec2(room_width_m, box_center_m.y + box_half_height_m))) {
            return -1;
        }
    }

    const double floor_depth_m = box_half_height_m - box_center_m.y;
    if (floor_depth_m >= 0.0) {
        if (!ball_contact_box_room_append(
                out_manifolds,
                &count,
                box_body_id,
                wall_body_id_base + BALL_ROOM_WALL_FLOOR,
                ball_collision_vec2(0.0, -1.0),
                floor_depth_m,
                ball_collision_vec2(box_center_m.x - box_half_width_m, 0.0),
                ball_collision_vec2(box_center_m.x + box_half_width_m, 0.0))) {
            return -1;
        }
    }

    const double ceiling_depth_m = box_center_m.y + box_half_height_m - room_height_m;
    if (ceiling_depth_m >= 0.0) {
        if (!ball_contact_box_room_append(
                out_manifolds,
                &count,
                box_body_id,
                wall_body_id_base + BALL_ROOM_WALL_CEILING,
                ball_collision_vec2(0.0, 1.0),
                ceiling_depth_m,
                ball_collision_vec2(box_center_m.x - box_half_width_m, room_height_m),
                ball_collision_vec2(box_center_m.x + box_half_width_m, room_height_m))) {
            return -1;
        }
    }

    return count;
}

int ball_contact_polygon_room_walls(
    int polygon_body_id,
    int wall_body_id_base,
    const BallCollisionVec2* local_vertices,
    int vertex_count,
    BallCollisionVec2 polygon_position_m,
    double polygon_angle_rad,
    double room_width_m,
    double room_height_m,
    BallContactManifold2D* out_manifolds,
    int manifold_capacity) {
    if (!ball_contact_polygon_room_inputs_validate(
            polygon_body_id,
            wall_body_id_base,
            local_vertices,
            vertex_count,
            polygon_position_m,
            polygon_angle_rad,
            room_width_m,
            room_height_m,
            out_manifolds,
            manifold_capacity)) {
        return -1;
    }

    BallCollisionVec2 world_vertices[BALL_COLLISION_MAX_POLYGON_VERTICES];
    if (ball_collision_geometry_transform_polygon(
            local_vertices,
            vertex_count,
            polygon_position_m,
            polygon_angle_rad,
            world_vertices,
            BALL_COLLISION_MAX_POLYGON_VERTICES) != vertex_count) {
        return -1;
    }

    double min_x = world_vertices[0].x;
    double max_x = world_vertices[0].x;
    double min_y = world_vertices[0].y;
    double max_y = world_vertices[0].y;
    for (int i = 1; i < vertex_count; ++i) {
        if (world_vertices[i].x < min_x) {
            min_x = world_vertices[i].x;
        }
        if (world_vertices[i].x > max_x) {
            max_x = world_vertices[i].x;
        }
        if (world_vertices[i].y < min_y) {
            min_y = world_vertices[i].y;
        }
        if (world_vertices[i].y > max_y) {
            max_y = world_vertices[i].y;
        }
    }

    int count = 0;
    const double depths[BALL_ROOM_WALL_COUNT] = {
        -min_x,
        max_x - room_width_m,
        -min_y,
        max_y - room_height_m,
    };
    const BallCollisionVec2 normals[BALL_ROOM_WALL_COUNT] = {
        {-1.0, 0.0},
        {1.0, 0.0},
        {0.0, -1.0},
        {0.0, 1.0},
    };

    for (int wall_index = 0; wall_index < BALL_ROOM_WALL_COUNT; ++wall_index) {
        if (depths[wall_index] < 0.0) {
            continue;
        }

        BallCollisionVec2 contact_points[BALL_CONTACT_MAX_POINTS_2D];
        const int point_count = ball_contact_polygon_wall_points(
            world_vertices,
            vertex_count,
            wall_index,
            room_width_m,
            room_height_m,
            contact_points);
        if (point_count <= 0) {
            return -1;
        }

        if (!ball_contact_polygon_room_append(
                out_manifolds,
                &count,
                polygon_body_id,
                wall_body_id_base + wall_index,
                normals[wall_index],
                depths[wall_index],
                contact_points,
                point_count)) {
            return -1;
        }
    }

    return count;
}
