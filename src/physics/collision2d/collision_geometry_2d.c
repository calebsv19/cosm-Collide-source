#include "physics/collision2d/collision_geometry_2d.h"

#include <math.h>
#include <stdio.h>

static bool ball_collision_geometry_is_finite_vec2(BallCollisionVec2 value) {
    return isfinite(value.x) && isfinite(value.y);
}

static bool ball_collision_geometry_valid_vertices(const BallCollisionVec2* vertices, int vertex_count) {
    if (vertices == NULL || vertex_count < 3 || vertex_count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
        return false;
    }
    for (int i = 0; i < vertex_count; ++i) {
        if (!ball_collision_geometry_is_finite_vec2(vertices[i])) {
            return false;
        }
    }
    return true;
}

BallCollisionVec2 ball_collision_geometry_vec2_add(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_collision_vec2(lhs.x + rhs.x, lhs.y + rhs.y);
}

BallCollisionVec2 ball_collision_geometry_vec2_sub(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return ball_collision_vec2(lhs.x - rhs.x, lhs.y - rhs.y);
}

BallCollisionVec2 ball_collision_geometry_vec2_scale(BallCollisionVec2 value, double scale) {
    return ball_collision_vec2(value.x * scale, value.y * scale);
}

double ball_collision_geometry_vec2_dot(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return lhs.x * rhs.x + lhs.y * rhs.y;
}

double ball_collision_geometry_vec2_cross(BallCollisionVec2 lhs, BallCollisionVec2 rhs) {
    return lhs.x * rhs.y - lhs.y * rhs.x;
}

double ball_collision_geometry_vec2_length(BallCollisionVec2 value) {
    return sqrt(ball_collision_geometry_vec2_dot(value, value));
}

bool ball_collision_geometry_vec2_normalize(BallCollisionVec2 value, BallCollisionVec2* out_normalized) {
    if (out_normalized == NULL || !ball_collision_geometry_is_finite_vec2(value)) {
        return false;
    }
    const double length = ball_collision_geometry_vec2_length(value);
    if (!isfinite(length) || length <= 0.0) {
        return false;
    }
    *out_normalized = ball_collision_geometry_vec2_scale(value, 1.0 / length);
    return true;
}

BallCollisionVec2 ball_collision_geometry_rotate(BallCollisionVec2 point, double angle_rad) {
    if (!isfinite(angle_rad)) {
        return ball_collision_vec2(0.0, 0.0);
    }
    const double c = cos(angle_rad);
    const double s = sin(angle_rad);
    return ball_collision_vec2(point.x * c - point.y * s, point.x * s + point.y * c);
}

BallCollisionVec2 ball_collision_geometry_transform_point(
    BallCollisionVec2 local_point,
    BallCollisionVec2 position_m,
    double angle_rad) {
    const BallCollisionVec2 rotated = ball_collision_geometry_rotate(local_point, angle_rad);
    return ball_collision_geometry_vec2_add(rotated, position_m);
}

int ball_collision_geometry_transform_polygon(
    const BallCollisionVec2* local_vertices,
    int vertex_count,
    BallCollisionVec2 position_m,
    double angle_rad,
    BallCollisionVec2* out_world_vertices,
    int world_vertex_capacity) {
    if (!ball_collision_geometry_valid_vertices(local_vertices, vertex_count) ||
        !ball_collision_geometry_is_finite_vec2(position_m) ||
        !isfinite(angle_rad) ||
        out_world_vertices == NULL ||
        world_vertex_capacity < vertex_count) {
        return -1;
    }

    for (int i = 0; i < vertex_count; ++i) {
        out_world_vertices[i] = ball_collision_geometry_transform_point(local_vertices[i], position_m, angle_rad);
    }
    return vertex_count;
}

double ball_collision_geometry_polygon_signed_area(const BallCollisionVec2* vertices, int vertex_count) {
    if (!ball_collision_geometry_valid_vertices(vertices, vertex_count)) {
        return 0.0;
    }

    double area_twice = 0.0;
    for (int i = 0; i < vertex_count; ++i) {
        const BallCollisionVec2 a = vertices[i];
        const BallCollisionVec2 b = vertices[(i + 1) % vertex_count];
        area_twice += ball_collision_geometry_vec2_cross(a, b);
    }
    return area_twice * 0.5;
}

double ball_collision_geometry_polygon_area(const BallCollisionVec2* vertices, int vertex_count) {
    return fabs(ball_collision_geometry_polygon_signed_area(vertices, vertex_count));
}

bool ball_collision_geometry_polygon_centroid(
    const BallCollisionVec2* vertices,
    int vertex_count,
    BallCollisionVec2* out_centroid) {
    if (out_centroid == NULL || !ball_collision_geometry_valid_vertices(vertices, vertex_count)) {
        return false;
    }

    double area_twice = 0.0;
    BallCollisionVec2 weighted = ball_collision_vec2(0.0, 0.0);
    for (int i = 0; i < vertex_count; ++i) {
        const BallCollisionVec2 a = vertices[i];
        const BallCollisionVec2 b = vertices[(i + 1) % vertex_count];
        const double cross = ball_collision_geometry_vec2_cross(a, b);
        area_twice += cross;
        weighted.x += (a.x + b.x) * cross;
        weighted.y += (a.y + b.y) * cross;
    }

    if (!isfinite(area_twice) || fabs(area_twice) <= 1.0e-9) {
        return false;
    }

    const double scale = 1.0 / (3.0 * area_twice);
    *out_centroid = ball_collision_vec2(weighted.x * scale, weighted.y * scale);
    return ball_collision_geometry_is_finite_vec2(*out_centroid);
}

bool ball_collision_geometry_polygon_is_convex(const BallCollisionVec2* vertices, int vertex_count) {
    if (!ball_collision_geometry_valid_vertices(vertices, vertex_count) ||
        ball_collision_geometry_polygon_area(vertices, vertex_count) <= 1.0e-9) {
        return false;
    }

    double sign = 0.0;
    for (int i = 0; i < vertex_count; ++i) {
        const BallCollisionVec2 a = vertices[i];
        const BallCollisionVec2 b = vertices[(i + 1) % vertex_count];
        const BallCollisionVec2 c = vertices[(i + 2) % vertex_count];
        const double cross = ball_collision_geometry_vec2_cross(
            ball_collision_geometry_vec2_sub(b, a),
            ball_collision_geometry_vec2_sub(c, b));
        if (fabs(cross) <= 1.0e-9) {
            return false;
        }
        if (sign == 0.0) {
            sign = cross > 0.0 ? 1.0 : -1.0;
        } else if ((cross > 0.0 && sign < 0.0) || (cross < 0.0 && sign > 0.0)) {
            return false;
        }
    }
    return true;
}

bool ball_collision_geometry_polygon_edge_left_normal(
    const BallCollisionVec2* vertices,
    int vertex_count,
    int edge_index,
    BallCollisionVec2* out_normal) {
    if (out_normal == NULL ||
        !ball_collision_geometry_valid_vertices(vertices, vertex_count) ||
        edge_index < 0 ||
        edge_index >= vertex_count) {
        return false;
    }

    const BallCollisionVec2 a = vertices[edge_index];
    const BallCollisionVec2 b = vertices[(edge_index + 1) % vertex_count];
    const BallCollisionVec2 edge = ball_collision_geometry_vec2_sub(b, a);
    return ball_collision_geometry_vec2_normalize(ball_collision_vec2(-edge.y, edge.x), out_normal);
}

bool ball_collision_geometry_project_points(
    const BallCollisionVec2* vertices,
    int vertex_count,
    BallCollisionVec2 axis,
    BallCollisionProjection2D* out_projection) {
    if (out_projection == NULL ||
        !ball_collision_geometry_valid_vertices(vertices, vertex_count) ||
        !ball_collision_geometry_is_finite_vec2(axis)) {
        return false;
    }

    BallCollisionVec2 normalized_axis = {0};
    if (!ball_collision_geometry_vec2_normalize(axis, &normalized_axis)) {
        return false;
    }

    double min_projection = ball_collision_geometry_vec2_dot(vertices[0], normalized_axis);
    double max_projection = min_projection;
    for (int i = 1; i < vertex_count; ++i) {
        const double projection = ball_collision_geometry_vec2_dot(vertices[i], normalized_axis);
        if (projection < min_projection) {
            min_projection = projection;
        }
        if (projection > max_projection) {
            max_projection = projection;
        }
    }

    out_projection->min = min_projection;
    out_projection->max = max_projection;
    return isfinite(out_projection->min) && isfinite(out_projection->max) && out_projection->min <= out_projection->max;
}

bool ball_collision_geometry_write_polygon_summary(
    const BallCollisionVec2* vertices,
    int vertex_count,
    char* buffer,
    size_t buffer_size) {
    if (buffer == NULL || buffer_size == 0 || !ball_collision_geometry_valid_vertices(vertices, vertex_count)) {
        return false;
    }

    BallCollisionVec2 centroid = {0};
    if (!ball_collision_geometry_polygon_centroid(vertices, vertex_count, &centroid)) {
        return false;
    }

    const double signed_area = ball_collision_geometry_polygon_signed_area(vertices, vertex_count);
    const int written = snprintf(
        buffer,
        buffer_size,
        "polygon_geometry vertices=%d signed_area=%.3fm2 area=%.3fm2 centroid=(%.3f,%.3f)m convex=%d winding=%s",
        vertex_count,
        signed_area,
        fabs(signed_area),
        centroid.x,
        centroid.y,
        ball_collision_geometry_polygon_is_convex(vertices, vertex_count) ? 1 : 0,
        signed_area >= 0.0 ? "ccw" : "cw");
    return written >= 0 && (size_t)written < buffer_size;
}

bool ball_collision_geometry_write_projection_summary(
    BallCollisionProjection2D projection,
    char* buffer,
    size_t buffer_size) {
    if (buffer == NULL ||
        buffer_size == 0 ||
        !isfinite(projection.min) ||
        !isfinite(projection.max) ||
        projection.min > projection.max) {
        return false;
    }

    const int written = snprintf(
        buffer,
        buffer_size,
        "projection min=%.3fm max=%.3fm span=%.3fm",
        projection.min,
        projection.max,
        projection.max - projection.min);
    return written >= 0 && (size_t)written < buffer_size;
}
