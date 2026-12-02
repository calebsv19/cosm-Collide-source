#include "physics/collision2d/collision_shapes_2d.h"

#include <math.h>
#include <stddef.h>

static bool ball_collision_is_finite_vec2(BallCollisionVec2 value) {
    return isfinite(value.x) && isfinite(value.y);
}

static double ball_collision_polygon_cross(BallCollisionVec2 a, BallCollisionVec2 b, BallCollisionVec2 c) {
    const double ab_x = b.x - a.x;
    const double ab_y = b.y - a.y;
    const double bc_x = c.x - b.x;
    const double bc_y = c.y - b.y;
    return ab_x * bc_y - ab_y * bc_x;
}

static bool ball_collision_polygon_is_convex(const BallCollisionVec2* vertices, int vertex_count) {
    if (vertices == NULL || vertex_count < 3 || vertex_count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
        return false;
    }

    double sign = 0.0;
    for (int i = 0; i < vertex_count; ++i) {
        const BallCollisionVec2 a = vertices[i];
        const BallCollisionVec2 b = vertices[(i + 1) % vertex_count];
        const BallCollisionVec2 c = vertices[(i + 2) % vertex_count];
        const double cross = ball_collision_polygon_cross(a, b, c);
        if (!isfinite(cross) || fabs(cross) <= 1.0e-12) {
            return false;
        }
        if (sign == 0.0) {
            sign = cross;
        } else if ((sign < 0.0 && cross > 0.0) || (sign > 0.0 && cross < 0.0)) {
            return false;
        }
    }
    return true;
}

BallCollisionVec2 ball_collision_vec2(double x, double y) {
    BallCollisionVec2 value = {x, y};
    return value;
}

BallCollisionShape2D ball_collision_shape_circle(double radius_m) {
    return ball_collision_shape_circle_offset(radius_m, ball_collision_vec2(0.0, 0.0));
}

BallCollisionShape2D ball_collision_shape_circle_offset(double radius_m, BallCollisionVec2 offset_m) {
    BallCollisionShape2D shape = {0};
    shape.kind = BALL_COLLISION_SHAPE_CIRCLE;
    shape.offset_m = offset_m;
    shape.data.circle.radius_m = radius_m;
    return shape;
}

BallCollisionShape2D ball_collision_shape_box(double half_width_m, double half_height_m) {
    return ball_collision_shape_box_offset(half_width_m, half_height_m, ball_collision_vec2(0.0, 0.0));
}

BallCollisionShape2D ball_collision_shape_box_offset(double half_width_m, double half_height_m, BallCollisionVec2 offset_m) {
    BallCollisionShape2D shape = {0};
    shape.kind = BALL_COLLISION_SHAPE_BOX;
    shape.offset_m = offset_m;
    shape.data.box.half_width_m = half_width_m;
    shape.data.box.half_height_m = half_height_m;
    return shape;
}

BallCollisionShape2D ball_collision_shape_convex_polygon(const BallCollisionVec2* vertices, int vertex_count) {
    return ball_collision_shape_convex_polygon_offset(vertices, vertex_count, ball_collision_vec2(0.0, 0.0));
}

BallCollisionShape2D ball_collision_shape_convex_polygon_offset(
    const BallCollisionVec2* vertices,
    int vertex_count,
    BallCollisionVec2 offset_m) {
    BallCollisionShape2D shape = {0};
    shape.kind = BALL_COLLISION_SHAPE_CONVEX_POLYGON;
    shape.offset_m = offset_m;

    if (vertices == NULL || vertex_count < 3 || vertex_count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
        shape.data.polygon.vertex_count = 0;
        return shape;
    }

    shape.data.polygon.vertex_count = vertex_count;
    for (int i = 0; i < vertex_count; ++i) {
        shape.data.polygon.vertices[i] = vertices[i];
    }

    return shape;
}

const char* ball_collision_shape_kind_name(BallCollisionShapeKind2D kind) {
    switch (kind) {
        case BALL_COLLISION_SHAPE_CIRCLE:
            return "circle";
        case BALL_COLLISION_SHAPE_BOX:
            return "box";
        case BALL_COLLISION_SHAPE_CONVEX_POLYGON:
            return "convex_polygon";
        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return "unknown";
    }
}

bool ball_collision_shape_validate(const BallCollisionShape2D* shape) {
    if (shape == NULL || !ball_collision_is_finite_vec2(shape->offset_m)) {
        return false;
    }

    switch (shape->kind) {
        case BALL_COLLISION_SHAPE_CIRCLE:
            return isfinite(shape->data.circle.radius_m) && shape->data.circle.radius_m > 0.0;

        case BALL_COLLISION_SHAPE_BOX:
            return isfinite(shape->data.box.half_width_m) && shape->data.box.half_width_m > 0.0 &&
                   isfinite(shape->data.box.half_height_m) && shape->data.box.half_height_m > 0.0;

        case BALL_COLLISION_SHAPE_CONVEX_POLYGON: {
            const int count = shape->data.polygon.vertex_count;
            if (count < 3 || count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
                return false;
            }
            for (int i = 0; i < count; ++i) {
                if (!ball_collision_is_finite_vec2(shape->data.polygon.vertices[i])) {
                    return false;
                }
            }
            return ball_collision_polygon_is_convex(shape->data.polygon.vertices, count);
        }

        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return false;
    }
}

bool ball_collision_shape_aabb(const BallCollisionShape2D* shape, BallCollisionAabb2D* out_aabb) {
    if (out_aabb == NULL || !ball_collision_shape_validate(shape)) {
        return false;
    }

    switch (shape->kind) {
        case BALL_COLLISION_SHAPE_CIRCLE: {
            const double radius = shape->data.circle.radius_m;
            out_aabb->min_x = shape->offset_m.x - radius;
            out_aabb->min_y = shape->offset_m.y - radius;
            out_aabb->max_x = shape->offset_m.x + radius;
            out_aabb->max_y = shape->offset_m.y + radius;
            return true;
        }

        case BALL_COLLISION_SHAPE_BOX: {
            out_aabb->min_x = shape->offset_m.x - shape->data.box.half_width_m;
            out_aabb->min_y = shape->offset_m.y - shape->data.box.half_height_m;
            out_aabb->max_x = shape->offset_m.x + shape->data.box.half_width_m;
            out_aabb->max_y = shape->offset_m.y + shape->data.box.half_height_m;
            return true;
        }

        case BALL_COLLISION_SHAPE_CONVEX_POLYGON: {
            const int count = shape->data.polygon.vertex_count;
            double min_x = shape->data.polygon.vertices[0].x;
            double min_y = shape->data.polygon.vertices[0].y;
            double max_x = shape->data.polygon.vertices[0].x;
            double max_y = shape->data.polygon.vertices[0].y;

            for (int i = 1; i < count; ++i) {
                const BallCollisionVec2 vertex = shape->data.polygon.vertices[i];
                if (vertex.x < min_x) {
                    min_x = vertex.x;
                }
                if (vertex.y < min_y) {
                    min_y = vertex.y;
                }
                if (vertex.x > max_x) {
                    max_x = vertex.x;
                }
                if (vertex.y > max_y) {
                    max_y = vertex.y;
                }
            }

            out_aabb->min_x = min_x + shape->offset_m.x;
            out_aabb->min_y = min_y + shape->offset_m.y;
            out_aabb->max_x = max_x + shape->offset_m.x;
            out_aabb->max_y = max_y + shape->offset_m.y;
            return true;
        }

        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return false;
    }
}

bool ball_collision_aabb_validate(const BallCollisionAabb2D* aabb) {
    return aabb != NULL &&
           isfinite(aabb->min_x) &&
           isfinite(aabb->min_y) &&
           isfinite(aabb->max_x) &&
           isfinite(aabb->max_y) &&
           aabb->min_x <= aabb->max_x &&
           aabb->min_y <= aabb->max_y;
}

double ball_collision_aabb_width(const BallCollisionAabb2D* aabb) {
    if (!ball_collision_aabb_validate(aabb)) {
        return 0.0;
    }
    return aabb->max_x - aabb->min_x;
}

double ball_collision_aabb_height(const BallCollisionAabb2D* aabb) {
    if (!ball_collision_aabb_validate(aabb)) {
        return 0.0;
    }
    return aabb->max_y - aabb->min_y;
}
