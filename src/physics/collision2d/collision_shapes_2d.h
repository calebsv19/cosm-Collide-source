#ifndef BALL_BOUNCE_COLLISION_SHAPES_2D_H
#define BALL_BOUNCE_COLLISION_SHAPES_2D_H

#include <stdbool.h>

enum {
    BALL_COLLISION_MAX_POLYGON_VERTICES = 16
};

typedef enum BallCollisionShapeKind2D {
    BALL_COLLISION_SHAPE_INVALID = 0,
    BALL_COLLISION_SHAPE_CIRCLE = 1,
    BALL_COLLISION_SHAPE_BOX = 2,
    BALL_COLLISION_SHAPE_CONVEX_POLYGON = 3
} BallCollisionShapeKind2D;

typedef struct BallCollisionVec2 {
    double x;
    double y;
} BallCollisionVec2;

typedef struct BallCollisionAabb2D {
    double min_x;
    double min_y;
    double max_x;
    double max_y;
} BallCollisionAabb2D;

typedef struct BallCollisionShape2D {
    BallCollisionShapeKind2D kind;
    BallCollisionVec2 offset_m;
    union {
        struct {
            double radius_m;
        } circle;
        struct {
            double half_width_m;
            double half_height_m;
        } box;
        struct {
            int vertex_count;
            BallCollisionVec2 vertices[BALL_COLLISION_MAX_POLYGON_VERTICES];
        } polygon;
    } data;
} BallCollisionShape2D;

BallCollisionVec2 ball_collision_vec2(double x, double y);

BallCollisionShape2D ball_collision_shape_circle(double radius_m);
BallCollisionShape2D ball_collision_shape_circle_offset(double radius_m, BallCollisionVec2 offset_m);
BallCollisionShape2D ball_collision_shape_box(double half_width_m, double half_height_m);
BallCollisionShape2D ball_collision_shape_box_offset(double half_width_m, double half_height_m, BallCollisionVec2 offset_m);
BallCollisionShape2D ball_collision_shape_convex_polygon(const BallCollisionVec2* vertices, int vertex_count);
BallCollisionShape2D ball_collision_shape_convex_polygon_offset(
    const BallCollisionVec2* vertices,
    int vertex_count,
    BallCollisionVec2 offset_m);

const char* ball_collision_shape_kind_name(BallCollisionShapeKind2D kind);

bool ball_collision_shape_validate(const BallCollisionShape2D* shape);
bool ball_collision_shape_aabb(const BallCollisionShape2D* shape, BallCollisionAabb2D* out_aabb);

bool ball_collision_aabb_validate(const BallCollisionAabb2D* aabb);
double ball_collision_aabb_width(const BallCollisionAabb2D* aabb);
double ball_collision_aabb_height(const BallCollisionAabb2D* aabb);

#endif
