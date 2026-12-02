#ifndef BALL_BOUNCE_COLLISION_GEOMETRY_2D_H
#define BALL_BOUNCE_COLLISION_GEOMETRY_2D_H

#include "physics/collision2d/collision_shapes_2d.h"

#include <stdbool.h>
#include <stddef.h>

typedef struct BallCollisionProjection2D {
    double min;
    double max;
} BallCollisionProjection2D;

BallCollisionVec2 ball_collision_geometry_vec2_add(BallCollisionVec2 lhs, BallCollisionVec2 rhs);
BallCollisionVec2 ball_collision_geometry_vec2_sub(BallCollisionVec2 lhs, BallCollisionVec2 rhs);
BallCollisionVec2 ball_collision_geometry_vec2_scale(BallCollisionVec2 value, double scale);
double ball_collision_geometry_vec2_dot(BallCollisionVec2 lhs, BallCollisionVec2 rhs);
double ball_collision_geometry_vec2_cross(BallCollisionVec2 lhs, BallCollisionVec2 rhs);
double ball_collision_geometry_vec2_length(BallCollisionVec2 value);
bool ball_collision_geometry_vec2_normalize(BallCollisionVec2 value, BallCollisionVec2* out_normalized);

BallCollisionVec2 ball_collision_geometry_rotate(BallCollisionVec2 point, double angle_rad);
BallCollisionVec2 ball_collision_geometry_transform_point(
    BallCollisionVec2 local_point,
    BallCollisionVec2 position_m,
    double angle_rad);
int ball_collision_geometry_transform_polygon(
    const BallCollisionVec2* local_vertices,
    int vertex_count,
    BallCollisionVec2 position_m,
    double angle_rad,
    BallCollisionVec2* out_world_vertices,
    int world_vertex_capacity);

double ball_collision_geometry_polygon_signed_area(const BallCollisionVec2* vertices, int vertex_count);
double ball_collision_geometry_polygon_area(const BallCollisionVec2* vertices, int vertex_count);
bool ball_collision_geometry_polygon_centroid(
    const BallCollisionVec2* vertices,
    int vertex_count,
    BallCollisionVec2* out_centroid);
bool ball_collision_geometry_polygon_is_convex(const BallCollisionVec2* vertices, int vertex_count);
bool ball_collision_geometry_polygon_edge_left_normal(
    const BallCollisionVec2* vertices,
    int vertex_count,
    int edge_index,
    BallCollisionVec2* out_normal);
bool ball_collision_geometry_project_points(
    const BallCollisionVec2* vertices,
    int vertex_count,
    BallCollisionVec2 axis,
    BallCollisionProjection2D* out_projection);

bool ball_collision_geometry_write_polygon_summary(
    const BallCollisionVec2* vertices,
    int vertex_count,
    char* buffer,
    size_t buffer_size);
bool ball_collision_geometry_write_projection_summary(
    BallCollisionProjection2D projection,
    char* buffer,
    size_t buffer_size);

#endif
