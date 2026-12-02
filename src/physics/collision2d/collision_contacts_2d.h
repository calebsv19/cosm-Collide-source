#ifndef BALL_BOUNCE_COLLISION_CONTACTS_2D_H
#define BALL_BOUNCE_COLLISION_CONTACTS_2D_H

#include "physics/collision2d/collision_manifold_2d.h"

enum {
    BALL_ROOM_WALL_LEFT = 0,
    BALL_ROOM_WALL_RIGHT = 1,
    BALL_ROOM_WALL_FLOOR = 2,
    BALL_ROOM_WALL_CEILING = 3,
    BALL_ROOM_WALL_COUNT = 4
};

int ball_contact_circle_room_walls(
    int circle_body_id,
    int wall_body_id_base,
    BallCollisionVec2 circle_center_m,
    double circle_radius_m,
    double room_width_m,
    double room_height_m,
    BallContactManifold2D* out_manifolds,
    int manifold_capacity);

int ball_contact_circle_circle(
    int body_a_id,
    int body_b_id,
    BallCollisionVec2 center_a_m,
    double radius_a_m,
    BallCollisionVec2 center_b_m,
    double radius_b_m,
    BallContactManifold2D* out_manifold);

int ball_contact_box_floor(
    int box_body_id,
    int floor_body_id,
    BallCollisionVec2 box_center_m,
    double box_half_width_m,
    double box_half_height_m,
    double floor_y_m,
    BallContactManifold2D* out_manifold);

int ball_contact_box_box_axis_aligned(
    int body_a_id,
    int body_b_id,
    BallCollisionVec2 center_a_m,
    double half_width_a_m,
    double half_height_a_m,
    BallCollisionVec2 center_b_m,
    double half_width_b_m,
    double half_height_b_m,
    BallContactManifold2D* out_manifold);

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
    BallContactManifold2D* out_manifold);

int ball_contact_box_room_walls(
    int box_body_id,
    int wall_body_id_base,
    BallCollisionVec2 box_center_m,
    double box_half_width_m,
    double box_half_height_m,
    double room_width_m,
    double room_height_m,
    BallContactManifold2D* out_manifolds,
    int manifold_capacity);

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
    int manifold_capacity);

#endif
