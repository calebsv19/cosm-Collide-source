#ifndef BALL_BOUNCE_COLLISION_CORE_ADAPTER_2D_H
#define BALL_BOUNCE_COLLISION_CORE_ADAPTER_2D_H

#include <stdbool.h>

#include "core_collision2d.h"
#include "physics/collision2d/collision_compound_2d.h"
#include "physics/collision2d/collision_contacts_2d.h"

CoreCollision2DVec2 ball_collision_core_adapter_to_core_vec2(BallCollisionVec2 value);
BallCollisionVec2 ball_collision_core_adapter_from_core_vec2(CoreCollision2DVec2 value);

CoreCollision2DShapeKind ball_collision_core_adapter_to_core_shape_kind(BallCollisionShapeKind2D kind);
BallCollisionShapeKind2D ball_collision_core_adapter_from_core_shape_kind(CoreCollision2DShapeKind kind);

bool ball_collision_core_adapter_shape_to_core(
    const BallCollisionShape2D* shape,
    CoreCollision2DShape* out_shape);
bool ball_collision_core_adapter_shape_from_core(
    const CoreCollision2DShape* shape,
    BallCollisionShape2D* out_shape);
bool ball_collision_core_adapter_aabb_to_core(
    const BallCollisionAabb2D* aabb,
    CoreCollision2DAabb* out_aabb);
bool ball_collision_core_adapter_aabb_from_core(
    const CoreCollision2DAabb* aabb,
    BallCollisionAabb2D* out_aabb);
bool ball_collision_core_adapter_compound_shape_to_core(
    const BallCollisionCompoundShape2D* shape,
    CoreCollision2DCompoundShape* out_shape);
bool ball_collision_core_adapter_compound_shape_from_core(
    const CoreCollision2DCompoundShape* shape,
    BallCollisionCompoundShape2D* out_shape);
bool ball_collision_core_adapter_compound_shape_aabb(
    const BallCollisionCompoundShape2D* shape,
    BallCollisionAabb2D* out_aabb);
bool ball_collision_core_adapter_compound_mass_properties(
    const BallCollisionCompoundShape2D* shape,
    double density_kg_per_m2,
    BallCollisionCompoundMassProperties2D* out_properties);
bool ball_collision_core_adapter_manifold_from_core(
    const CoreCollision2DManifold* manifold,
    BallContactManifold2D* out_manifold);

bool ball_collision_core_adapter_shape_aabb(
    const BallCollisionShape2D* shape,
    BallCollisionAabb2D* out_aabb);
int ball_collision_core_adapter_contact_circle_circle(
    int body_a_id,
    int body_b_id,
    BallCollisionVec2 center_a_m,
    double radius_a_m,
    BallCollisionVec2 center_b_m,
    double radius_b_m,
    BallContactManifold2D* out_manifold);
int ball_collision_core_adapter_contact_box_box_axis_aligned(
    int body_a_id,
    int body_b_id,
    BallCollisionVec2 center_a_m,
    double half_width_a_m,
    double half_height_a_m,
    BallCollisionVec2 center_b_m,
    double half_width_b_m,
    double half_height_b_m,
    BallContactManifold2D* out_manifold);
int ball_collision_core_adapter_contact_convex_polygon_polygon(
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

#endif
