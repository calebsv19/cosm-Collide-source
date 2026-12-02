#ifndef BALL_BOUNCE_RIGID_MULTI_SCENE_INTERNAL_2D_H
#define BALL_BOUNCE_RIGID_MULTI_SCENE_INTERNAL_2D_H

#include "physics/rigid2d/rigid_multi_scene_2d.h"

bool ball_rigid_multi_scene_append(char* buffer, size_t buffer_size, size_t* offset, const char* format, ...);
bool ball_rigid_multi_scene_is_phase12_set(const char* set_name);
double ball_rigid_multi_scene_normalize_zero(double value);
int ball_rigid_multi_scene_polygon_vertices(BallCollisionVec2* out_vertices, int capacity);
bool ball_rigid_multi_scene_box_shape(BallCollisionShape2D* out_shape);
bool ball_rigid_multi_scene_polygon_shape(BallCollisionShape2D* out_shape);
bool ball_rigid_multi_scene_body_is_generated_compound(const BallRigidMultiSceneBodyDescriptor2D* body);
bool ball_rigid_multi_scene_body_shape(const BallRigidMultiSceneBodyDescriptor2D* body, BallCollisionShape2D* out_shape);
bool ball_rigid_multi_scene_compound_shape(
    const BallRigidMultiSceneBodyDescriptor2D* body,
    BallCollisionCompoundShape2D* out_shape);
bool ball_rigid_multi_scene_shape_vertices(
    const BallCollisionShape2D* shape,
    BallCollisionVec2* out_vertices,
    int capacity,
    int* out_vertex_count);
bool ball_rigid_multi_scene_contact_body_pair(
    BallRigidMultiSceneContactCensus2D* census,
    int pair_index,
    int body_a_index,
    int body_b_index);
bool ball_rigid_multi_scene_body_world_aabb_for_pose(
    const BallRigidMultiSceneBodyDescriptor2D* body,
    BallCollisionAabb2D* out_aabb);
bool ball_rigid_multi_scene_aabb_overlap(BallCollisionAabb2D a, BallCollisionAabb2D b);

#endif
