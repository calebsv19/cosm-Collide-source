#ifndef BALL_BOUNCE_RIGID_MIXED_SHAPE_RUNTIME_3D_H
#define BALL_BOUNCE_RIGID_MIXED_SHAPE_RUNTIME_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_body_3d.h"

#define BALL_RIGID3D_MIXED_SHAPE_MAX_SPHERES 3
#define BALL_RIGID3D_MIXED_SHAPE_SAMPLE_COUNT 5
#define BALL_RIGID3D_MIXED_SHAPE_FACE_COUNT 6

typedef struct BallRigid3DMixedShapeContactSummary {
    int frame;
    int body_a_id;
    int body_b_id;
    BallCollisionVec3 contact_point_m;
    BallCollisionVec3 normal;
    double penetration_m;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double normal_impulse_kg_mps;
} BallRigid3DMixedShapeContactSummary;

typedef struct BallRigid3DMixedShapeRuntimeState {
    const char* profile_name;
    const char* coordinate_system;
    int frame;
    double dt_s;
    BallCollisionVec3 room_size_m;
    BallCollisionVec3 bounds_min_m;
    BallCollisionVec3 bounds_max_m;
    double sphere_radius_m;
    double restitution;
    int sphere_count;
    int gravity_enabled;
    BallCollisionVec3 gravity_mps2;
    int gravity_integration_frames;
    int sphere_sphere_contacts;
    int sphere_sphere_contact_frames;
    int sphere_sphere_response_events;
    int sphere_box_contacts;
    int sphere_box_contact_frames;
    int sphere_box_response_events;
    int sphere_box_face_contacts[BALL_RIGID3D_MIXED_SHAPE_FACE_COUNT];
    int sphere_box_distinct_faces;
    int sphere_box_axis_coverage_count;
    int wall_contacts;
    int wall_contact_frames;
    int wall_response_events;
    int position_corrections;
    int containment_violations;
    int post_solve_obstacle_overlap_frames;
    int center_inside_obstacle_frames;
    double max_sphere_sphere_penetration_m;
    double max_sphere_box_penetration_m;
    double max_post_solve_obstacle_overlap_m;
    double total_sphere_sphere_normal_impulse_kg_mps;
    double total_sphere_box_normal_impulse_kg_mps;
    double total_wall_normal_impulse_kg_mps;
    BallRigidBody3D spheres_initial[BALL_RIGID3D_MIXED_SHAPE_MAX_SPHERES];
    BallRigidBody3D spheres[BALL_RIGID3D_MIXED_SHAPE_MAX_SPHERES];
    BallRigidBody3D obstacle_box;
    BallRigid3DMixedShapeContactSummary first_sphere_box_contact;
    BallRigid3DMixedShapeContactSummary last_sphere_box_contact;
} BallRigid3DMixedShapeRuntimeState;

typedef struct BallRigid3DMixedShapeRuntimeSample {
    int frame;
    BallCollisionVec3 positions_m[BALL_RIGID3D_MIXED_SHAPE_MAX_SPHERES];
    BallCollisionVec3 velocities_mps[BALL_RIGID3D_MIXED_SHAPE_MAX_SPHERES];
    double min_obstacle_clearance_m;
    double max_speed_mps;
} BallRigid3DMixedShapeRuntimeSample;

typedef struct BallRigid3DMixedShapeRuntimeSummary {
    const char* profile_name;
    const char* mode_name;
    const char* coordinate_system;
    int phase_runtime_loop;
    int phase_sphere_sphere_contacts;
    int phase_sphere_box_contacts;
    int phase_wall_contacts;
    int phase_gravity_integration;
    int phase_bounds_readback;
    int frames;
    double dt_s;
    int body_count;
    int dynamic_bodies;
    int static_boxes;
    int static_faces;
    BallCollisionVec3 room_size_m;
    BallCollisionVec3 bounds_min_m;
    BallCollisionVec3 bounds_max_m;
    double sphere_radius_m;
    double restitution;
    int gravity_enabled;
    BallCollisionVec3 gravity_mps2;
    int gravity_integration_frames;
    int sphere_sphere_contacts;
    int sphere_sphere_contact_frames;
    int sphere_sphere_response_events;
    int sphere_box_contacts;
    int sphere_box_contact_frames;
    int sphere_box_response_events;
    int sphere_box_face_contacts[BALL_RIGID3D_MIXED_SHAPE_FACE_COUNT];
    int sphere_box_distinct_faces;
    int sphere_box_axis_coverage_count;
    int wall_contacts;
    int wall_contact_frames;
    int wall_response_events;
    int position_corrections;
    int containment_violations;
    int post_solve_obstacle_overlap_frames;
    int center_inside_obstacle_frames;
    double max_sphere_sphere_penetration_m;
    double max_sphere_box_penetration_m;
    double max_post_solve_obstacle_overlap_m;
    double total_sphere_sphere_normal_impulse_kg_mps;
    double total_sphere_box_normal_impulse_kg_mps;
    double total_wall_normal_impulse_kg_mps;
    double final_min_obstacle_clearance_m;
    double final_max_speed_mps;
    int final_inside_bounds;
    int sample_count;
    int desktop_view_ready;
    int dynamic_boxes_deferred;
    int oriented_boxes_deferred;
    int generalized_shapes_deferred;
    int random_scene_deferred;
    int stack_classifiers_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    BallRigidBody3D spheres_initial[BALL_RIGID3D_MIXED_SHAPE_MAX_SPHERES];
    BallRigidBody3D spheres_final[BALL_RIGID3D_MIXED_SHAPE_MAX_SPHERES];
    BallRigidBody3D obstacle_box;
    BallRigid3DMixedShapeContactSummary first_sphere_box_contact;
    BallRigid3DMixedShapeContactSummary last_sphere_box_contact;
    BallRigid3DMixedShapeRuntimeSample samples[BALL_RIGID3D_MIXED_SHAPE_SAMPLE_COUNT];
} BallRigid3DMixedShapeRuntimeSummary;

bool ball_rigid3d_mixed_shape_runtime_state_init(
    const char* profile_name,
    BallRigid3DMixedShapeRuntimeState* out_state);
bool ball_rigid3d_mixed_shape_runtime_state_step(BallRigid3DMixedShapeRuntimeState* state);
bool ball_rigid3d_mixed_shape_runtime_summary_init(
    const char* profile_name,
    BallRigid3DMixedShapeRuntimeSummary* out_summary);
bool ball_rigid3d_mixed_shape_runtime_summary_write(
    const BallRigid3DMixedShapeRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
