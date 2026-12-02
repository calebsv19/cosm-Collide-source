#ifndef BALL_BOUNCE_RIGID_RUNTIME_3D_H
#define BALL_BOUNCE_RIGID_RUNTIME_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_contact_solver_3d.h"

typedef struct BallRigid3DRuntimeStepSummary {
    const char* profile_name;
    const char* mode_name;
    const char* coordinate_system;
    int phase_contact_generation;
    int phase_contact_world;
    int phase_solver_response;
    int phase_velocity_integration;
    int phase_position_integration;
    int phase_runtime_readback;
    int frames;
    double dt_s;
    int body_count;
    int dynamic_bodies;
    int static_bodies;
    int contacts;
    int solver_points;
    int response_applied_frames;
    int same_frame_response_frames;
    int position_integrated_frames;
    int position_correction_deferred;
    int random_scene_deferred;
    int sdl_deferred;
    int artifact_static_fixture_only;
    int stack_classifiers_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    double signed_distance_before_m;
    double signed_distance_after_m;
    double overlap_before_m;
    double overlap_after_m;
    double overlap_reduction_m;
    BallRigid3DSolverResponseSummary solver_response;
    BallRigidBody3D body_before;
    BallRigidBody3D body_after_solve;
    BallRigidBody3D body_after_step;
    BallCollisionVec3 position_delta_m;
} BallRigid3DRuntimeStepSummary;

typedef struct BallRigid3DBoundedBoxContactSummary {
    int frame;
    const char* face_name;
    BallCollisionVec3 normal;
    BallCollisionVec3 position_m;
    BallCollisionVec3 velocity_after_mps;
    double penetration_m;
    double normal_impulse_kg_mps;
} BallRigid3DBoundedBoxContactSummary;

typedef struct BallRigid3DBoundedBoxRuntimeState {
    const char* profile_name;
    const char* coordinate_system;
    int frame;
    double dt_s;
    BallCollisionVec3 room_size_m;
    BallCollisionVec3 bounds_min_m;
    BallCollisionVec3 bounds_max_m;
    double sphere_radius_m;
    double restitution;
    int contacts;
    int contact_frames;
    int velocity_reflection_frames;
    int position_corrections;
    int containment_violations;
    int face_contacts[6];
    double max_penetration_m;
    double total_normal_impulse_kg_mps;
    BallRigidBody3D body_initial;
    BallRigidBody3D body;
    BallRigid3DBoundedBoxContactSummary first_contact;
    BallRigid3DBoundedBoxContactSummary last_contact;
} BallRigid3DBoundedBoxRuntimeState;

typedef struct BallRigid3DBoundedBoxRuntimeSummary {
    const char* profile_name;
    const char* mode_name;
    const char* coordinate_system;
    int phase_runtime_loop;
    int phase_sphere_plane_contacts;
    int phase_velocity_reflection;
    int phase_position_correction;
    int phase_bounds_readback;
    int frames;
    double dt_s;
    int body_count;
    int dynamic_bodies;
    int static_faces;
    BallCollisionVec3 room_size_m;
    BallCollisionVec3 bounds_min_m;
    BallCollisionVec3 bounds_max_m;
    double sphere_radius_m;
    double restitution;
    int contacts;
    int contact_frames;
    int velocity_reflection_frames;
    int position_corrections;
    int containment_violations;
    int face_contacts[6];
    double max_penetration_m;
    double total_normal_impulse_kg_mps;
    double final_min_clearance_m;
    int final_inside_bounds;
    int random_scene_deferred;
    int sdl_deferred;
    int artifact_deferred;
    int two_sphere_deferred;
    int generalized_shapes_deferred;
    int stack_classifiers_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    BallRigidBody3D body_initial;
    BallRigidBody3D body_final;
    BallRigid3DBoundedBoxContactSummary first_contact;
    BallRigid3DBoundedBoxContactSummary last_contact;
} BallRigid3DBoundedBoxRuntimeSummary;

typedef struct BallRigid3DTwoSphereRuntimeContactSummary {
    int frame;
    int body_a_id;
    int body_b_id;
    BallCollisionVec3 contact_point_m;
    BallCollisionVec3 normal;
    double penetration_m;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double normal_impulse_kg_mps;
    BallCollisionVec3 body_a_velocity_after_mps;
    BallCollisionVec3 body_b_velocity_after_mps;
} BallRigid3DTwoSphereRuntimeContactSummary;

typedef struct BallRigid3DTwoSphereRuntimeState {
    const char* profile_name;
    const char* coordinate_system;
    int frame;
    double dt_s;
    BallCollisionVec3 room_size_m;
    BallCollisionVec3 bounds_min_m;
    BallCollisionVec3 bounds_max_m;
    double sphere_radius_m;
    double restitution;
    int gravity_enabled;
    BallCollisionVec3 gravity_mps2;
    int gravity_integration_frames;
    int sphere_contacts;
    int sphere_contact_frames;
    int sphere_response_frames;
    int wall_contacts;
    int wall_contact_frames;
    int wall_response_frames;
    int position_corrections;
    int containment_violations;
    double max_sphere_penetration_m;
    double total_sphere_normal_impulse_kg_mps;
    double total_wall_normal_impulse_kg_mps;
    BallRigidBody3D body_a_initial;
    BallRigidBody3D body_b_initial;
    BallRigidBody3D body_a;
    BallRigidBody3D body_b;
    BallRigid3DTwoSphereRuntimeContactSummary first_sphere_contact;
    BallRigid3DTwoSphereRuntimeContactSummary last_sphere_contact;
} BallRigid3DTwoSphereRuntimeState;

typedef struct BallRigid3DTwoSphereRuntimeSample {
    int frame;
    BallCollisionVec3 body_a_position_m;
    BallCollisionVec3 body_b_position_m;
    BallCollisionVec3 body_a_velocity_mps;
    BallCollisionVec3 body_b_velocity_mps;
    double center_distance_m;
} BallRigid3DTwoSphereRuntimeSample;

typedef struct BallRigid3DTwoSphereRuntimeSummary {
    const char* profile_name;
    const char* mode_name;
    const char* coordinate_system;
    int phase_runtime_loop;
    int phase_sphere_sphere_contact;
    int phase_sphere_sphere_response;
    int phase_wall_contacts;
    int phase_bounds_readback;
    int frames;
    double dt_s;
    int body_count;
    int dynamic_bodies;
    int static_faces;
    BallCollisionVec3 room_size_m;
    BallCollisionVec3 bounds_min_m;
    BallCollisionVec3 bounds_max_m;
    double sphere_radius_m;
    double restitution;
    int gravity_enabled;
    BallCollisionVec3 gravity_mps2;
    int gravity_integration_frames;
    int sphere_contacts;
    int sphere_contact_frames;
    int sphere_response_frames;
    int wall_contacts;
    int wall_contact_frames;
    int wall_response_frames;
    int position_corrections;
    int containment_violations;
    double max_sphere_penetration_m;
    double total_sphere_normal_impulse_kg_mps;
    double total_wall_normal_impulse_kg_mps;
    double final_center_distance_m;
    int final_inside_bounds;
    int sample_count;
    int desktop_view_ready;
    int generalized_shapes_deferred;
    int random_scene_deferred;
    int stack_classifiers_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    BallRigidBody3D body_a_initial;
    BallRigidBody3D body_b_initial;
    BallRigidBody3D body_a_final;
    BallRigidBody3D body_b_final;
    BallRigid3DTwoSphereRuntimeContactSummary first_sphere_contact;
    BallRigid3DTwoSphereRuntimeContactSummary last_sphere_contact;
    BallRigid3DTwoSphereRuntimeSample samples[5];
} BallRigid3DTwoSphereRuntimeSummary;

bool ball_rigid3d_runtime_step_summary_init(
    const char* profile_name,
    BallRigid3DRuntimeStepSummary* out_summary);

bool ball_rigid3d_runtime_step_summary_write(
    const BallRigid3DRuntimeStepSummary* summary,
    char* buffer,
    size_t buffer_size);

bool ball_rigid3d_bounded_box_runtime_state_init(
    const char* profile_name,
    BallRigid3DBoundedBoxRuntimeState* out_state);

bool ball_rigid3d_bounded_box_runtime_state_step(BallRigid3DBoundedBoxRuntimeState* state);

bool ball_rigid3d_bounded_box_runtime_summary_init(
    const char* profile_name,
    BallRigid3DBoundedBoxRuntimeSummary* out_summary);

bool ball_rigid3d_bounded_box_runtime_summary_write(
    const BallRigid3DBoundedBoxRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size);

bool ball_rigid3d_two_sphere_runtime_state_init(
    const char* profile_name,
    BallRigid3DTwoSphereRuntimeState* out_state);

bool ball_rigid3d_two_sphere_runtime_state_step(BallRigid3DTwoSphereRuntimeState* state);

bool ball_rigid3d_two_sphere_runtime_summary_init(
    const char* profile_name,
    BallRigid3DTwoSphereRuntimeSummary* out_summary);

bool ball_rigid3d_two_sphere_runtime_summary_write(
    const BallRigid3DTwoSphereRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
