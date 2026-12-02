#ifndef BALL_BOUNCE_RIGID_SPHERE_DYNAMIC_BOX_RUNTIME_3D_H
#define BALL_BOUNCE_RIGID_SPHERE_DYNAMIC_BOX_RUNTIME_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_body_3d.h"

#define BALL_RIGID3D_SPHERE_DYNAMIC_BOX_SAMPLE_COUNT 5

typedef struct BallRigid3DSphereDynamicBoxContactSummary {
    int frame;
    int sphere_body_id;
    int box_body_id;
    BallCollisionVec3 contact_point_m;
    BallCollisionVec3 normal;
    double penetration_m;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double normal_impulse_kg_mps;
} BallRigid3DSphereDynamicBoxContactSummary;

typedef struct BallRigid3DSphereDynamicBoxRuntimeState {
    const char* profile_name;
    const char* coordinate_system;
    int frame;
    double dt_s;
    BallCollisionVec3 room_size_m;
    BallCollisionVec3 bounds_min_m;
    BallCollisionVec3 bounds_max_m;
    double sphere_radius_m;
    BallCollisionVec3 box_half_extents_m;
    double restitution;
    int gravity_enabled;
    BallCollisionVec3 gravity_mps2;
    int gravity_integration_frames;
    int sphere_box_contacts;
    int sphere_box_contact_frames;
    int sphere_box_response_events;
    int wall_contacts;
    int wall_contact_frames;
    int wall_response_events;
    int position_corrections;
    int containment_violations;
    double max_sphere_box_penetration_m;
    double total_sphere_box_normal_impulse_kg_mps;
    double total_wall_normal_impulse_kg_mps;
    BallRigidBody3D sphere_initial;
    BallRigidBody3D box_initial;
    BallRigidBody3D sphere;
    BallRigidBody3D box;
    BallRigid3DSphereDynamicBoxContactSummary first_sphere_box_contact;
    BallRigid3DSphereDynamicBoxContactSummary last_sphere_box_contact;
} BallRigid3DSphereDynamicBoxRuntimeState;

typedef struct BallRigid3DSphereDynamicBoxRuntimeSample {
    int frame;
    BallCollisionVec3 sphere_position_m;
    BallCollisionVec3 sphere_velocity_mps;
    BallCollisionVec3 box_position_m;
    BallCollisionVec3 box_velocity_mps;
    double sphere_box_clearance_m;
    double max_speed_mps;
} BallRigid3DSphereDynamicBoxRuntimeSample;

typedef struct BallRigid3DSphereDynamicBoxRuntimeSummary {
    const char* profile_name;
    const char* mode_name;
    const char* coordinate_system;
    int phase_runtime_loop;
    int phase_sphere_box_contacts;
    int phase_wall_contacts;
    int phase_gravity_integration;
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
    BallCollisionVec3 box_half_extents_m;
    double restitution;
    int gravity_enabled;
    BallCollisionVec3 gravity_mps2;
    int gravity_integration_frames;
    int sphere_box_contacts;
    int sphere_box_contact_frames;
    int sphere_box_response_events;
    int wall_contacts;
    int wall_contact_frames;
    int wall_response_events;
    int position_corrections;
    int containment_violations;
    double max_sphere_box_penetration_m;
    double total_sphere_box_normal_impulse_kg_mps;
    double total_wall_normal_impulse_kg_mps;
    double final_sphere_box_clearance_m;
    double final_max_speed_mps;
    int final_inside_bounds;
    int sample_count;
    int desktop_view_ready;
    int box_box_deferred;
    int rotation_deferred;
    int oriented_boxes_deferred;
    int generalized_shapes_deferred;
    int random_scene_deferred;
    int stack_classifiers_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    BallRigidBody3D sphere_initial;
    BallRigidBody3D box_initial;
    BallRigidBody3D sphere_final;
    BallRigidBody3D box_final;
    BallRigid3DSphereDynamicBoxContactSummary first_sphere_box_contact;
    BallRigid3DSphereDynamicBoxContactSummary last_sphere_box_contact;
    BallRigid3DSphereDynamicBoxRuntimeSample samples[BALL_RIGID3D_SPHERE_DYNAMIC_BOX_SAMPLE_COUNT];
} BallRigid3DSphereDynamicBoxRuntimeSummary;

bool ball_rigid3d_sphere_dynamic_box_runtime_state_init(
    const char* profile_name,
    BallRigid3DSphereDynamicBoxRuntimeState* out_state);
bool ball_rigid3d_sphere_dynamic_box_runtime_state_step(BallRigid3DSphereDynamicBoxRuntimeState* state);
bool ball_rigid3d_sphere_dynamic_box_runtime_summary_init(
    const char* profile_name,
    BallRigid3DSphereDynamicBoxRuntimeSummary* out_summary);
bool ball_rigid3d_sphere_dynamic_box_runtime_summary_write(
    const BallRigid3DSphereDynamicBoxRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
