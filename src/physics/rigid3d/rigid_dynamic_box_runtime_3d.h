#ifndef BALL_BOUNCE_RIGID_DYNAMIC_BOX_RUNTIME_3D_H
#define BALL_BOUNCE_RIGID_DYNAMIC_BOX_RUNTIME_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_body_3d.h"

#define BALL_RIGID3D_DYNAMIC_BOX_SAMPLE_COUNT 5

typedef struct BallRigid3DDynamicBoxWallContactSummary {
    int frame;
    int body_id;
    const char* face_name;
    BallCollisionVec3 normal;
    double penetration_m;
    BallCollisionVec3 position_after_m;
    BallCollisionVec3 velocity_after_mps;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double normal_impulse_kg_mps;
} BallRigid3DDynamicBoxWallContactSummary;

typedef struct BallRigid3DDynamicBoxRuntimeState {
    const char* profile_name;
    const char* coordinate_system;
    int frame;
    double dt_s;
    BallCollisionVec3 room_size_m;
    BallCollisionVec3 bounds_min_m;
    BallCollisionVec3 bounds_max_m;
    BallCollisionVec3 half_extents_m;
    double restitution;
    int gravity_enabled;
    BallCollisionVec3 gravity_mps2;
    int gravity_integration_frames;
    int wall_contacts;
    int wall_contact_frames;
    int wall_response_events;
    int position_corrections;
    int containment_violations;
    int face_contacts[6];
    double max_wall_penetration_m;
    double total_wall_normal_impulse_kg_mps;
    BallRigidBody3D body_initial;
    BallRigidBody3D body;
    BallRigid3DDynamicBoxWallContactSummary first_wall_contact;
    BallRigid3DDynamicBoxWallContactSummary last_wall_contact;
} BallRigid3DDynamicBoxRuntimeState;

typedef struct BallRigid3DDynamicBoxRuntimeSample {
    int frame;
    BallCollisionVec3 position_m;
    BallCollisionVec3 velocity_mps;
    double min_clearance_m;
    double speed_mps;
} BallRigid3DDynamicBoxRuntimeSample;

typedef struct BallRigid3DDynamicBoxRuntimeSummary {
    const char* profile_name;
    const char* mode_name;
    const char* coordinate_system;
    int phase_runtime_loop;
    int phase_box_wall_contacts;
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
    BallCollisionVec3 half_extents_m;
    double restitution;
    int gravity_enabled;
    BallCollisionVec3 gravity_mps2;
    int gravity_integration_frames;
    int wall_contacts;
    int wall_contact_frames;
    int wall_response_events;
    int position_corrections;
    int containment_violations;
    int face_contacts[6];
    int distinct_wall_faces;
    int axis_coverage;
    double max_wall_penetration_m;
    double total_wall_normal_impulse_kg_mps;
    double final_min_clearance_m;
    double final_speed_mps;
    int final_inside_bounds;
    int sample_count;
    int desktop_view_ready;
    int sphere_contacts_deferred;
    int box_box_deferred;
    int rotation_deferred;
    int oriented_boxes_deferred;
    int generalized_shapes_deferred;
    int random_scene_deferred;
    int stack_classifiers_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    BallRigidBody3D body_initial;
    BallRigidBody3D body_final;
    BallRigid3DDynamicBoxWallContactSummary first_wall_contact;
    BallRigid3DDynamicBoxWallContactSummary last_wall_contact;
    BallRigid3DDynamicBoxRuntimeSample samples[BALL_RIGID3D_DYNAMIC_BOX_SAMPLE_COUNT];
} BallRigid3DDynamicBoxRuntimeSummary;

bool ball_rigid3d_dynamic_box_runtime_state_init(
    const char* profile_name,
    BallRigid3DDynamicBoxRuntimeState* out_state);
bool ball_rigid3d_dynamic_box_runtime_state_step(BallRigid3DDynamicBoxRuntimeState* state);
bool ball_rigid3d_dynamic_box_runtime_summary_init(
    const char* profile_name,
    BallRigid3DDynamicBoxRuntimeSummary* out_summary);
bool ball_rigid3d_dynamic_box_runtime_summary_write(
    const BallRigid3DDynamicBoxRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
