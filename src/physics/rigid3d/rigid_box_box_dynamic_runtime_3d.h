#ifndef BALL_BOUNCE_RIGID_BOX_BOX_DYNAMIC_RUNTIME_3D_H
#define BALL_BOUNCE_RIGID_BOX_BOX_DYNAMIC_RUNTIME_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_body_3d.h"
#include "physics/rigid3d/rigid_rotating_dynamic_box_runtime_3d.h"

#define BALL_RIGID3D_BOX_BOX_DYNAMIC_SAMPLE_COUNT 5

typedef struct BallRigid3DBoxBoxDynamicContactSummary {
    int frame;
    int body_a_id;
    int body_b_id;
    BallCollisionVec3 contact_point_m;
    BallCollisionVec3 normal_from_b_to_a;
    BallCollisionVec3 offset_a_m;
    BallCollisionVec3 offset_b_m;
    double penetration_m;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double normal_impulse_kg_mps;
    BallCollisionVec3 angular_before_a_radps;
    BallCollisionVec3 angular_before_b_radps;
    BallCollisionVec3 angular_after_a_radps;
    BallCollisionVec3 angular_after_b_radps;
    BallCollisionVec3 angular_delta_a_radps;
    BallCollisionVec3 angular_delta_b_radps;
    int manifold_point_count;
    const char* feature_kind;
} BallRigid3DBoxBoxDynamicContactSummary;

typedef struct BallRigid3DBoxBoxDynamicRuntimeState {
    const char* profile_name;
    const char* coordinate_system;
    int frame;
    double dt_s;
    BallCollisionVec3 room_size_m;
    BallCollisionVec3 bounds_min_m;
    BallCollisionVec3 bounds_max_m;
    BallCollisionVec3 half_extents_a_m;
    BallCollisionVec3 half_extents_b_m;
    double restitution;
    int gravity_enabled;
    BallCollisionVec3 gravity_mps2;
    int box_box_contacts;
    int box_box_contact_frames;
    int box_box_response_events;
    int angular_response_events;
    int position_corrections;
    int containment_violations;
    double max_box_box_penetration_m;
    double total_box_box_normal_impulse_kg_mps;
    int latest_manifold_point_count;
    const char* latest_feature_kind;
    BallRigid3DRotatingDynamicBoxRuntimeState box_a_runtime;
    BallRigid3DRotatingDynamicBoxRuntimeState box_b_runtime;
    BallRigid3DBoxBoxDynamicContactSummary first_box_box_contact;
    BallRigid3DBoxBoxDynamicContactSummary last_box_box_contact;
} BallRigid3DBoxBoxDynamicRuntimeState;

typedef struct BallRigid3DBoxBoxDynamicRuntimeSample {
    int frame;
    BallCollisionVec3 box_a_position_m;
    BallCollisionVec3 box_b_position_m;
    BallCollisionVec3 box_a_velocity_mps;
    BallCollisionVec3 box_b_velocity_mps;
    BallCollisionVec3 box_a_angular_velocity_radps;
    BallCollisionVec3 box_b_angular_velocity_radps;
    BallCollisionQuat3D box_a_orientation;
    BallCollisionQuat3D box_b_orientation;
    double center_distance_m;
    double max_speed_mps;
} BallRigid3DBoxBoxDynamicRuntimeSample;

typedef struct BallRigid3DBoxBoxDynamicRuntimeSummary {
    const char* profile_name;
    const char* mode_name;
    const char* coordinate_system;
    int phase_runtime_loop;
    int phase_box_box_contacts;
    int phase_box_orientation_integration;
    int phase_box_wall_contacts;
    int phase_bounds_readback;
    int frames;
    double dt_s;
    int body_count;
    int dynamic_bodies;
    int static_faces;
    BallCollisionVec3 room_size_m;
    BallCollisionVec3 half_extents_a_m;
    BallCollisionVec3 half_extents_b_m;
    double restitution;
    int gravity_enabled;
    BallCollisionVec3 gravity_mps2;
    int box_box_contacts;
    int box_box_contact_frames;
    int box_box_response_events;
    int angular_response_events;
    int box_wall_contacts;
    int box_wall_response_events;
    int box_angular_wall_responses;
    int position_corrections;
    int containment_violations;
    double max_box_box_penetration_m;
    double total_box_box_normal_impulse_kg_mps;
    double final_center_distance_m;
    double final_max_speed_mps;
    double final_max_angular_speed_radps;
    double box_a_orientation_delta;
    double box_b_orientation_delta;
    int final_inside_bounds;
    int sample_count;
    int desktop_view_ready;
    int oriented_box_manifold_ready;
    int generalized_oriented_box_deferred;
    int random_scene_deferred;
    int stack_classifiers_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    BallRigidBody3D box_a_initial;
    BallRigidBody3D box_b_initial;
    BallRigidBody3D box_a_final;
    BallRigidBody3D box_b_final;
    BallRigid3DBoxBoxDynamicContactSummary first_box_box_contact;
    BallRigid3DBoxBoxDynamicContactSummary last_box_box_contact;
    BallRigid3DBoxBoxDynamicRuntimeSample samples[BALL_RIGID3D_BOX_BOX_DYNAMIC_SAMPLE_COUNT];
} BallRigid3DBoxBoxDynamicRuntimeSummary;

bool ball_rigid3d_box_box_dynamic_runtime_state_init(
    const char* profile_name,
    BallRigid3DBoxBoxDynamicRuntimeState* out_state);
bool ball_rigid3d_box_box_dynamic_runtime_state_step(BallRigid3DBoxBoxDynamicRuntimeState* state);
bool ball_rigid3d_box_box_dynamic_runtime_summary_init(
    const char* profile_name,
    BallRigid3DBoxBoxDynamicRuntimeSummary* out_summary);
bool ball_rigid3d_box_box_dynamic_runtime_summary_write(
    const BallRigid3DBoxBoxDynamicRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
