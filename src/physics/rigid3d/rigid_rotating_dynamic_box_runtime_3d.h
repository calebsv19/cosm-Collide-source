#ifndef BALL_BOUNCE_RIGID_ROTATING_DYNAMIC_BOX_RUNTIME_3D_H
#define BALL_BOUNCE_RIGID_ROTATING_DYNAMIC_BOX_RUNTIME_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_body_3d.h"

#define BALL_RIGID3D_ROTATING_DYNAMIC_BOX_SAMPLE_COUNT 5

typedef struct BallRigid3DRotatingDynamicBoxWallContactSummary {
    int frame;
    int body_id;
    const char* face_name;
    BallCollisionVec3 normal;
    BallCollisionVec3 contact_point_m;
    BallCollisionVec3 contact_offset_m;
    double penetration_m;
    BallCollisionVec3 velocity_after_mps;
    BallCollisionVec3 angular_before_radps;
    BallCollisionVec3 angular_after_radps;
    BallCollisionVec3 angular_delta_radps;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double effective_mass_kg;
    double normal_impulse_kg_mps;
    double tangential_damping_impulse_kg_mps;
    double restitution_used;
} BallRigid3DRotatingDynamicBoxWallContactSummary;

typedef struct BallRigid3DRotatingDynamicBoxRuntimeState {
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
    int angular_response_events;
    int orientation_integration_frames;
    int containment_violations;
    int multi_face_contact_frames;
    int edge_contact_frames;
    int corner_contact_frames;
    int jitter_candidate_frames;
    int tangent_damping_events;
    int angular_damping_events;
    int max_faces_per_contact_frame;
    int face_contacts[6];
    double max_wall_penetration_m;
    double total_wall_normal_impulse_kg_mps;
    double total_tangent_damping_impulse_kg_mps;
    double max_angular_speed_radps;
    double max_orientation_vector_length;
    BallRigidBody3D body_initial;
    BallRigidBody3D body;
    BallRigid3DRotatingDynamicBoxWallContactSummary first_wall_contact;
    BallRigid3DRotatingDynamicBoxWallContactSummary last_wall_contact;
} BallRigid3DRotatingDynamicBoxRuntimeState;

typedef struct BallRigid3DRotatingDynamicBoxRuntimeSample {
    int frame;
    BallCollisionVec3 position_m;
    BallCollisionVec3 velocity_mps;
    BallCollisionVec3 angular_velocity_radps;
    BallCollisionQuat3D orientation;
    double min_corner_clearance_m;
    double max_angular_speed_radps;
} BallRigid3DRotatingDynamicBoxRuntimeSample;

typedef struct BallRigid3DRotatingDynamicBoxRuntimeSummary {
    const char* profile_name;
    const char* mode_name;
    const char* coordinate_system;
    int phase_runtime_loop;
    int phase_orientation_integration;
    int phase_box_wall_contacts;
    int phase_angular_impulse;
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
    int angular_response_events;
    int orientation_integration_frames;
    int containment_violations;
    int multi_face_contact_frames;
    int edge_contact_frames;
    int corner_contact_frames;
    int jitter_candidate_frames;
    int tangent_damping_events;
    int angular_damping_events;
    int max_faces_per_contact_frame;
    int face_contacts[6];
    int distinct_wall_faces;
    int axis_coverage;
    double max_wall_penetration_m;
    double total_wall_normal_impulse_kg_mps;
    double total_tangent_damping_impulse_kg_mps;
    double final_min_corner_clearance_m;
    double final_speed_mps;
    double final_angular_speed_radps;
    double max_angular_speed_radps;
    double orientation_vector_delta;
    int final_inside_bounds;
    int sample_count;
    int desktop_view_ready;
    int sphere_contacts_deferred;
    int box_box_deferred;
    int oriented_box_collision_deferred;
    int generalized_shapes_deferred;
    int random_scene_deferred;
    int stack_classifiers_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    BallRigidBody3D body_initial;
    BallRigidBody3D body_final;
    BallRigid3DRotatingDynamicBoxWallContactSummary first_wall_contact;
    BallRigid3DRotatingDynamicBoxWallContactSummary last_wall_contact;
    BallRigid3DRotatingDynamicBoxRuntimeSample samples[BALL_RIGID3D_ROTATING_DYNAMIC_BOX_SAMPLE_COUNT];
} BallRigid3DRotatingDynamicBoxRuntimeSummary;

bool ball_rigid3d_rotating_dynamic_box_runtime_state_init(
    const char* profile_name,
    BallRigid3DRotatingDynamicBoxRuntimeState* out_state);
bool ball_rigid3d_rotating_dynamic_box_runtime_state_step(BallRigid3DRotatingDynamicBoxRuntimeState* state);
bool ball_rigid3d_rotating_dynamic_box_runtime_summary_init(
    const char* profile_name,
    BallRigid3DRotatingDynamicBoxRuntimeSummary* out_summary);
bool ball_rigid3d_rotating_dynamic_box_runtime_summary_write(
    const BallRigid3DRotatingDynamicBoxRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
