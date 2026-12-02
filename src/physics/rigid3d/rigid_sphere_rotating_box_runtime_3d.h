#ifndef BALL_BOUNCE_RIGID_SPHERE_ROTATING_BOX_RUNTIME_3D_H
#define BALL_BOUNCE_RIGID_SPHERE_ROTATING_BOX_RUNTIME_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_body_3d.h"
#include "physics/rigid3d/rigid_rotating_dynamic_box_runtime_3d.h"

#define BALL_RIGID3D_SPHERE_ROTATING_BOX_SAMPLE_COUNT 5

typedef struct BallRigid3DSphereRotatingBoxContactSummary {
    int frame;
    int sphere_body_id;
    int box_body_id;
    BallCollisionVec3 contact_point_m;
    BallCollisionVec3 normal_from_box_to_sphere;
    BallCollisionVec3 box_contact_offset_m;
    double penetration_m;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double normal_impulse_kg_mps;
    BallCollisionVec3 box_angular_before_radps;
    BallCollisionVec3 box_angular_after_radps;
    BallCollisionVec3 box_angular_delta_radps;
} BallRigid3DSphereRotatingBoxContactSummary;

typedef struct BallRigid3DSphereRotatingBoxRuntimeState {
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
    int sphere_box_contacts;
    int sphere_box_contact_frames;
    int sphere_box_response_events;
    int box_angular_response_events;
    int sphere_wall_contacts;
    int sphere_wall_response_events;
    int sphere_wall_contact_frames;
    int position_corrections;
    int containment_violations;
    double max_sphere_box_penetration_m;
    double total_sphere_box_normal_impulse_kg_mps;
    double total_sphere_wall_normal_impulse_kg_mps;
    BallRigidBody3D sphere_initial;
    BallRigidBody3D sphere;
    BallRigid3DRotatingDynamicBoxRuntimeState box_runtime;
    BallRigid3DSphereRotatingBoxContactSummary first_sphere_box_contact;
    BallRigid3DSphereRotatingBoxContactSummary last_sphere_box_contact;
} BallRigid3DSphereRotatingBoxRuntimeState;

typedef struct BallRigid3DSphereRotatingBoxRuntimeSample {
    int frame;
    BallCollisionVec3 sphere_position_m;
    BallCollisionVec3 sphere_velocity_mps;
    BallCollisionVec3 box_position_m;
    BallCollisionVec3 box_velocity_mps;
    BallCollisionVec3 box_angular_velocity_radps;
    BallCollisionQuat3D box_orientation;
    double sphere_box_clearance_m;
    double max_speed_mps;
} BallRigid3DSphereRotatingBoxRuntimeSample;

typedef struct BallRigid3DSphereRotatingBoxRuntimeSummary {
    const char* profile_name;
    const char* mode_name;
    const char* coordinate_system;
    int phase_runtime_loop;
    int phase_sphere_rotating_box_contacts;
    int phase_box_orientation_integration;
    int phase_box_wall_contacts;
    int phase_sphere_wall_contacts;
    int phase_bounds_readback;
    int frames;
    double dt_s;
    int body_count;
    int dynamic_bodies;
    int static_faces;
    BallCollisionVec3 room_size_m;
    double sphere_radius_m;
    BallCollisionVec3 box_half_extents_m;
    double restitution;
    int gravity_enabled;
    BallCollisionVec3 gravity_mps2;
    int gravity_integration_frames;
    int sphere_box_contacts;
    int sphere_box_contact_frames;
    int sphere_box_response_events;
    int box_angular_response_events;
    int sphere_wall_contacts;
    int sphere_wall_response_events;
    int sphere_wall_contact_frames;
    int box_wall_contacts;
    int box_wall_response_events;
    int box_angular_wall_responses;
    int position_corrections;
    int containment_violations;
    double max_sphere_box_penetration_m;
    double total_sphere_box_normal_impulse_kg_mps;
    double total_sphere_wall_normal_impulse_kg_mps;
    double final_sphere_box_clearance_m;
    double final_max_speed_mps;
    double final_box_angular_speed_radps;
    double box_orientation_delta;
    int final_inside_bounds;
    int sample_count;
    int desktop_view_ready;
    int dynamic_box_box_deferred;
    int generalized_oriented_box_deferred;
    int random_scene_deferred;
    int stack_classifiers_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    BallRigidBody3D sphere_initial;
    BallRigidBody3D sphere_final;
    BallRigidBody3D box_initial;
    BallRigidBody3D box_final;
    BallRigid3DSphereRotatingBoxContactSummary first_sphere_box_contact;
    BallRigid3DSphereRotatingBoxContactSummary last_sphere_box_contact;
    BallRigid3DSphereRotatingBoxRuntimeSample samples[BALL_RIGID3D_SPHERE_ROTATING_BOX_SAMPLE_COUNT];
} BallRigid3DSphereRotatingBoxRuntimeSummary;

bool ball_rigid3d_sphere_rotating_box_runtime_state_init(
    const char* profile_name,
    BallRigid3DSphereRotatingBoxRuntimeState* out_state);
bool ball_rigid3d_sphere_rotating_box_runtime_state_step(BallRigid3DSphereRotatingBoxRuntimeState* state);
bool ball_rigid3d_sphere_rotating_box_runtime_summary_init(
    const char* profile_name,
    BallRigid3DSphereRotatingBoxRuntimeSummary* out_summary);
bool ball_rigid3d_sphere_rotating_box_runtime_summary_write(
    const BallRigid3DSphereRotatingBoxRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
