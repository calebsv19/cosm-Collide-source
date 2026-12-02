#ifndef BALL_BOUNCE_RIGID_MULTI_SPHERE_RUNTIME_3D_H
#define BALL_BOUNCE_RIGID_MULTI_SPHERE_RUNTIME_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_body_3d.h"

#define BALL_RIGID3D_MULTI_SPHERE_MAX_BODIES 4
#define BALL_RIGID3D_MULTI_SPHERE_SAMPLE_COUNT 5

typedef struct BallRigid3DMultiSphereContactSummary {
    int frame;
    int body_a_id;
    int body_b_id;
    BallCollisionVec3 contact_point_m;
    BallCollisionVec3 normal;
    double penetration_m;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double normal_impulse_kg_mps;
} BallRigid3DMultiSphereContactSummary;

typedef struct BallRigid3DMultiSphereRuntimeState {
    const char* profile_name;
    const char* coordinate_system;
    int frame;
    double dt_s;
    BallCollisionVec3 room_size_m;
    BallCollisionVec3 bounds_min_m;
    BallCollisionVec3 bounds_max_m;
    double sphere_radius_m;
    double restitution;
    int body_count;
    int gravity_enabled;
    BallCollisionVec3 gravity_mps2;
    int gravity_integration_frames;
    int sphere_contacts;
    int sphere_contact_frames;
    int sphere_response_events;
    int sphere_contact_pair_mask;
    int distinct_sphere_contact_pairs;
    int wall_contacts;
    int wall_contact_frames;
    int wall_response_events;
    int position_corrections;
    int containment_violations;
    double max_sphere_penetration_m;
    double total_sphere_normal_impulse_kg_mps;
    double total_wall_normal_impulse_kg_mps;
    BallRigidBody3D bodies_initial[BALL_RIGID3D_MULTI_SPHERE_MAX_BODIES];
    BallRigidBody3D bodies[BALL_RIGID3D_MULTI_SPHERE_MAX_BODIES];
    BallRigid3DMultiSphereContactSummary first_sphere_contact;
    BallRigid3DMultiSphereContactSummary last_sphere_contact;
} BallRigid3DMultiSphereRuntimeState;

typedef struct BallRigid3DMultiSphereRuntimeSample {
    int frame;
    BallCollisionVec3 positions_m[BALL_RIGID3D_MULTI_SPHERE_MAX_BODIES];
    BallCollisionVec3 velocities_mps[BALL_RIGID3D_MULTI_SPHERE_MAX_BODIES];
    double min_center_distance_m;
    double max_speed_mps;
} BallRigid3DMultiSphereRuntimeSample;

typedef struct BallRigid3DMultiSphereRuntimeSummary {
    const char* profile_name;
    const char* mode_name;
    const char* coordinate_system;
    int phase_runtime_loop;
    int phase_sphere_sphere_contacts;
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
    double restitution;
    int gravity_enabled;
    BallCollisionVec3 gravity_mps2;
    int gravity_integration_frames;
    int sphere_contacts;
    int sphere_contact_frames;
    int sphere_response_events;
    int distinct_sphere_contact_pairs;
    int wall_contacts;
    int wall_contact_frames;
    int wall_response_events;
    int position_corrections;
    int containment_violations;
    double max_sphere_penetration_m;
    double total_sphere_normal_impulse_kg_mps;
    double total_wall_normal_impulse_kg_mps;
    double final_min_center_distance_m;
    double final_max_speed_mps;
    int final_inside_bounds;
    int sample_count;
    int desktop_view_ready;
    int generalized_shapes_deferred;
    int random_scene_deferred;
    int stack_classifiers_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    BallRigidBody3D bodies_initial[BALL_RIGID3D_MULTI_SPHERE_MAX_BODIES];
    BallRigidBody3D bodies_final[BALL_RIGID3D_MULTI_SPHERE_MAX_BODIES];
    BallRigid3DMultiSphereContactSummary first_sphere_contact;
    BallRigid3DMultiSphereContactSummary last_sphere_contact;
    BallRigid3DMultiSphereRuntimeSample samples[BALL_RIGID3D_MULTI_SPHERE_SAMPLE_COUNT];
} BallRigid3DMultiSphereRuntimeSummary;

bool ball_rigid3d_multi_sphere_runtime_state_init(
    const char* profile_name,
    BallRigid3DMultiSphereRuntimeState* out_state);
bool ball_rigid3d_multi_sphere_runtime_state_step(BallRigid3DMultiSphereRuntimeState* state);
bool ball_rigid3d_multi_sphere_runtime_summary_init(
    const char* profile_name,
    BallRigid3DMultiSphereRuntimeSummary* out_summary);
bool ball_rigid3d_multi_sphere_runtime_summary_write(
    const BallRigid3DMultiSphereRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
