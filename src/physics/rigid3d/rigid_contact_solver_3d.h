#ifndef BALL_BOUNCE_RIGID_CONTACT_SOLVER_3D_H
#define BALL_BOUNCE_RIGID_CONTACT_SOLVER_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_contact_world_3d.h"

typedef struct BallRigid3DNormalImpulsePointSummary {
    int body_a_id;
    int body_b_id;
    BallCollisionVec3 contact_point_m;
    BallCollisionVec3 normal;
    BallCollisionVec3 r_a_m;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double effective_mass_kg;
    double normal_impulse_kg_mps;
    BallCollisionVec3 linear_velocity_before_mps;
    BallCollisionVec3 linear_velocity_after_mps;
    BallCollisionVec3 angular_velocity_before_radps;
    BallCollisionVec3 angular_velocity_after_radps;
    BallCollisionVec3 angular_velocity_delta_radps;
} BallRigid3DNormalImpulsePointSummary;

typedef struct BallRigid3DSolverResponseSummary {
    const char* profile_name;
    const char* mode_name;
    int phase_contact_world_input;
    int phase_constraint_prepare;
    int phase_normal_impulse_solve;
    int phase_friction_deferred;
    int phase_position_correction_deferred;
    int phase_runtime_readback;
    int contacts;
    int points;
    int prepared_points;
    int normal_points;
    int tangent_points;
    int friction_points;
    int position_corrections;
    int manual_velocity_edits;
    int manual_angular_edits;
    int friction_deferred;
    int position_correction_deferred;
    int random_scene_deferred;
    int sdl_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    double restitution;
    double friction;
    double restitution_threshold_mps;
    double total_normal_impulse_kg_mps;
    double total_abs_tangent_impulse_kg_mps;
    int normal_speed_changed;
    int angular_velocity_changed;
    BallRigid3DContactWorldSummary contact_world;
    BallRigidBody3D body_before;
    BallRigidBody3D body_after;
    BallRigid3DNormalImpulsePointSummary point;
} BallRigid3DSolverResponseSummary;

typedef struct BallRigid3DTwoSphereResponseSummary {
    const char* profile_name;
    const char* mode_name;
    int phase_contact_generation;
    int phase_contact_world;
    int phase_constraint_prepare;
    int phase_normal_impulse_solve;
    int phase_runtime_readback;
    int candidate_pairs;
    int contacts;
    int points;
    int prepared_points;
    int same_frame_response;
    int manual_velocity_edits;
    int manual_angular_edits;
    int desktop_view_deferred;
    int generalized_shapes_deferred;
    int random_scene_deferred;
    int shared_api_deferred;
    int runtime_2d_unchanged;
    double restitution;
    double total_normal_impulse_kg_mps;
    BallRigid3DContactWorldSummary contact_world;
    BallRigidBody3D body_a_before;
    BallRigidBody3D body_b_before;
    BallRigidBody3D body_a_after;
    BallRigidBody3D body_b_after;
    BallRigid3DNormalImpulsePointSummary point;
} BallRigid3DTwoSphereResponseSummary;

bool ball_rigid3d_solver_response_summary_init(
    const char* profile_name,
    BallRigid3DSolverResponseSummary* out_summary);

bool ball_rigid3d_solver_response_summary_write(
    const BallRigid3DSolverResponseSummary* summary,
    char* buffer,
    size_t buffer_size);

bool ball_rigid3d_two_sphere_response_summary_init(
    const char* profile_name,
    BallRigid3DTwoSphereResponseSummary* out_summary);

bool ball_rigid3d_two_sphere_response_summary_write(
    const BallRigid3DTwoSphereResponseSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
