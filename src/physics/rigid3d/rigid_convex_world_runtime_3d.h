#ifndef BALL_BOUNCE_RIGID_CONVEX_WORLD_RUNTIME_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_WORLD_RUNTIME_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_convex_body_3d.h"
#include "physics/rigid3d/rigid_convex_constraint_world_3d.h"

typedef enum BallRigid3DConvexWorldRuntimeFailureStage {
    BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_INVALID_STATE,
    BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_INTEGRATE_LOWER,
    BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_INTEGRATE_UPPER,
    BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_INTEGRATE_RAMP,
    BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_WORLD_PREPARE,
    BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_WORLD_SOLVE,
    BALL_RIGID3D_CONVEX_WORLD_RUNTIME_FAILURE_POST_VALIDATE
} BallRigid3DConvexWorldRuntimeFailureStage;

typedef struct BallRigid3DConvexWorldRuntimeState {
    const char* profile_name;
    const char* coordinate_system;
    BallCollisionVec3 gravity_mps2;
    int frame;
    double dt_s;
    BallCollisionConvexHull3D wedge_hull;
    BallCollisionConvexHull3D beveled_hull;
    BallRigidBody3D floor;
    BallRigid3DConvexBody wedge;
    BallRigid3DConvexBody lower_beveled;
    BallRigidBody3D upper_box;
    BallRigidBody3D ramp_box;
    BallRigid3DConvexConstraintWorld world;
    BallRigid3DConvexWorldConfig world_config;
    BallRigid3DConvexWorldResult latest_result;
    BallRigid3DConvexWorldRuntimeFailureStage last_failure_stage;
    int visual_manifold_count;
    BallConvexSupportManifold3D visual_manifolds[BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS];
    int contact_frames;
    int simultaneous_contact_frames;
    int anchored_contact_frames;
    int static_hull_contact_frames;
    int dynamic_hull_contact_frames;
    int dynamic_pair_contact_frames;
    int warm_started_frames;
    int broadphase_possible_pairs;
    int broadphase_aabb_tests;
    int broadphase_candidate_pairs;
    int broadphase_rejected_pairs;
    int broadphase_high_water_mark;
    int maximum_constraints;
    double maximum_penetration_depth_m;
    double maximum_linear_speed_mps;
    double maximum_angular_speed_radps;
} BallRigid3DConvexWorldRuntimeState;

typedef struct BallRigid3DConvexWorldRuntimeSummary {
    const char* profile_name;
    const char* coordinate_system;
    int frames;
    int body_count;
    int contact_frames;
    int simultaneous_contact_frames;
    int anchored_contact_frames;
    int static_hull_contact_frames;
    int dynamic_hull_contact_frames;
    int dynamic_pair_contact_frames;
    int warm_started_frames;
    int broadphase_possible_pairs;
    int broadphase_aabb_tests;
    int broadphase_candidate_pairs;
    int broadphase_rejected_pairs;
    int broadphase_high_water_mark;
    int maximum_constraints;
    double maximum_penetration_depth_m;
    double maximum_linear_speed_mps;
    double maximum_angular_speed_radps;
    BallCollisionVec3 final_lower_position_m;
    BallCollisionVec3 final_upper_position_m;
    BallCollisionVec3 final_ramp_position_m;
} BallRigid3DConvexWorldRuntimeSummary;

bool ball_rigid3d_convex_world_runtime_state_init(
    const char* profile_name, BallRigid3DConvexWorldRuntimeState* out_state);
bool ball_rigid3d_convex_world_runtime_state_step(
    BallRigid3DConvexWorldRuntimeState* state);
const char* ball_rigid3d_convex_world_runtime_failure_stage_name(
    BallRigid3DConvexWorldRuntimeFailureStage failure_stage);
bool ball_rigid3d_convex_world_runtime_failure_write(
    const BallRigid3DConvexWorldRuntimeState* state,
    char* buffer,
    size_t buffer_size);
bool ball_rigid3d_convex_world_runtime_summary_init(
    const char* profile_name, BallRigid3DConvexWorldRuntimeSummary* out_summary);
bool ball_rigid3d_convex_world_runtime_summary_write(
    const BallRigid3DConvexWorldRuntimeSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
