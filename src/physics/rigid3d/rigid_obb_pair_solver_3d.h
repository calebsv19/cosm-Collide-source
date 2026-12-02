#ifndef BALL_BOUNCE_RIGID_OBB_PAIR_SOLVER_3D_H
#define BALL_BOUNCE_RIGID_OBB_PAIR_SOLVER_3D_H

#include <stdbool.h>

#include "physics/collision3d/collision_obb_contacts_3d.h"
#include "physics/rigid3d/rigid_body_3d.h"

typedef struct BallRigid3DObbPairSolverConfig {
    double restitution;
    double position_correction_fraction;
} BallRigid3DObbPairSolverConfig;

typedef struct BallRigid3DObbPairSolveResult {
    BallCollisionVec3 contact_point_m;
    BallCollisionVec3 normal_from_b_to_a;
    BallCollisionVec3 offset_a_m;
    BallCollisionVec3 offset_b_m;
    double penetration_m;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double normal_impulse_kg_mps;
    BallCollisionVec3 angular_delta_a_radps;
    BallCollisionVec3 angular_delta_b_radps;
    BallOrientedBoxContactFeature3D feature;
    int manifold_point_count;
    int response_applied;
    int angular_response_applied;
} BallRigid3DObbPairSolveResult;

BallRigid3DObbPairSolverConfig ball_rigid3d_obb_pair_solver_config(double restitution);

bool ball_rigid3d_obb_pair_solve(
    BallRigidBody3D* body_a,
    BallRigidBody3D* body_b,
    const BallOrientedBoxContactResult3D* contact,
    BallRigid3DObbPairSolverConfig config,
    BallRigid3DObbPairSolveResult* out_result);

#endif
