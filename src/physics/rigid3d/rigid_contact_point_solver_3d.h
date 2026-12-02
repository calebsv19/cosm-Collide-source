#ifndef BALL_BOUNCE_RIGID_CONTACT_POINT_SOLVER_3D_H
#define BALL_BOUNCE_RIGID_CONTACT_POINT_SOLVER_3D_H

#include <stdbool.h>

#include "physics/rigid3d/rigid_body_3d.h"

/* The normal points from the dynamic body toward the static surface. */
typedef struct BallRigid3DStaticContact {
    BallCollisionVec3 point_m;
    BallCollisionVec3 normal_from_body_to_static;
    double penetration_depth_m;
    double restitution;
} BallRigid3DStaticContact;

typedef struct BallRigid3DStaticContactResult {
    bool response_applied;
    bool correction_applied;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double normal_impulse_kg_mps;
    BallCollisionVec3 angular_velocity_delta_radps;
} BallRigid3DStaticContactResult;

/* The normal points from body A toward body B.  A positive relative normal
 * speed means A is closing toward B. */
typedef struct BallRigid3DDynamicPairContact {
    BallCollisionVec3 point_m;
    BallCollisionVec3 normal_from_a_to_b;
    double penetration_depth_m;
    double restitution;
    double position_correction_fraction;
} BallRigid3DDynamicPairContact;

typedef struct BallRigid3DDynamicPairContactResult {
    bool response_applied;
    bool correction_applied;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double normal_impulse_kg_mps;
    BallCollisionVec3 angular_velocity_delta_a_radps;
    BallCollisionVec3 angular_velocity_delta_b_radps;
} BallRigid3DDynamicPairContactResult;

/* Solves one dynamic body against an immovable surface at a world-space point.
 * It intentionally owns neither friction nor contact persistence. */
bool ball_rigid3d_solve_static_contact_point(
    BallRigidBody3D* dynamic_body,
    const BallRigid3DStaticContact* contact,
    BallRigid3DStaticContactResult* out_result);

/* One bounded normal-only point solve for two bodies.  Friction, persistent
 * warm-start state, and manifold reduction remain separate owners. */
bool ball_rigid3d_solve_dynamic_pair_contact_point(
    BallRigidBody3D* body_a,
    BallRigidBody3D* body_b,
    const BallRigid3DDynamicPairContact* contact,
    BallRigid3DDynamicPairContactResult* out_result);

#endif
