#ifndef BALL_RIGID_GRAVITY_FRAME_3D_H
#define BALL_RIGID_GRAVITY_FRAME_3D_H

#include "physics/rigid3d/rigid_body_3d.h"

#define BALL_RIGID_STANDARD_GRAVITY_MPS2 9.81

BallCollisionVec3 ball_rigid_gravity_z_up_3d(double magnitude_mps2);
bool ball_rigid_gravity_vector_3d_validate(BallCollisionVec3 gravity_mps2);
bool ball_rigid_gravity_support_up_3d(
    BallCollisionVec3 gravity_mps2, BallCollisionVec3* output);
bool ball_rigid_gravity_integrate_velocity_3d(
    BallRigidBody3D* body, BallCollisionVec3 gravity_mps2, double dt_s);
bool ball_rigid_gravity_potential_energy_3d(
    const BallRigidBody3D* body, BallCollisionVec3 gravity_mps2,
    double* output_j);

#endif
