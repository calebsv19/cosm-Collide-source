#ifndef BALL_RIGID_GYROSCOPIC_ROTATION_3D_H
#define BALL_RIGID_GYROSCOPIC_ROTATION_3D_H
#include "physics/rigid3d/rigid_body_3d.h"

/* Spherical/cubic inertia retains the established exact exponential path. */
bool ball_rigid3d_rotation_is_isotropic(const BallRigidBody3D *body);
/* Torque-free Euler-top evolution: implicit midpoint body angular momentum,
 * paired with its Cayley attitude update. Preserves world angular momentum
 * and rotational energy to nonlinear/roundoff tolerance. Staged/atomic refusal;
 * finite budget of 256 substeps and 16 Newton iterations per substep. */
bool ball_rigid3d_integrate_free_rotation(BallRigidBody3D *body, double dt_s);
#endif
