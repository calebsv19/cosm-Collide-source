#ifndef BALL_RIGID_STATIC_SURFACE_PAIR_3D_H
#define BALL_RIGID_STATIC_SURFACE_PAIR_3D_H
#include "physics/rigid3d/rigid_compound_contact_3d.h"
bool ball_rigid3d_static_surface_candidates(const BallRigid3DCompoundBody *,
                                            const BallRigid3DCompoundBody *,
                                            double,
                                            BallRigidCompoundCandidateSet3D *);
bool ball_rigid3d_static_surface_contacts(
    const BallRigid3DCompoundBody *, const BallRigid3DCompoundBody *,
    const BallRigidCompoundCandidateSet3D *, BallRigidCompoundContactSet3D *);
bool ball_rigid3d_static_surface_work(const BallRigid3DCompoundBody *,
                                      const BallRigid3DCompoundBody *, double,
                                      double, size_t, size_t *);
/* Signed center of the actual support interval, independent of shape origin. */
bool ball_rigid3d_static_surface_side(const BallGjkShape3D *, BallCollisionVec3,
                                      BallCollisionVec3, double *);
#endif
