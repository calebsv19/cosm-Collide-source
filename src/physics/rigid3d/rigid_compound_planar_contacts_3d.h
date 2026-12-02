#ifndef BALL_RIGID_COMPOUND_PLANAR_CONTACTS_3D_H
#define BALL_RIGID_COMPOUND_PLANAR_CONTACTS_3D_H
#include "physics/rigid3d/rigid_compound_contact_3d.h"
/* Exact affine redundancy only: same plane, normal, depth and material.
 * Retains original extreme contacts; no invented point or capacity increase. */
bool ball_rigid3d_compound_planar_contacts_3d(const BallRigid3DCompoundBody *,
 const BallRigid3DCompoundBody *,const BallRigidCompoundContactPoint3D *,size_t,
 BallRigidCompoundContactSet3D *);
#endif
