#ifndef BALL_RIGID_COMPOUND_QUERIES_VALIDATED_3D_H
#define BALL_RIGID_COMPOUND_QUERIES_VALIDATED_3D_H
#include "physics/rigid3d/rigid_compound_candidates_3d.h"
#include "physics/rigid3d/rigid_compound_contact_3d.h"
/* Internal only: full body/geometry validation must have succeeded immediately
 * before the read-only batch. No body or geometry mutation is allowed until
 * query collection finishes. Per-child shape checks remain active. */
bool ball_rigid3d_compound_candidates_3d_after_validation(
    const BallRigid3DCompoundBody *, const BallRigid3DCompoundBody *, double,
    BallRigidCompoundCandidateSet3D *);
bool ball_rigid3d_compound_contacts_3d_after_validation(
    const BallRigid3DCompoundBody *, const BallRigid3DCompoundBody *,
    const BallRigidCompoundCandidateSet3D *, BallRigidCompoundContactSet3D *);
bool ball_rigid3d_static_surface_candidates_after_validation(
 const BallRigid3DCompoundBody *,const BallRigid3DCompoundBody *,double,
 BallRigidCompoundCandidateSet3D *);
bool ball_rigid3d_static_surface_contacts_after_validation(
 const BallRigid3DCompoundBody *,const BallRigid3DCompoundBody *,
 const BallRigidCompoundCandidateSet3D *,BallRigidCompoundContactSet3D *);
bool ball_rigid3d_static_surface_work_after_validation(
 const BallRigid3DCompoundBody *,const BallRigid3DCompoundBody *,double,double,
 size_t,size_t *);
#endif
