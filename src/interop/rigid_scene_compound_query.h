#ifndef BALL_RIGID_SCENE_COMPOUND_QUERY_H
#define BALL_RIGID_SCENE_COMPOUND_QUERY_H
#include "physics/collision3d/collision_convex_penetration_3d.h"
#include "physics/rigid3d/rigid_compound_body_3d.h"
bool ball_rigid_scene_body_bounds(const BallRigid3DCompoundBody *body,
                                  double padding, BallCollisionAabb3D *out);
bool ball_rigid_scene_pair_penetration(const BallRigid3DCompoundBody *a,
                                       const BallRigid3DCompoundBody *b,
                                       BallConvexPenetrationResult3D *out);
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"
bool ball_rigid_scene_candidate_work_admit(
    const BallRigid3DCompoundConstraintWorld *world, double motion_padding_m,
    double contact_padding_m, const char **error);
#endif
