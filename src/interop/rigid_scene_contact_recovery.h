#ifndef BALL_RIGID_SCENE_CONTACT_RECOVERY_H
#define BALL_RIGID_SCENE_CONTACT_RECOVERY_H
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"
/* Bounded full-convex-query split recovery for all coupled contacts. Does not
 * alter velocity/impulse response or the shared world's legacy room policy. */
bool ball_rigid_scene_recover_contacts(
    BallRigid3DCompoundConstraintWorld *world,
    const BallRigid3DCompoundWorldConfig *config);
#endif
