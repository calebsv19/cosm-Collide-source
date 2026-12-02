#ifndef BALL_RIGID_SCENE_CONTACT_ADVANCE_H
#define BALL_RIGID_SCENE_CONTACT_ADVANCE_H
#include "interop/rigid_scene_runtime.h"
/* Staged anisotropic path: kicks at retained poses, bounded free advancement,
 * and no post-impulse COM/orientation projection. Caller owns transaction. */
bool ball_rigid_scene_contact_advance(const BallRigidSceneRuntime *owner,
    BallRigid3DCompoundConstraintWorld *world, double dt, unsigned long tick,
    const char **error);
size_t ball_rigid_scene_owner_index(const BallRigidSceneRuntime *owner,int body_id);
bool ball_rigid_scene_contact_result_append(BallRigid3DCompoundWorldStepResult *total,
    const BallRigid3DCompoundWorldStepResult *part);
bool ball_rigid_scene_support_advance(const BallRigidSceneRuntime *owner,
    BallRigid3DCompoundConstraintWorld *world,double dt,unsigned long tick,const char **error);
bool ball_rigid_scene_partitioned_advance(const BallRigidSceneRuntime *owner,
    BallRigid3DCompoundConstraintWorld *world,double dt,unsigned long tick,
    BallRigidSceneGravityContactState *contact,const char **error);
bool ball_rigid_scene_contact_drift(const BallRigidSceneRuntime*,BallRigid3DCompoundConstraintWorld*,double,unsigned long,double*,unsigned*,bool,double,const char**);
void ball_rigid_scene_record_contact_events(const BallRigidSceneRuntime *,
    const BallRigid3DCompoundConstraintWorld *, const BallRigidBody3D *before,
    double offset_s, double elapsed_s);
void ball_rigid_scene_observe_contact_separation(BallRigidSceneContactEvents *,
    const BallRigid3DCompoundConstraintWorld *, double offset_s);
/* Connected child lineage retains the same 32-contact and 4-manifold gates. */
bool ball_rigid_scene_contact_result_append_connected(BallRigid3DCompoundWorldStepResult *total,const BallRigid3DCompoundWorldStepResult *part);

#endif
