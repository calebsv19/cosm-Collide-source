#ifndef BALL_RIGID_SCENE_MANY_SWEEP_H
#define BALL_RIGID_SCENE_MANY_SWEEP_H
#include "interop/rigid_scene_runtime.h"
/* Bounded whole-world event advancement. Caller retains the tick transaction.
 */
bool ball_rigid_scene_many_sweep_advance(const BallRigidSceneRuntime *,
                                         BallRigid3DCompoundConstraintWorld *,
                                         double, unsigned long, const char **);
bool ball_rigid_scene_many_sweep_segment(const BallRigidSceneRuntime *,
                                         BallRigid3DCompoundConstraintWorld *,
                                         double, unsigned long, unsigned *,
                                         bool, double *, const char **);
#endif
