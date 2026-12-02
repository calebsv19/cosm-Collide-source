#ifndef BALL_RIGID_SCENE_SUBSEGMENTS_H
#define BALL_RIGID_SCENE_SUBSEGMENTS_H
#include "interop/rigid_scene_runtime.h"
bool ball_rigid_scene_subsegments(const BallRigidSceneRuntime *,
                                  BallRigid3DCompoundConstraintWorld *, double,
                                  unsigned long,
                                  BallRigidSceneSubsegmentStats *,
                                  const char **);
#endif
