#ifndef BALL_RIGID_SCENE_RESULT_H
#define BALL_RIGID_SCENE_RESULT_H
#include "interop/rigid_scene_runtime.h"
/* Fresh owner only. No partial result is returned on failure. */
cJSON *ball_rigid_scene_result_describe(const BallRigidSceneRuntime *owner);
cJSON *ball_rigid_scene_result_record(BallRigidSceneRuntime *owner,
                                      unsigned ticks);
cJSON *ball_rigid_scene_result_record_contact_release(BallRigidSceneRuntime *owner,
                                                      unsigned ticks);
#endif
