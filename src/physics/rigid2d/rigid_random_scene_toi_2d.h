#ifndef BALL_BOUNCE_RIGID_RANDOM_SCENE_TOI_2D_H
#define BALL_BOUNCE_RIGID_RANDOM_SCENE_TOI_2D_H

#include <stdbool.h>

#include "physics/rigid2d/rigid_random_scene_2d.h"

bool ball_rigid_random_scene_toi_frame_init(
    const BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneRiskFrame2D* risk_frame,
    BallRigidRandomSceneToiFrame2D* out_frame);

void ball_rigid_random_scene_runtime_observe_toi_frame(
    BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneToiFrame2D* frame);

#endif
