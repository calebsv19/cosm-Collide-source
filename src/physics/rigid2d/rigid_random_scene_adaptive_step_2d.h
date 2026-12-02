#ifndef BALL_BOUNCE_RIGID_RANDOM_SCENE_ADAPTIVE_STEP_2D_H
#define BALL_BOUNCE_RIGID_RANDOM_SCENE_ADAPTIVE_STEP_2D_H

#include <stdbool.h>

#include "physics/rigid2d/rigid_random_scene_2d.h"

bool ball_rigid_random_scene_adaptive_frame_init(
    const BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneRiskFrame2D* risk_frame,
    BallRigidRandomSceneAdaptiveFrame2D* out_frame);

void ball_rigid_random_scene_runtime_observe_adaptive_frame(
    BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneAdaptiveFrame2D* frame);

#endif
