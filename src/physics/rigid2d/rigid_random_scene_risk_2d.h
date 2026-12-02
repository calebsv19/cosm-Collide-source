#ifndef BALL_BOUNCE_RIGID_RANDOM_SCENE_RISK_2D_H
#define BALL_BOUNCE_RIGID_RANDOM_SCENE_RISK_2D_H

#include <stdbool.h>

#include "physics/rigid2d/rigid_random_scene_2d.h"

bool ball_rigid_random_scene_risk_frame_init(
    const BallRigidRandomScene2D* scene,
    const BallRigidBody2D* bodies,
    int body_count,
    int frame_index,
    BallRigidRandomSceneRiskFrame2D* out_frame);

void ball_rigid_random_scene_risk_summary_observe(
    BallRigidRandomSceneRiskSummary2D* summary,
    const BallRigidRandomSceneRiskFrame2D* frame);

void ball_rigid_random_scene_step_summary_observe_risk(
    BallRigidRandomSceneStepSummary2D* summary,
    const BallRigidRandomSceneRiskFrame2D* frame);

void ball_rigid_random_scene_runtime_observe_risk(
    BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneRiskFrame2D* frame);

#endif
