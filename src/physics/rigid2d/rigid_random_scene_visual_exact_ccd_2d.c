// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_random_scene_2d.h"

#include "physics/rigid2d/rigid_random_scene_toi_2d.h"

static int ball_rigid_random_scene_exact_frame_ready_for_visual(
    const BallRigidRandomSceneToiFrame2D* frame) {
    if (frame == NULL || !frame->used_toi || !frame->exact_source_selected) {
        return 0;
    }
    return frame->first_segment_contact_count > 0 || frame->staged_contact_count > 0;
}

bool ball_rigid_random_scene_runtime_step_visual_exact_ccd(BallRigidRandomSceneRuntime2D* runtime) {
    if (runtime == NULL || runtime->scene.body_count <= 0) {
        return false;
    }

    BallRigidRandomSceneRuntime2D exact_runtime = *runtime;
    BallRigidRandomSceneToiFrame2D exact_frame;
    if (!ball_rigid_random_scene_runtime_step_exact_ccd(&exact_runtime, &exact_frame)) {
        return false;
    }

    if (ball_rigid_random_scene_exact_frame_ready_for_visual(&exact_frame)) {
        *runtime = exact_runtime;
        runtime->exact_ccd_visual_policy_enabled = 1;
        ++runtime->exact_ccd_attempt_frame_count;
        ++runtime->exact_ccd_solve_frame_count;
        ball_rigid_random_scene_runtime_observe_toi_frame(runtime, &exact_frame);
        return true;
    }

    if (!ball_rigid_random_scene_runtime_step_toi(runtime)) {
        return false;
    }
    runtime->exact_ccd_visual_policy_enabled = 1;
    ++runtime->exact_ccd_attempt_frame_count;
    ++runtime->exact_ccd_proxy_fallback_frame_count;
    if (exact_frame.used_toi && exact_frame.exact_source_selected) {
        ++runtime->exact_ccd_miss_frame_count;
    }
    return true;
}
