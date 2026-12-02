// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_random_scene_adaptive_step_2d.h"

#include "physics/rigid2d/rigid_random_scene_risk_2d.h"

#include <stdio.h>
#include <string.h>

static int ball_rigid_random_scene_clamp_substeps(int substeps) {
    if (substeps < 1) {
        return 1;
    }
    if (substeps > BALL_RIGID_RANDOM_SCENE_ADAPTIVE_MAX_SUBSTEPS) {
        return BALL_RIGID_RANDOM_SCENE_ADAPTIVE_MAX_SUBSTEPS;
    }
    return substeps;
}

static bool ball_rigid_random_scene_adaptive_append(
    char* buffer,
    size_t buffer_size,
    size_t* offset,
    const char* text) {
    if (buffer == NULL || buffer_size == 0 || offset == NULL || text == NULL || *offset >= buffer_size) {
        return false;
    }
    const size_t remaining = buffer_size - *offset;
    const int written = snprintf(buffer + *offset, remaining, "%s", text);
    if (written < 0 || (size_t)written >= remaining) {
        return false;
    }
    *offset += (size_t)written;
    return true;
}

bool ball_rigid_random_scene_adaptive_frame_init(
    const BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneRiskFrame2D* risk_frame,
    BallRigidRandomSceneAdaptiveFrame2D* out_frame) {
    if (runtime == NULL || risk_frame == NULL || out_frame == NULL || runtime->scene.config.fixed_dt_s <= 0.0) {
        return false;
    }

    memset(out_frame, 0, sizeof(*out_frame));
    out_frame->frame_index = runtime->frame_index;
    out_frame->fixed_dt_s = runtime->scene.config.fixed_dt_s;
    out_frame->requested_substeps = risk_frame->recommended_substeps;
    out_frame->applied_substeps = ball_rigid_random_scene_clamp_substeps(risk_frame->recommended_substeps);
    out_frame->substep_dt_s = out_frame->fixed_dt_s / (double)out_frame->applied_substeps;
    out_frame->pre_max_overlap_m = runtime->max_overlap_m;
    out_frame->post_max_overlap_m = runtime->max_overlap_m;
    out_frame->risk_frame = *risk_frame;
    return true;
}

void ball_rigid_random_scene_runtime_observe_adaptive_frame(
    BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneAdaptiveFrame2D* frame) {
    if (runtime == NULL || frame == NULL) {
        return;
    }

    runtime->current_adaptive_frame = *frame;
    runtime->last_adaptive_substeps = frame->applied_substeps;
    runtime->adaptive_substep_total += frame->applied_substeps;
    if (frame->applied_substeps > runtime->max_adaptive_substeps) {
        runtime->max_adaptive_substeps = frame->applied_substeps;
    }
    if (frame->applied_substeps > 1) {
        ++runtime->adaptive_frame_count;
    }
    if (frame->applied_substeps >= 4) {
        ++runtime->medium_adaptive_frame_count;
    }
    if (frame->applied_substeps >= BALL_RIGID_RANDOM_SCENE_ADAPTIVE_MAX_SUBSTEPS) {
        ++runtime->high_adaptive_frame_count;
    }
    if (frame->applied_substeps > runtime->worst_adaptive_frame.applied_substeps ||
        (frame->applied_substeps == runtime->worst_adaptive_frame.applied_substeps &&
         frame->risk_frame.worst_score > runtime->worst_adaptive_frame.risk_frame.worst_score)) {
        runtime->worst_adaptive_frame = *frame;
    }
}

bool ball_rigid_random_scene_runtime_step_adaptive(BallRigidRandomSceneRuntime2D* runtime) {
    if (runtime == NULL || runtime->scene.body_count <= 0) {
        return false;
    }

    BallRigidRandomSceneRiskFrame2D risk_frame;
    if (!ball_rigid_random_scene_risk_frame_init(
            &runtime->scene,
            runtime->bodies,
            runtime->scene.body_count,
            runtime->frame_index,
            &risk_frame)) {
        return false;
    }
    ball_rigid_random_scene_runtime_observe_risk(runtime, &risk_frame);

    BallRigidRandomSceneAdaptiveFrame2D adaptive_frame;
    if (!ball_rigid_random_scene_adaptive_frame_init(runtime, &risk_frame, &adaptive_frame)) {
        return false;
    }

    const double start_impulse = runtime->total_normal_impulse_kg_mps;
    const double start_correction = runtime->total_correction_depth_m;
    int frame_contact_count = 0;
    for (int substep = 0; substep < adaptive_frame.applied_substeps; ++substep) {
        int contact_count = 0;
        if (!ball_rigid_random_scene_runtime_integrate_dt(
                runtime,
                adaptive_frame.substep_dt_s,
                &contact_count)) {
            return false;
        }
        frame_contact_count += contact_count;
    }

    adaptive_frame.contact_count = frame_contact_count;
    adaptive_frame.post_max_overlap_m = runtime->max_overlap_m;
    adaptive_frame.total_normal_impulse_kg_mps = runtime->total_normal_impulse_kg_mps - start_impulse;
    adaptive_frame.total_correction_depth_m = runtime->total_correction_depth_m - start_correction;

    runtime->frame_index += 1;
    runtime->last_contact_count = frame_contact_count;
    ball_rigid_random_scene_runtime_observe_adaptive_frame(runtime, &adaptive_frame);
    return runtime->invalid_number_count == 0;
}

bool ball_rigid_random_scene_adaptive_summary_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneAdaptiveSummary2D* out_summary) {
    if (config == NULL || out_summary == NULL) {
        return false;
    }

    BallRigidRandomSceneRuntime2D fixed_runtime;
    BallRigidRandomSceneRuntime2D adaptive_runtime;
    if (!ball_rigid_random_scene_runtime_init(config, &fixed_runtime) ||
        !ball_rigid_random_scene_runtime_init(config, &adaptive_runtime)) {
        return false;
    }

    for (int frame = 0; frame < BALL_RIGID_RANDOM_SCENE_STEP_FRAMES; ++frame) {
        if (!ball_rigid_random_scene_runtime_step(&fixed_runtime) ||
            !ball_rigid_random_scene_runtime_step_adaptive(&adaptive_runtime)) {
            return false;
        }
    }

    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->scene = adaptive_runtime.scene;
    out_summary->frame_count = BALL_RIGID_RANDOM_SCENE_STEP_FRAMES;
    out_summary->adaptive_frame_count = adaptive_runtime.adaptive_frame_count;
    out_summary->medium_adaptive_frame_count = adaptive_runtime.medium_adaptive_frame_count;
    out_summary->high_adaptive_frame_count = adaptive_runtime.high_adaptive_frame_count;
    out_summary->adaptive_substep_total = adaptive_runtime.adaptive_substep_total;
    out_summary->max_adaptive_substeps = adaptive_runtime.max_adaptive_substeps;
    out_summary->fixed_total_contacts_solved = fixed_runtime.total_contacts_solved;
    out_summary->adaptive_total_contacts_solved = adaptive_runtime.total_contacts_solved;
    out_summary->fixed_max_overlap_m = fixed_runtime.max_overlap_m;
    out_summary->adaptive_max_overlap_m = adaptive_runtime.max_overlap_m;
    out_summary->max_overlap_reduction_m = fixed_runtime.max_overlap_m - adaptive_runtime.max_overlap_m;
    out_summary->worst_adaptive_frame = adaptive_runtime.worst_adaptive_frame;
    out_summary->worst_risk_frame = adaptive_runtime.worst_risk_frame;
    return true;
}

bool ball_rigid_random_scene_adaptive_summary_write(
    const BallRigidRandomSceneAdaptiveSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        summary->scene.body_count <= 0 ||
        summary->scene.config.profile_name == NULL) {
        return false;
    }

    size_t offset = 0;
    char line[1024];
    const BallRigidRandomSceneAdaptiveFrame2D* worst = &summary->worst_adaptive_frame;
    int written = snprintf(
        line,
        sizeof(line),
        "random_scene_adaptive profile=%s seed=0x%016llx frames=%d adaptive_frames=%d medium_frames=%d high_frames=%d total_substeps=%d max_substeps=%d fixed_max_overlap=%.3fm adaptive_max_overlap=%.3fm max_overlap_reduction=%.3fm fixed_contacts=%d adaptive_contacts=%d\n",
        summary->scene.config.profile_name,
        (unsigned long long)summary->scene.config.seed,
        summary->frame_count,
        summary->adaptive_frame_count,
        summary->medium_adaptive_frame_count,
        summary->high_adaptive_frame_count,
        summary->adaptive_substep_total,
        summary->max_adaptive_substeps,
        summary->fixed_max_overlap_m,
        summary->adaptive_max_overlap_m,
        summary->max_overlap_reduction_m,
        summary->fixed_total_contacts_solved,
        summary->adaptive_total_contacts_solved);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_adaptive_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_adaptive_worst frame=%d requested_substeps=%d applied_substeps=%d substep_dt=%.6fs risk_kind=%d risk_score=%.3f risk_projected_overlap=%.3fm risk_current_overlap=%.3fm contacts=%d frame_impulse=%.3fkg_mps frame_correction=%.3fm\n",
        worst->frame_index,
        worst->requested_substeps,
        worst->applied_substeps,
        worst->substep_dt_s,
        worst->risk_frame.worst_kind,
        worst->risk_frame.worst_score,
        worst->risk_frame.worst_projected_overlap_m,
        worst->risk_frame.worst_current_overlap_m,
        worst->contact_count,
        worst->total_normal_impulse_kg_mps,
        worst->total_correction_depth_m);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_adaptive_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_adaptive_replay command=\"./build/clang/ball_bounce_sim --rigid-random-scene-adaptive-step-summary=%s --rigid-random-seed=0x%016llx --rigid-random-profile=%s\"\n",
        summary->scene.config.profile_name,
        (unsigned long long)summary->scene.config.seed,
        summary->scene.config.profile_name);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_adaptive_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    return ball_rigid_random_scene_adaptive_append(
        buffer,
        buffer_size,
        &offset,
        "random_scene_adaptive_scope adaptive_substeps=enabled max_substeps=8 toi=separate_mode exact_compound=deferred exact_polygon=deferred worker=deferred shared_api=deferred runtime_default=random_desktop_validation_loop");
}
