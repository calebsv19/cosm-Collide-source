// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_random_scene_feedback_2d.h"

#include <stdio.h>
#include <string.h>

static bool ball_rigid_random_scene_feedback_append(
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

void ball_rigid_random_scene_feedback_observe_render(
    BallRigidRandomSceneRuntime2D* runtime,
    int ticks_this_render,
    double dropped_time_s) {
    if (runtime == NULL) {
        return;
    }
    if (ticks_this_render < 0) {
        ticks_this_render = 0;
    }
    if (dropped_time_s < 0.0) {
        dropped_time_s = 0.0;
    }

    runtime->feedback_render_frame_count += 1;
    runtime->feedback_last_ticks_this_render = ticks_this_render;
    runtime->feedback_last_dropped_time_s = dropped_time_s;
    if (ticks_this_render > runtime->feedback_max_ticks_this_render) {
        runtime->feedback_max_ticks_this_render = ticks_this_render;
    }
    if (BALL_RIGID_RANDOM_SCENE_FEEDBACK_MAX_TICKS_PER_RENDER >
        runtime->feedback_max_ticks_per_render) {
        runtime->feedback_max_ticks_per_render = BALL_RIGID_RANDOM_SCENE_FEEDBACK_MAX_TICKS_PER_RENDER;
    }

    if (dropped_time_s > 0.0) {
        int dropped_ticks = 1;
        if (runtime->scene.config.fixed_dt_s > 0.0) {
            dropped_ticks = (int)(dropped_time_s / runtime->scene.config.fixed_dt_s);
            if (dropped_ticks < 1) {
                dropped_ticks = 1;
            }
        }
        runtime->feedback_slowdown_event_count += 1;
        runtime->feedback_dropped_tick_count += dropped_ticks;
        runtime->feedback_dropped_time_s += dropped_time_s;
    }
}

bool ball_rigid_random_scene_feedback_summary_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneFeedbackSummary2D* out_summary) {
    if (config == NULL || out_summary == NULL) {
        return false;
    }

    BallRigidRandomSceneRuntime2D runtime;
    if (!ball_rigid_random_scene_runtime_init(config, &runtime)) {
        return false;
    }

    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->scene = runtime.scene;
    out_summary->frame_count = BALL_RIGID_RANDOM_SCENE_STEP_FRAMES;
    out_summary->max_ticks_per_render = BALL_RIGID_RANDOM_SCENE_FEEDBACK_MAX_TICKS_PER_RENDER;

    for (int frame = 0; frame < BALL_RIGID_RANDOM_SCENE_STEP_FRAMES; ++frame) {
        if (!ball_rigid_random_scene_runtime_step_toi(&runtime)) {
            return false;
        }
        if (runtime.last_adaptive_substeps > 1) {
            out_summary->adaptive_feedback_frame_count += 1;
        }
        if (runtime.last_adaptive_substeps >= BALL_RIGID_RANDOM_SCENE_ADAPTIVE_MAX_SUBSTEPS ||
            runtime.current_toi_frame.used_toi) {
            out_summary->high_effort_frame_count += 1;
        }
        if (runtime.current_toi_frame.used_toi) {
            out_summary->toi_feedback_frame_count += 1;
        }
        if (runtime.current_toi_frame.fallback_used) {
            out_summary->fallback_feedback_frame_count += 1;
        }
    }

    out_summary->max_adaptive_substeps = runtime.max_adaptive_substeps;
    out_summary->slowdown_event_count = runtime.feedback_slowdown_event_count;
    out_summary->dropped_tick_count = runtime.feedback_dropped_tick_count;
    out_summary->dropped_time_s = runtime.feedback_dropped_time_s;
    out_summary->max_overlap_m = runtime.max_overlap_m;
    return true;
}

bool ball_rigid_random_scene_feedback_summary_write(
    const BallRigidRandomSceneFeedbackSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        summary->scene.body_count <= 0 ||
        strcmp(summary->scene.config.profile_name, ball_rigid_random_scene_default_profile_name()) != 0) {
        return false;
    }

    size_t offset = 0;
    char line[1024];
    int written = snprintf(
        line,
        sizeof(line),
        "random_scene_feedback profile=%s seed=0x%016llx frames=%d policy=bounded_catchup_drop_backlog max_ticks_per_render=%d adaptive_frames=%d high_effort_frames=%d toi_frames=%d fallback_frames=%d max_substeps=%d max_overlap=%.3fm visible_window_title=1 visible_effort_strip=1 report_fields=1\n",
        summary->scene.config.profile_name,
        (unsigned long long)summary->scene.config.seed,
        summary->frame_count,
        summary->max_ticks_per_render,
        summary->adaptive_feedback_frame_count,
        summary->high_effort_frame_count,
        summary->toi_feedback_frame_count,
        summary->fallback_feedback_frame_count,
        summary->max_adaptive_substeps,
        summary->max_overlap_m);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_feedback_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_feedback_slowdown policy=keep_render_cadence backlog_action=drop_accumulator slowdown_events=%d dropped_ticks=%d dropped_time=%.6fs\n",
        summary->slowdown_event_count,
        summary->dropped_tick_count,
        summary->dropped_time_s);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_feedback_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    return ball_rigid_random_scene_feedback_append(
        buffer,
        buffer_size,
        &offset,
        "random_scene_feedback_scope solver_behavior=unchanged toi=existing_proxy_path sdl=visible_effort_and_backlog_policy reports=slowdown_counters worker=deferred shared_api=deferred runtime_default=random_desktop_validation_loop");
}
