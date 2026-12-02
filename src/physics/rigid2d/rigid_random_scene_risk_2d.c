// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_random_scene_risk_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/rigid2d/rigid_body_2d.h"

static bool ball_rigid_random_scene_risk_is_finite(double value) {
    return value == value && value != HUGE_VAL && value != -HUGE_VAL;
}

static bool ball_rigid_random_scene_risk_append(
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

static double ball_rigid_random_scene_risk_abs(double value) {
    return value < 0.0 ? -value : value;
}

static double ball_rigid_random_scene_risk_max(double lhs, double rhs) {
    return lhs > rhs ? lhs : rhs;
}

static double ball_rigid_random_scene_risk_min(double lhs, double rhs) {
    return lhs < rhs ? lhs : rhs;
}

typedef struct BallRigidRandomSceneRiskProxyBox2D {
    double half_width_m;
    double half_height_m;
} BallRigidRandomSceneRiskProxyBox2D;

static double ball_rigid_random_scene_risk_vec_length(BallCollisionVec2 value) {
    return sqrt(value.x * value.x + value.y * value.y);
}

static bool ball_rigid_random_scene_risk_proxy_box_for_body(
    const BallRigidRandomScene2D* scene,
    int body_id,
    BallRigidRandomSceneRiskProxyBox2D* out_box) {
    if (scene == NULL || out_box == NULL) {
        return false;
    }
    for (int i = 0; i < scene->body_count; ++i) {
        const BallRigidRandomSceneBodyDescriptor2D* descriptor = &scene->bodies[i];
        if (descriptor->body_id != body_id) {
            continue;
        }
        const double half_width =
            (descriptor->local_aabb.max_x - descriptor->local_aabb.min_x) * 0.5;
        const double half_height =
            (descriptor->local_aabb.max_y - descriptor->local_aabb.min_y) * 0.5;
        if (!ball_rigid_random_scene_risk_is_finite(half_width) ||
            !ball_rigid_random_scene_risk_is_finite(half_height) ||
            half_width <= 0.0 ||
            half_height <= 0.0) {
            return false;
        }
        out_box->half_width_m = half_width;
        out_box->half_height_m = half_height;
        return true;
    }
    return false;
}

static void ball_rigid_random_scene_risk_set_substeps(BallRigidRandomSceneRiskFrame2D* frame) {
    if (frame == NULL) {
        return;
    }
    frame->recommended_substeps = 1;
    if (frame->worst_score >= 1.0 || frame->worst_current_overlap_m > 0.0) {
        frame->recommended_substeps = 8;
    } else if (frame->worst_score >= 0.50 || frame->worst_projected_overlap_m > 0.0) {
        frame->recommended_substeps = 4;
    } else if (frame->worst_score >= 0.25) {
        frame->recommended_substeps = 2;
    }
}

static void ball_rigid_random_scene_risk_consider_wall(
    const BallRigidRandomSceneConfig2D* config,
    const BallRigidBody2D* body,
    BallRigidRandomSceneRiskProxyBox2D box,
    int wall_id,
    double dt_s,
    BallRigidRandomSceneRiskFrame2D* frame) {
    const double half_width = box.half_width_m;
    const double half_height = box.half_height_m;
    const double extent = ball_rigid_random_scene_risk_min(half_width, half_height);
    double gap_m = 0.0;
    double projected_overlap_m = 0.0;
    double current_overlap_m = 0.0;
    double speed_mps = 0.0;

    if (wall_id == BALL_ROOM_WALL_LEFT) {
        gap_m = body->position_m.x - half_width;
        current_overlap_m = gap_m < 0.0 ? -gap_m : 0.0;
        projected_overlap_m = body->position_m.x + body->velocity_mps.x * dt_s - half_width;
        projected_overlap_m = projected_overlap_m < 0.0 ? -projected_overlap_m : 0.0;
        speed_mps = body->velocity_mps.x < 0.0 ? -body->velocity_mps.x : 0.0;
    } else if (wall_id == BALL_ROOM_WALL_RIGHT) {
        gap_m = config->room_width_m - (body->position_m.x + half_width);
        current_overlap_m = gap_m < 0.0 ? -gap_m : 0.0;
        projected_overlap_m = body->position_m.x + body->velocity_mps.x * dt_s + half_width - config->room_width_m;
        projected_overlap_m = projected_overlap_m > 0.0 ? projected_overlap_m : 0.0;
        speed_mps = body->velocity_mps.x > 0.0 ? body->velocity_mps.x : 0.0;
    } else if (wall_id == BALL_ROOM_WALL_FLOOR) {
        gap_m = body->position_m.y - half_height;
        current_overlap_m = gap_m < 0.0 ? -gap_m : 0.0;
        projected_overlap_m = body->position_m.y + body->velocity_mps.y * dt_s - half_height;
        projected_overlap_m = projected_overlap_m < 0.0 ? -projected_overlap_m : 0.0;
        speed_mps = body->velocity_mps.y < 0.0 ? -body->velocity_mps.y : 0.0;
    } else if (wall_id == BALL_ROOM_WALL_CEILING) {
        gap_m = config->room_height_m - (body->position_m.y + half_height);
        current_overlap_m = gap_m < 0.0 ? -gap_m : 0.0;
        projected_overlap_m = body->position_m.y + body->velocity_mps.y * dt_s + half_height - config->room_height_m;
        projected_overlap_m = projected_overlap_m > 0.0 ? projected_overlap_m : 0.0;
        speed_mps = body->velocity_mps.y > 0.0 ? body->velocity_mps.y : 0.0;
    } else {
        return;
    }

    const double motion_fraction = extent > 0.0 ? (speed_mps * dt_s) / extent : 0.0;
    const double overlap_fraction = extent > 0.0
        ? ball_rigid_random_scene_risk_max(projected_overlap_m, current_overlap_m) / extent
        : 0.0;
    const double gap_pressure = gap_m > 0.0 && speed_mps > 0.0 && speed_mps * dt_s >= gap_m
        ? (speed_mps * dt_s - gap_m) / extent
        : 0.0;
    const double score = motion_fraction + overlap_fraction + gap_pressure;
    if (!ball_rigid_random_scene_risk_is_finite(score) ||
        !ball_rigid_random_scene_risk_is_finite(speed_mps) ||
        !ball_rigid_random_scene_risk_is_finite(motion_fraction) ||
        !ball_rigid_random_scene_risk_is_finite(gap_m) ||
        !ball_rigid_random_scene_risk_is_finite(projected_overlap_m) ||
        !ball_rigid_random_scene_risk_is_finite(current_overlap_m) ||
        !ball_rigid_random_scene_risk_is_finite(extent) ||
        extent <= 0.0) {
        return;
    }
    if (projected_overlap_m > 0.0) {
        ++frame->projected_overlap_count;
    }
    if (current_overlap_m > 0.0) {
        ++frame->current_overlap_count;
    }
    if (speed_mps > frame->max_relative_speed_mps) {
        frame->max_relative_speed_mps = speed_mps;
    }
    if (motion_fraction > frame->max_motion_fraction) {
        frame->max_motion_fraction = motion_fraction;
    }
    if (score > frame->worst_score) {
        frame->worst_kind = BALL_RIGID_RANDOM_SCENE_RISK_KIND_WALL;
        frame->worst_body_a_id = body->id;
        frame->worst_body_b_id = -1;
        frame->worst_wall_id = wall_id;
        frame->worst_score = score;
        frame->worst_gap_m = gap_m;
        frame->worst_projected_overlap_m = projected_overlap_m;
        frame->worst_current_overlap_m = current_overlap_m;
        frame->smallest_extent_m = extent;
    }
}

static void ball_rigid_random_scene_risk_consider_pair(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    BallRigidRandomSceneRiskProxyBox2D box_a,
    BallRigidRandomSceneRiskProxyBox2D box_b,
    double dt_s,
    BallRigidRandomSceneRiskFrame2D* frame) {
    const double half_width_sum = box_a.half_width_m + box_b.half_width_m;
    const double half_height_sum = box_a.half_height_m + box_b.half_height_m;
    const double dx = body_b->position_m.x - body_a->position_m.x;
    const double dy = body_b->position_m.y - body_a->position_m.y;
    const double rel_vx = body_b->velocity_mps.x - body_a->velocity_mps.x;
    const double rel_vy = body_b->velocity_mps.y - body_a->velocity_mps.y;
    const double next_dx = dx + rel_vx * dt_s;
    const double next_dy = dy + rel_vy * dt_s;
    const double overlap_x = half_width_sum - ball_rigid_random_scene_risk_abs(dx);
    const double overlap_y = half_height_sum - ball_rigid_random_scene_risk_abs(dy);
    const double next_overlap_x = half_width_sum - ball_rigid_random_scene_risk_abs(next_dx);
    const double next_overlap_y = half_height_sum - ball_rigid_random_scene_risk_abs(next_dy);
    const double current_overlap_m = overlap_x > 0.0 && overlap_y > 0.0
        ? ball_rigid_random_scene_risk_min(overlap_x, overlap_y)
        : 0.0;
    const double projected_overlap_m = next_overlap_x > 0.0 && next_overlap_y > 0.0
        ? ball_rigid_random_scene_risk_min(next_overlap_x, next_overlap_y)
        : 0.0;
    const double gap_x = overlap_x < 0.0 ? -overlap_x : 0.0;
    const double gap_y = overlap_y < 0.0 ? -overlap_y : 0.0;
    const double gap_m = ball_rigid_random_scene_risk_max(gap_x, gap_y);
    const BallCollisionVec2 relative_velocity = ball_collision_vec2(rel_vx, rel_vy);
    const double relative_speed_mps = ball_rigid_random_scene_risk_vec_length(relative_velocity);
    const double extent_a = ball_rigid_random_scene_risk_min(box_a.half_width_m, box_a.half_height_m);
    const double extent_b = ball_rigid_random_scene_risk_min(box_b.half_width_m, box_b.half_height_m);
    const double extent = ball_rigid_random_scene_risk_min(extent_a, extent_b);
    const double motion_fraction = extent > 0.0 ? (relative_speed_mps * dt_s) / extent : 0.0;
    const double overlap_fraction = extent > 0.0
        ? ball_rigid_random_scene_risk_max(projected_overlap_m, current_overlap_m) / extent
        : 0.0;
    const double score = motion_fraction + overlap_fraction;
    if (!ball_rigid_random_scene_risk_is_finite(score) ||
        !ball_rigid_random_scene_risk_is_finite(relative_speed_mps) ||
        !ball_rigid_random_scene_risk_is_finite(motion_fraction) ||
        !ball_rigid_random_scene_risk_is_finite(gap_m) ||
        !ball_rigid_random_scene_risk_is_finite(projected_overlap_m) ||
        !ball_rigid_random_scene_risk_is_finite(current_overlap_m) ||
        !ball_rigid_random_scene_risk_is_finite(extent) ||
        extent <= 0.0) {
        return;
    }
    if (projected_overlap_m > 0.0) {
        ++frame->projected_overlap_count;
    }
    if (current_overlap_m > 0.0) {
        ++frame->current_overlap_count;
    }
    if (relative_speed_mps > frame->max_relative_speed_mps) {
        frame->max_relative_speed_mps = relative_speed_mps;
    }
    if (motion_fraction > frame->max_motion_fraction) {
        frame->max_motion_fraction = motion_fraction;
    }
    if (score > frame->worst_score) {
        frame->worst_kind = BALL_RIGID_RANDOM_SCENE_RISK_KIND_PAIR;
        frame->worst_body_a_id = body_a->id;
        frame->worst_body_b_id = body_b->id;
        frame->worst_wall_id = -1;
        frame->worst_score = score;
        frame->worst_gap_m = gap_m;
        frame->worst_projected_overlap_m = projected_overlap_m;
        frame->worst_current_overlap_m = current_overlap_m;
        frame->smallest_extent_m = extent;
    }
}

bool ball_rigid_random_scene_risk_frame_init(
    const BallRigidRandomScene2D* scene,
    const BallRigidBody2D* bodies,
    int body_count,
    int frame_index,
    BallRigidRandomSceneRiskFrame2D* out_frame) {
    if (scene == NULL ||
        bodies == NULL ||
        body_count <= 0 ||
        body_count > BALL_RIGID_RANDOM_SCENE_MAX_BODIES ||
        body_count != scene->body_count ||
        frame_index < 0 ||
        out_frame == NULL ||
        scene->config.fixed_dt_s <= 0.0 ||
        scene->config.room_width_m <= 0.0 ||
        scene->config.room_height_m <= 0.0) {
        return false;
    }
    const BallRigidRandomSceneConfig2D* config = &scene->config;

    BallRigidRandomSceneRiskFrame2D frame;
    memset(&frame, 0, sizeof(frame));
    frame.frame_index = frame_index;
    frame.time_s = (double)frame_index * config->fixed_dt_s;
    frame.fixed_dt_s = config->fixed_dt_s;
    frame.worst_kind = BALL_RIGID_RANDOM_SCENE_RISK_KIND_NONE;
    frame.worst_body_a_id = -1;
    frame.worst_body_b_id = -1;
    frame.worst_wall_id = -1;
    frame.recommended_substeps = 1;

    for (int i = 0; i < body_count; ++i) {
        const BallRigidBody2D* body = &bodies[i];
        BallRigidRandomSceneRiskProxyBox2D box;
        if (!ball_rigid_body_validate(body) ||
            (body->shape.kind != BALL_COLLISION_SHAPE_BOX &&
             body->shape.kind != BALL_COLLISION_SHAPE_CONVEX_POLYGON)) {
            return false;
        }
        if (!ball_rigid_random_scene_risk_proxy_box_for_body(scene, body->id, &box)) {
            return false;
        }
        for (int wall_id = 0; wall_id < BALL_ROOM_WALL_COUNT; ++wall_id) {
            ++frame.wall_candidate_count;
            ball_rigid_random_scene_risk_consider_wall(config, body, box, wall_id, config->fixed_dt_s, &frame);
        }
    }

    for (int a = 0; a < body_count; ++a) {
        for (int b = a + 1; b < body_count; ++b) {
            BallRigidRandomSceneRiskProxyBox2D box_a;
            BallRigidRandomSceneRiskProxyBox2D box_b;
            if (!ball_rigid_random_scene_risk_proxy_box_for_body(scene, bodies[a].id, &box_a) ||
                !ball_rigid_random_scene_risk_proxy_box_for_body(scene, bodies[b].id, &box_b)) {
                return false;
            }
            ++frame.pair_count;
            ball_rigid_random_scene_risk_consider_pair(
                &bodies[a],
                &bodies[b],
                box_a,
                box_b,
                config->fixed_dt_s,
                &frame);
        }
    }

    ball_rigid_random_scene_risk_set_substeps(&frame);
    *out_frame = frame;
    return true;
}

static void ball_rigid_random_scene_risk_observe_counts(
    int* risk_frame_count,
    int* medium_risk_frame_count,
    int* high_risk_frame_count,
    BallRigidRandomSceneRiskFrame2D* worst_frame,
    const BallRigidRandomSceneRiskFrame2D* frame) {
    if (risk_frame_count == NULL ||
        medium_risk_frame_count == NULL ||
        high_risk_frame_count == NULL ||
        worst_frame == NULL ||
        frame == NULL) {
        return;
    }

    ++(*risk_frame_count);
    if (frame->recommended_substeps >= 4) {
        ++(*medium_risk_frame_count);
    }
    if (frame->recommended_substeps >= 8) {
        ++(*high_risk_frame_count);
    }
    if (frame->worst_score > worst_frame->worst_score ||
        *risk_frame_count == 1) {
        *worst_frame = *frame;
    }
}

void ball_rigid_random_scene_risk_summary_observe(
    BallRigidRandomSceneRiskSummary2D* summary,
    const BallRigidRandomSceneRiskFrame2D* frame) {
    if (summary == NULL || frame == NULL) {
        return;
    }
    ball_rigid_random_scene_risk_observe_counts(
        &summary->risk_frame_count,
        &summary->medium_risk_frame_count,
        &summary->high_risk_frame_count,
        &summary->worst_frame,
        frame);
}

void ball_rigid_random_scene_step_summary_observe_risk(
    BallRigidRandomSceneStepSummary2D* summary,
    const BallRigidRandomSceneRiskFrame2D* frame) {
    if (summary == NULL || frame == NULL) {
        return;
    }
    ball_rigid_random_scene_risk_observe_counts(
        &summary->risk_frame_count,
        &summary->medium_risk_frame_count,
        &summary->high_risk_frame_count,
        &summary->worst_risk_frame,
        frame);
}

void ball_rigid_random_scene_runtime_observe_risk(
    BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneRiskFrame2D* frame) {
    if (runtime == NULL || frame == NULL) {
        return;
    }
    runtime->current_risk_frame = *frame;
    ball_rigid_random_scene_risk_observe_counts(
        &runtime->risk_frame_count,
        &runtime->medium_risk_frame_count,
        &runtime->high_risk_frame_count,
        &runtime->worst_risk_frame,
        frame);
}

bool ball_rigid_random_scene_risk_summary_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneRiskSummary2D* out_summary) {
    if (config == NULL || out_summary == NULL) {
        return false;
    }

    BallRigidRandomSceneRiskSummary2D summary;
    memset(&summary, 0, sizeof(summary));
    if (!ball_rigid_random_scene_init(config, &summary.scene)) {
        return false;
    }
    summary.frame_count = BALL_RIGID_RANDOM_SCENE_STEP_FRAMES;

    BallRigidRandomSceneRuntime2D runtime;
    if (!ball_rigid_random_scene_runtime_init(config, &runtime)) {
        return false;
    }

    for (int frame = 0; frame < summary.frame_count; ++frame) {
        BallRigidRandomSceneRiskFrame2D risk_frame;
        if (!ball_rigid_random_scene_risk_frame_init(
                &summary.scene,
                runtime.bodies,
                summary.scene.body_count,
                frame,
                &risk_frame)) {
            return false;
        }
        ball_rigid_random_scene_risk_summary_observe(&summary, &risk_frame);
        if (!ball_rigid_random_scene_runtime_step(&runtime)) {
            return false;
        }
    }

    *out_summary = summary;
    return true;
}

bool ball_rigid_random_scene_risk_summary_write(
    const BallRigidRandomSceneRiskSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        summary->scene.body_count <= 0 ||
        summary->risk_frame_count <= 0 ||
        summary->scene.config.profile_name == NULL) {
        return false;
    }

    size_t offset = 0;
    char line[1024];
    const BallRigidRandomSceneRiskFrame2D* worst = &summary->worst_frame;
    int written = snprintf(
        line,
        sizeof(line),
        "random_scene_risk profile=%s seed=0x%016llx frames=%d risk_frames=%d medium_frames=%d high_frames=%d bodies=%d fixed_dt=%.6fs\n",
        summary->scene.config.profile_name,
        (unsigned long long)summary->scene.config.seed,
        summary->frame_count,
        summary->risk_frame_count,
        summary->medium_risk_frame_count,
        summary->high_risk_frame_count,
        summary->scene.body_count,
        summary->scene.config.fixed_dt_s);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_risk_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_risk_worst frame=%d time=%.6fs kind=%d body_a=%d body_b=%d wall=%d score=%.3f recommended_substeps=%d max_relative_speed=%.3fm/s max_motion_fraction=%.3f gap=%.3fm projected_overlap=%.3fm current_overlap=%.3fm smallest_extent=%.3fm pairs=%d wall_candidates=%d current_overlaps=%d projected_overlaps=%d\n",
        worst->frame_index,
        worst->time_s,
        worst->worst_kind,
        worst->worst_body_a_id,
        worst->worst_body_b_id,
        worst->worst_wall_id,
        worst->worst_score,
        worst->recommended_substeps,
        worst->max_relative_speed_mps,
        worst->max_motion_fraction,
        worst->worst_gap_m,
        worst->worst_projected_overlap_m,
        worst->worst_current_overlap_m,
        worst->smallest_extent_m,
        worst->pair_count,
        worst->wall_candidate_count,
        worst->current_overlap_count,
        worst->projected_overlap_count);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_risk_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_risk_replay command=\"./build/clang/ball_bounce_sim --rigid-random-scene-risk-summary=%s --rigid-random-seed=0x%016llx --rigid-random-profile=%s\"\n",
        summary->scene.config.profile_name,
        (unsigned long long)summary->scene.config.seed,
        summary->scene.config.profile_name);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_risk_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    return ball_rigid_random_scene_risk_append(
        buffer,
        buffer_size,
        &offset,
        "random_scene_risk_scope adaptive_substeps=separate_mode toi=separate_mode sdl=report_only reports=metrics_only worker=deferred shared_api=deferred runtime_default=random_desktop_validation_loop runtime_behavior=risk_metrics_only");
}
