// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_random_scene_toi_2d.h"

#include "physics/collision2d/collision_contacts_2d.h"
#include "physics/rigid2d/rigid_random_scene_adaptive_step_2d.h"
#include "physics/rigid2d/rigid_random_scene_risk_2d.h"

#include <float.h>
#include <stdio.h>
#include <string.h>

static bool ball_rigid_random_scene_toi_append(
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

static bool ball_rigid_random_scene_body_box_aabb(
    const BallRigidBody2D* body,
    BallCollisionAabb2D* out_aabb) {
    if (body == NULL ||
        out_aabb == NULL ||
        body->shape.kind != BALL_COLLISION_SHAPE_BOX ||
        body->shape.data.box.half_width_m <= 0.0 ||
        body->shape.data.box.half_height_m <= 0.0) {
        return false;
    }
    const double half_width = body->shape.data.box.half_width_m;
    const double half_height = body->shape.data.box.half_height_m;
    out_aabb->min_x = body->position_m.x - half_width;
    out_aabb->max_x = body->position_m.x + half_width;
    out_aabb->min_y = body->position_m.y - half_height;
    out_aabb->max_y = body->position_m.y + half_height;
    return true;
}

static bool ball_rigid_random_scene_interval_toi(
    double min_a,
    double max_a,
    double min_b,
    double max_b,
    double velocity,
    double* out_entry_s,
    double* out_exit_s) {
    if (out_entry_s == NULL || out_exit_s == NULL || min_a > max_a || min_b > max_b) {
        return false;
    }
    if (velocity > 0.0) {
        *out_entry_s = (min_b - max_a) / velocity;
        *out_exit_s = (max_b - min_a) / velocity;
    } else if (velocity < 0.0) {
        *out_entry_s = (max_b - min_a) / velocity;
        *out_exit_s = (min_b - max_a) / velocity;
    } else {
        if (max_a < min_b || max_b < min_a) {
            return false;
        }
        *out_entry_s = -DBL_MAX;
        *out_exit_s = DBL_MAX;
    }
    return true;
}

static bool ball_rigid_random_scene_pair_toi(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    double dt_s,
    double* out_toi_s) {
    if (body_a == NULL || body_b == NULL || out_toi_s == NULL || dt_s <= 0.0) {
        return false;
    }

    BallCollisionAabb2D aabb_a;
    BallCollisionAabb2D aabb_b;
    if (!ball_rigid_random_scene_body_box_aabb(body_a, &aabb_a) ||
        !ball_rigid_random_scene_body_box_aabb(body_b, &aabb_b)) {
        return false;
    }

    const bool overlapping =
        aabb_a.min_x <= aabb_b.max_x &&
        aabb_a.max_x >= aabb_b.min_x &&
        aabb_a.min_y <= aabb_b.max_y &&
        aabb_a.max_y >= aabb_b.min_y;
    if (overlapping) {
        return false;
    }

    const double relative_vx = body_a->velocity_mps.x - body_b->velocity_mps.x;
    const double relative_vy = body_a->velocity_mps.y - body_b->velocity_mps.y;
    double entry_x = 0.0;
    double exit_x = 0.0;
    double entry_y = 0.0;
    double exit_y = 0.0;
    if (!ball_rigid_random_scene_interval_toi(
            aabb_a.min_x,
            aabb_a.max_x,
            aabb_b.min_x,
            aabb_b.max_x,
            relative_vx,
            &entry_x,
            &exit_x) ||
        !ball_rigid_random_scene_interval_toi(
            aabb_a.min_y,
            aabb_a.max_y,
            aabb_b.min_y,
            aabb_b.max_y,
            relative_vy,
            &entry_y,
            &exit_y)) {
        return false;
    }

    const double entry = entry_x > entry_y ? entry_x : entry_y;
    const double exit = exit_x < exit_y ? exit_x : exit_y;
    if (entry > exit || exit < 0.0 || entry > dt_s) {
        return false;
    }

    *out_toi_s = entry < 0.0 ? 0.0 : entry;
    return true;
}

static bool ball_rigid_random_scene_wall_toi(
    const BallRigidBody2D* body,
    double room_width_m,
    double room_height_m,
    double dt_s,
    double* out_toi_s,
    int* out_wall_id) {
    if (body == NULL || out_toi_s == NULL || out_wall_id == NULL || dt_s <= 0.0) {
        return false;
    }
    if (body->shape.kind != BALL_COLLISION_SHAPE_BOX) {
        return false;
    }

    const double half_width = body->shape.data.box.half_width_m;
    const double half_height = body->shape.data.box.half_height_m;
    double best_toi = DBL_MAX;
    int best_wall = -1;
    if (body->velocity_mps.x < 0.0) {
        const double t = (half_width - body->position_m.x) / body->velocity_mps.x;
        if (t >= 0.0 && t <= dt_s && t < best_toi) {
            best_toi = t;
            best_wall = BALL_ROOM_WALL_LEFT;
        }
    } else if (body->velocity_mps.x > 0.0) {
        const double t = (room_width_m - half_width - body->position_m.x) / body->velocity_mps.x;
        if (t >= 0.0 && t <= dt_s && t < best_toi) {
            best_toi = t;
            best_wall = BALL_ROOM_WALL_RIGHT;
        }
    }

    if (body->velocity_mps.y < 0.0) {
        const double t = (half_height - body->position_m.y) / body->velocity_mps.y;
        if (t >= 0.0 && t <= dt_s && t < best_toi) {
            best_toi = t;
            best_wall = BALL_ROOM_WALL_FLOOR;
        }
    } else if (body->velocity_mps.y > 0.0) {
        const double t = (room_height_m - half_height - body->position_m.y) / body->velocity_mps.y;
        if (t >= 0.0 && t <= dt_s && t < best_toi) {
            best_toi = t;
            best_wall = BALL_ROOM_WALL_CEILING;
        }
    }

    if (best_wall < 0) {
        return false;
    }
    *out_toi_s = best_toi;
    *out_wall_id = best_wall;
    return true;
}

bool ball_rigid_random_scene_toi_frame_init(
    const BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneRiskFrame2D* risk_frame,
    BallRigidRandomSceneToiFrame2D* out_frame) {
    if (runtime == NULL || risk_frame == NULL || out_frame == NULL || runtime->scene.config.fixed_dt_s <= 0.0) {
        return false;
    }

    memset(out_frame, 0, sizeof(*out_frame));
    out_frame->frame_index = runtime->frame_index;
    out_frame->hit_kind = BALL_RIGID_RANDOM_SCENE_TOI_KIND_NONE;
    out_frame->body_a_id = -1;
    out_frame->body_b_id = -1;
    out_frame->wall_id = -1;
    out_frame->fixed_dt_s = runtime->scene.config.fixed_dt_s;
    out_frame->toi_s = runtime->scene.config.fixed_dt_s;
    out_frame->pre_max_overlap_m = runtime->max_overlap_m;
    out_frame->post_max_overlap_m = runtime->max_overlap_m;
    out_frame->risk_score = risk_frame->worst_score;

    double best_toi = runtime->scene.config.fixed_dt_s;
    for (int i = 0; i < runtime->scene.body_count; ++i) {
        double wall_toi = 0.0;
        int wall_id = -1;
        if (ball_rigid_random_scene_wall_toi(
                &runtime->bodies[i],
                runtime->scene.config.room_width_m,
                runtime->scene.config.room_height_m,
                runtime->scene.config.fixed_dt_s,
                &wall_toi,
                &wall_id)) {
            ++out_frame->candidate_count;
            if (wall_toi < best_toi) {
                best_toi = wall_toi;
                out_frame->hit_kind = BALL_RIGID_RANDOM_SCENE_TOI_KIND_WALL;
                out_frame->body_a_id = runtime->bodies[i].id;
                out_frame->body_b_id = -1;
                out_frame->wall_id = wall_id;
            }
        }
    }

    for (int a = 0; a < runtime->scene.body_count; ++a) {
        for (int b = a + 1; b < runtime->scene.body_count; ++b) {
            double pair_toi = 0.0;
            if (ball_rigid_random_scene_pair_toi(
                    &runtime->bodies[a],
                    &runtime->bodies[b],
                    runtime->scene.config.fixed_dt_s,
                    &pair_toi)) {
                ++out_frame->candidate_count;
                if (pair_toi < best_toi) {
                    best_toi = pair_toi;
                    out_frame->hit_kind = BALL_RIGID_RANDOM_SCENE_TOI_KIND_PAIR;
                    out_frame->body_a_id = runtime->bodies[a].id;
                    out_frame->body_b_id = runtime->bodies[b].id;
                    out_frame->wall_id = -1;
                }
            }
        }
    }

    if (out_frame->hit_kind != BALL_RIGID_RANDOM_SCENE_TOI_KIND_NONE) {
        out_frame->toi_s = best_toi;
    }
    return true;
}

void ball_rigid_random_scene_runtime_observe_toi_frame(
    BallRigidRandomSceneRuntime2D* runtime,
    const BallRigidRandomSceneToiFrame2D* frame) {
    if (runtime == NULL || frame == NULL) {
        return;
    }
    runtime->current_toi_frame = *frame;
    if (frame->used_toi) {
        ++runtime->toi_frame_count;
    }
    if (frame->hit_kind != BALL_RIGID_RANDOM_SCENE_TOI_KIND_NONE) {
        ++runtime->toi_hit_frame_count;
    }
    if (frame->fallback_used) {
        ++runtime->toi_fallback_frame_count;
    }
    if (frame->used_toi &&
        (runtime->worst_toi_frame.used_toi == 0 ||
         frame->risk_score > runtime->worst_toi_frame.risk_score)) {
        runtime->worst_toi_frame = *frame;
    }
}

bool ball_rigid_random_scene_runtime_step_toi(BallRigidRandomSceneRuntime2D* runtime) {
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

    BallRigidRandomSceneToiFrame2D toi_frame;
    if (!ball_rigid_random_scene_toi_frame_init(runtime, &risk_frame, &toi_frame)) {
        return false;
    }

    const double start_impulse = runtime->total_normal_impulse_kg_mps;
    const double start_correction = runtime->total_correction_depth_m;
    int frame_contact_count = 0;
    const double dt_s = runtime->scene.config.fixed_dt_s;
    if (toi_frame.hit_kind == BALL_RIGID_RANDOM_SCENE_TOI_KIND_NONE ||
        adaptive_frame.applied_substeps <= 1) {
        toi_frame.fallback_used = 1;
        for (int substep = 0; substep < adaptive_frame.applied_substeps; ++substep) {
            int contact_count = 0;
            if (!ball_rigid_random_scene_runtime_integrate_dt(runtime, adaptive_frame.substep_dt_s, &contact_count)) {
                return false;
            }
            frame_contact_count += contact_count;
        }
    } else {
        const double contact_epsilon_s = dt_s * 0.02;
        double first_segment_dt_s = toi_frame.toi_s + contact_epsilon_s;
        if (first_segment_dt_s > dt_s) {
            first_segment_dt_s = dt_s;
        }
        if (first_segment_dt_s < dt_s * 0.001) {
            first_segment_dt_s = dt_s * 0.001;
        }

        int contact_count = 0;
        if (!ball_rigid_random_scene_runtime_integrate_dt(runtime, first_segment_dt_s, &contact_count)) {
            return false;
        }
        frame_contact_count += contact_count;
        toi_frame.used_toi = 1;
        toi_frame.first_segment_dt_s = first_segment_dt_s;
        toi_frame.remaining_dt_s = dt_s - first_segment_dt_s;

        const int remaining_substeps = adaptive_frame.applied_substeps;
        const double remaining_substep_dt_s = toi_frame.remaining_dt_s > 0.0
            ? toi_frame.remaining_dt_s / (double)remaining_substeps
            : 0.0;
        for (int substep = 0; substep < remaining_substeps && remaining_substep_dt_s > 0.0; ++substep) {
            contact_count = 0;
            if (!ball_rigid_random_scene_runtime_integrate_dt(runtime, remaining_substep_dt_s, &contact_count)) {
                return false;
            }
            frame_contact_count += contact_count;
        }
    }

    adaptive_frame.contact_count = frame_contact_count;
    adaptive_frame.post_max_overlap_m = runtime->max_overlap_m;
    adaptive_frame.total_normal_impulse_kg_mps = runtime->total_normal_impulse_kg_mps - start_impulse;
    adaptive_frame.total_correction_depth_m = runtime->total_correction_depth_m - start_correction;
    toi_frame.contact_count = frame_contact_count;
    toi_frame.fallback_substeps = adaptive_frame.applied_substeps;
    toi_frame.post_max_overlap_m = runtime->max_overlap_m;

    runtime->frame_index += 1;
    runtime->last_contact_count = frame_contact_count;
    ball_rigid_random_scene_runtime_observe_adaptive_frame(runtime, &adaptive_frame);
    ball_rigid_random_scene_runtime_observe_toi_frame(runtime, &toi_frame);
    return runtime->invalid_number_count == 0;
}

bool ball_rigid_random_scene_toi_summary_init(
    const BallRigidRandomSceneConfig2D* config,
    BallRigidRandomSceneToiSummary2D* out_summary) {
    if (config == NULL || out_summary == NULL) {
        return false;
    }

    BallRigidRandomSceneRuntime2D fixed_runtime;
    BallRigidRandomSceneRuntime2D adaptive_runtime;
    BallRigidRandomSceneRuntime2D toi_runtime;
    if (!ball_rigid_random_scene_runtime_init(config, &fixed_runtime) ||
        !ball_rigid_random_scene_runtime_init(config, &adaptive_runtime) ||
        !ball_rigid_random_scene_runtime_init(config, &toi_runtime)) {
        return false;
    }

    for (int frame = 0; frame < BALL_RIGID_RANDOM_SCENE_STEP_FRAMES; ++frame) {
        if (!ball_rigid_random_scene_runtime_step(&fixed_runtime) ||
            !ball_rigid_random_scene_runtime_step_adaptive(&adaptive_runtime) ||
            !ball_rigid_random_scene_runtime_step_toi(&toi_runtime)) {
            return false;
        }
    }

    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->scene = toi_runtime.scene;
    out_summary->frame_count = BALL_RIGID_RANDOM_SCENE_STEP_FRAMES;
    out_summary->toi_frame_count = toi_runtime.toi_frame_count;
    out_summary->toi_hit_frame_count = toi_runtime.toi_hit_frame_count;
    out_summary->fallback_frame_count = toi_runtime.toi_fallback_frame_count;
    out_summary->fixed_total_contacts_solved = fixed_runtime.total_contacts_solved;
    out_summary->adaptive_total_contacts_solved = adaptive_runtime.total_contacts_solved;
    out_summary->toi_total_contacts_solved = toi_runtime.total_contacts_solved;
    out_summary->fixed_max_overlap_m = fixed_runtime.max_overlap_m;
    out_summary->adaptive_max_overlap_m = adaptive_runtime.max_overlap_m;
    out_summary->toi_max_overlap_m = toi_runtime.max_overlap_m;
    out_summary->adaptive_to_toi_reduction_m = adaptive_runtime.max_overlap_m - toi_runtime.max_overlap_m;
    out_summary->worst_toi_frame = toi_runtime.worst_toi_frame;
    out_summary->worst_risk_frame = toi_runtime.worst_risk_frame;
    return true;
}

bool ball_rigid_random_scene_toi_summary_write(
    const BallRigidRandomSceneToiSummary2D* summary,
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
    const BallRigidRandomSceneToiFrame2D* worst = &summary->worst_toi_frame;
    int written = snprintf(
        line,
        sizeof(line),
        "random_scene_toi profile=%s seed=0x%016llx frames=%d toi_frames=%d toi_hit_frames=%d fallback_frames=%d fixed_max_overlap=%.3fm adaptive_max_overlap=%.3fm toi_max_overlap=%.3fm adaptive_to_toi_reduction=%.3fm fixed_contacts=%d adaptive_contacts=%d toi_contacts=%d\n",
        summary->scene.config.profile_name,
        (unsigned long long)summary->scene.config.seed,
        summary->frame_count,
        summary->toi_frame_count,
        summary->toi_hit_frame_count,
        summary->fallback_frame_count,
        summary->fixed_max_overlap_m,
        summary->adaptive_max_overlap_m,
        summary->toi_max_overlap_m,
        summary->adaptive_to_toi_reduction_m,
        summary->fixed_total_contacts_solved,
        summary->adaptive_total_contacts_solved,
        summary->toi_total_contacts_solved);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_toi_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_toi_worst frame=%d kind=%d body_a=%d body_b=%d wall=%d toi=%.6fs first_segment=%.6fs remaining=%.6fs risk_score=%.3f candidates=%d fallback_substeps=%d contacts=%d\n",
        worst->frame_index,
        worst->hit_kind,
        worst->body_a_id,
        worst->body_b_id,
        worst->wall_id,
        worst->toi_s,
        worst->first_segment_dt_s,
        worst->remaining_dt_s,
        worst->risk_score,
        worst->candidate_count,
        worst->fallback_substeps,
        worst->contact_count);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_toi_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_toi_replay command=\"./build/clang/ball_bounce_sim --rigid-random-scene-toi-summary=%s --rigid-random-seed=0x%016llx --rigid-random-profile=%s\"\n",
        summary->scene.config.profile_name,
        (unsigned long long)summary->scene.config.seed,
        summary->scene.config.profile_name);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_toi_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    return ball_rigid_random_scene_toi_append(
        buffer,
        buffer_size,
        &offset,
        "random_scene_toi_scope toi=proxy_box_wall_and_box_box adaptive_substeps=fallback exact_compound=deferred exact_polygon=deferred worker=deferred shared_api=deferred runtime_default=random_desktop_validation_loop");
}
