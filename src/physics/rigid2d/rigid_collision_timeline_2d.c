// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_collision_timeline_2d.h"

#include "physics/collision2d/collision_contacts_2d.h"

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

enum {
    BALL_RIGID_COLLISION_TIMELINE_BODY_A_ID = 751,
    BALL_RIGID_COLLISION_TIMELINE_BODY_B_ID = 752,
    BALL_RIGID_COLLISION_TIMELINE_FRAME_COUNT = 96,
    BALL_RIGID_COLLISION_TIMELINE_FIXED_TICK_HZ = 60,
    BALL_RIGID_COLLISION_TIMELINE_SAMPLE_STRIDE = 12
};

static const char* kRigidCollisionTimelineProfile = "rigid_collision_timeline_v1";
static const char* kRigidCollisionTimelineScene = "rigid_pair_square_head_on_equal_mass_timeline_v1";
static const char* kRigidCollisionTimelineFixture = "rigid_pair_square_head_on_equal_mass_v1";

static int timeline_ensure_directory_exists(const char* path) {
    char buffer[PATH_MAX];
    size_t len;
    char* cursor;

    if (path == NULL || path[0] == '\0') {
        errno = EINVAL;
        return -1;
    }

    len = strlen(path);
    if (len >= sizeof(buffer)) {
        errno = ENAMETOOLONG;
        return -1;
    }

    memcpy(buffer, path, len + 1);
    for (cursor = buffer + 1; *cursor != '\0'; ++cursor) {
        if (*cursor == '/') {
            *cursor = '\0';
            if (mkdir(buffer, 0755) != 0 && errno != EEXIST) {
                return -1;
            }
            *cursor = '/';
        }
    }

    if (mkdir(buffer, 0755) != 0 && errno != EEXIST) {
        return -1;
    }
    return 0;
}

static double timeline_vec_dot(BallCollisionVec2 a, BallCollisionVec2 b) {
    return a.x * b.x + a.y * b.y;
}

static double timeline_vec_cross(BallCollisionVec2 a, BallCollisionVec2 b) {
    return a.x * b.y - a.y * b.x;
}

static BallCollisionVec2 timeline_vec_sub(BallCollisionVec2 a, BallCollisionVec2 b) {
    return ball_collision_vec2(a.x - b.x, a.y - b.y);
}

static double timeline_vec_length(BallCollisionVec2 value) {
    return sqrt(timeline_vec_dot(value, value));
}

static BallCollisionVec2 timeline_linear_momentum(const BallRigidBody2D* body) {
    if (body == NULL || body->is_static) {
        return ball_collision_vec2(0.0, 0.0);
    }
    return ball_collision_vec2(
        body->velocity_mps.x * body->mass_kg,
        body->velocity_mps.y * body->mass_kg);
}

static BallCollisionVec2 timeline_total_linear_momentum(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b) {
    const BallCollisionVec2 momentum_a = timeline_linear_momentum(body_a);
    const BallCollisionVec2 momentum_b = timeline_linear_momentum(body_b);
    return ball_collision_vec2(momentum_a.x + momentum_b.x, momentum_a.y + momentum_b.y);
}

static double timeline_body_angular_momentum(const BallRigidBody2D* body) {
    if (body == NULL || body->is_static) {
        return 0.0;
    }
    const BallCollisionVec2 linear_momentum = timeline_linear_momentum(body);
    return timeline_vec_cross(body->position_m, linear_momentum) +
           body->inertia_kg_m2 * body->angular_velocity_radps;
}

static double timeline_total_angular_momentum(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b) {
    return timeline_body_angular_momentum(body_a) + timeline_body_angular_momentum(body_b);
}

static double timeline_body_kinetic_energy(const BallRigidBody2D* body) {
    if (body == NULL || body->is_static) {
        return 0.0;
    }
    return 0.5 * body->mass_kg * timeline_vec_dot(body->velocity_mps, body->velocity_mps) +
           0.5 * body->inertia_kg_m2 * body->angular_velocity_radps * body->angular_velocity_radps;
}

static double timeline_total_kinetic_energy(
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b) {
    return timeline_body_kinetic_energy(body_a) + timeline_body_kinetic_energy(body_b);
}

static double timeline_box_separation_m(const BallRigidBody2D* body_a, const BallRigidBody2D* body_b) {
    const double center_dx = fabs(body_b->position_m.x - body_a->position_m.x);
    return center_dx - body_a->shape.data.box.half_width_m - body_b->shape.data.box.half_width_m;
}

static void timeline_integrate_body(BallRigidBody2D* body, double dt_s) {
    body->position_m.x += body->velocity_mps.x * dt_s;
    body->position_m.y += body->velocity_mps.y * dt_s;
    body->angle_rad += body->angular_velocity_radps * dt_s;
}

static void timeline_init_dynamic_square(
    BallRigidBody2D* out_body,
    int id,
    BallCollisionVec2 position_m,
    BallCollisionVec2 velocity_mps) {
    BallRigidBody2D body = {0};
    body.id = id;
    body.shape.kind = BALL_COLLISION_SHAPE_BOX;
    body.shape.offset_m = ball_collision_vec2(0.0, 0.0);
    body.shape.data.box.half_width_m = 0.5;
    body.shape.data.box.half_height_m = 0.5;
    body.position_m = position_m;
    body.velocity_mps = velocity_mps;
    body.angle_rad = 0.0;
    body.angular_velocity_radps = 0.0;
    body.mass_kg = 1.0;
    body.inverse_mass = 1.0;
    body.inertia_kg_m2 = 1.0 / 6.0;
    body.inverse_inertia = 6.0;
    body.material.restitution = 1.0;
    body.material.friction = 0.0;
    body.is_static = false;
    body.lock_rotation = false;
    *out_body = body;
}

static bool timeline_store_sample(
    BallRigidCollisionTimelineSummary2D* summary,
    int frame_index,
    double time_s,
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    int contact_count) {
    if (summary->sample_count < 0 ||
        summary->sample_count >= BALL_RIGID_COLLISION_TIMELINE_MAX_SAMPLES ||
        body_a == NULL ||
        body_b == NULL) {
        return false;
    }

    BallRigidCollisionTimelineSample2D* sample = &summary->samples[summary->sample_count++];
    sample->frame_index = frame_index;
    sample->time_s = time_s;
    sample->body_a = *body_a;
    sample->body_b = *body_b;
    sample->contact_count = contact_count;
    return true;
}

static bool timeline_store_frame(
    BallRigidCollisionTimelineSummary2D* summary,
    int frame_index,
    double time_s,
    const BallRigidBody2D* body_a,
    const BallRigidBody2D* body_b,
    const BallContactManifold2D* contact,
    int contact_count) {
    if (summary->frame_record_count < 0 ||
        summary->frame_record_count >= BALL_RIGID_COLLISION_TIMELINE_MAX_FRAMES ||
        body_a == NULL ||
        body_b == NULL) {
        return false;
    }

    BallRigidCollisionTimelineFrame2D* frame = &summary->frames[summary->frame_record_count++];
    frame->frame_index = frame_index;
    frame->time_s = time_s;
    frame->body_a = *body_a;
    frame->body_b = *body_b;
    frame->contact = contact != NULL ? *contact : ball_contact_manifold_zero();
    frame->contact_count = contact_count;
    return true;
}

static void timeline_finalize_metrics(BallRigidCollisionTimelineSummary2D* summary) {
    summary->linear_momentum_initial_kg_mps = timeline_total_linear_momentum(
        &summary->initial_body_a,
        &summary->initial_body_b);
    summary->linear_momentum_final_kg_mps = timeline_total_linear_momentum(
        &summary->final_body_a,
        &summary->final_body_b);
    summary->linear_momentum_drift_kg_mps = timeline_vec_length(timeline_vec_sub(
        summary->linear_momentum_final_kg_mps,
        summary->linear_momentum_initial_kg_mps));
    summary->angular_momentum_initial_kg_m2ps = timeline_total_angular_momentum(
        &summary->initial_body_a,
        &summary->initial_body_b);
    summary->angular_momentum_final_kg_m2ps = timeline_total_angular_momentum(
        &summary->final_body_a,
        &summary->final_body_b);
    summary->angular_momentum_drift_kg_m2ps = fabs(
        summary->angular_momentum_final_kg_m2ps - summary->angular_momentum_initial_kg_m2ps);
    summary->kinetic_energy_initial_j = timeline_total_kinetic_energy(
        &summary->initial_body_a,
        &summary->initial_body_b);
    summary->kinetic_energy_final_j = timeline_total_kinetic_energy(
        &summary->final_body_a,
        &summary->final_body_b);
    summary->kinetic_energy_ratio = summary->kinetic_energy_initial_j > 0.0 ?
        summary->kinetic_energy_final_j / summary->kinetic_energy_initial_j :
        0.0;
    summary->final_separation_m = timeline_box_separation_m(&summary->final_body_a, &summary->final_body_b);
    summary->final_separated = summary->final_separation_m > 0.0;
    summary->runtime_behavior_summary_only = true;
}

bool ball_rigid_collision_timeline_summary_init(
    const char* profile_name,
    BallRigidCollisionTimelineSummary2D* out_summary) {
    if (out_summary == NULL ||
        profile_name == NULL ||
        strcmp(profile_name, kRigidCollisionTimelineProfile) != 0) {
        return false;
    }

    BallRigidCollisionTimelineSummary2D summary = {0};
    BallRigidBody2D body_a = {0};
    BallRigidBody2D body_b = {0};
    const double dt_s = 1.0 / (double)BALL_RIGID_COLLISION_TIMELINE_FIXED_TICK_HZ;
    const BallRigidSolverConfig2D solver_config = {
        .restitution = 1.0,
        .positional_correction_percent = 0.8,
        .positional_slop_m = 0.0,
        .enable_friction = false,
        .friction_coefficient = 0.0,
    };

    timeline_init_dynamic_square(
        &body_a,
        BALL_RIGID_COLLISION_TIMELINE_BODY_A_ID,
        ball_collision_vec2(-1.25, 0.0),
        ball_collision_vec2(1.0, 0.0));
    timeline_init_dynamic_square(
        &body_b,
        BALL_RIGID_COLLISION_TIMELINE_BODY_B_ID,
        ball_collision_vec2(1.25, 0.0),
        ball_collision_vec2(-1.0, 0.0));

    summary.profile_name = kRigidCollisionTimelineProfile;
    summary.scene_name = kRigidCollisionTimelineScene;
    summary.fixture_name = kRigidCollisionTimelineFixture;
    summary.frame_count = BALL_RIGID_COLLISION_TIMELINE_FRAME_COUNT;
    summary.fixed_tick_hz = BALL_RIGID_COLLISION_TIMELINE_FIXED_TICK_HZ;
    summary.dt_s = dt_s;
    summary.sample_stride = BALL_RIGID_COLLISION_TIMELINE_SAMPLE_STRIDE;
    summary.first_contact_frame = -1;
    summary.first_contact_time_s = -1.0;
    summary.first_contact = ball_contact_manifold_zero();
    summary.initial_body_a = body_a;
    summary.initial_body_b = body_b;

    if (!timeline_store_frame(&summary, 0, 0.0, &body_a, &body_b, NULL, 0) ||
        !timeline_store_sample(&summary, 0, 0.0, &body_a, &body_b, 0)) {
        return false;
    }

    for (int frame = 1; frame <= BALL_RIGID_COLLISION_TIMELINE_FRAME_COUNT; ++frame) {
        BallContactManifold2D contact = ball_contact_manifold_zero();
        BallRigidSolverResult2D solver_result = {0};
        int contact_count;

        timeline_integrate_body(&body_a, dt_s);
        timeline_integrate_body(&body_b, dt_s);

        contact_count = ball_contact_box_box_axis_aligned(
            body_a.id,
            body_b.id,
            body_a.position_m,
            body_a.shape.data.box.half_width_m,
            body_a.shape.data.box.half_height_m,
            body_b.position_m,
            body_b.shape.data.box.half_width_m,
            body_b.shape.data.box.half_height_m,
            &contact);
        if (contact_count > 0) {
            if (summary.first_contact_frame < 0) {
                summary.first_contact_frame = frame;
                summary.first_contact_time_s = (double)frame * dt_s;
                summary.first_contact = contact;
                summary.had_contact = true;
            }
            if (!ball_rigid_solver_apply_contact(&body_a, &body_b, &contact, solver_config, &solver_result)) {
                return false;
            }
            if (summary.first_contact_frame == frame) {
                summary.first_solver_result = solver_result;
            }
        }

        if (!timeline_store_frame(
                &summary,
                frame,
                (double)frame * dt_s,
                &body_a,
                &body_b,
                &contact,
                contact_count)) {
            return false;
        }

        if ((frame % BALL_RIGID_COLLISION_TIMELINE_SAMPLE_STRIDE) == 0 ||
            frame == BALL_RIGID_COLLISION_TIMELINE_FRAME_COUNT) {
            if (!timeline_store_sample(&summary, frame, (double)frame * dt_s, &body_a, &body_b, contact_count)) {
                return false;
            }
        }
    }

    summary.final_body_a = body_a;
    summary.final_body_b = body_b;
    timeline_finalize_metrics(&summary);
    *out_summary = summary;
    return true;
}

bool ball_rigid_collision_timeline_write_text_summary(
    const BallRigidCollisionTimelineSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }

    const int written = snprintf(
        buffer,
        buffer_size,
        "rigid_collision_timeline profile=%s scene=%s fixture=%s frames=%d fixed_tick_hz=%d dt=%.6fs sample_stride=%d samples=%d bodies=%d/%d\n"
        "timeline_initial body_a pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s body_b pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s separation=%.3fm\n"
        "timeline_first_contact frame=%d time=%.6fs contacts=%d depth=%.3fm normal=(%.3f,%.3f) impulse=%.3fkg_mps\n"
        "timeline_final body_a pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s body_b pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s separation=%.3fm\n"
        "timeline_metrics linear_momentum_initial=(%.3f,%.3f)kg_mps linear_momentum_final=(%.3f,%.3f)kg_mps drift=%.6fkg_mps angular_momentum_initial=%.3fkg_m2ps angular_momentum_final=%.3fkg_m2ps drift=%.6fkg_m2ps kinetic_energy_initial=%.3fJ kinetic_energy_final=%.3fJ ratio=%.6f\n"
        "timeline_flags had_contact=%d final_separated=%d runtime_behavior=summary_only",
        summary->profile_name,
        summary->scene_name,
        summary->fixture_name,
        summary->frame_count,
        summary->fixed_tick_hz,
        summary->dt_s,
        summary->sample_stride,
        summary->sample_count,
        summary->initial_body_a.id,
        summary->initial_body_b.id,
        summary->initial_body_a.position_m.x,
        summary->initial_body_a.position_m.y,
        summary->initial_body_a.velocity_mps.x,
        summary->initial_body_a.velocity_mps.y,
        summary->initial_body_b.position_m.x,
        summary->initial_body_b.position_m.y,
        summary->initial_body_b.velocity_mps.x,
        summary->initial_body_b.velocity_mps.y,
        timeline_box_separation_m(&summary->initial_body_a, &summary->initial_body_b),
        summary->first_contact_frame,
        summary->first_contact_time_s,
        summary->first_contact.contact_point_count,
        summary->first_contact.penetration_depth_m,
        summary->first_contact.normal_from_a_to_b.x,
        summary->first_contact.normal_from_a_to_b.y,
        summary->first_solver_result.normal_impulse_kg_mps,
        summary->final_body_a.position_m.x,
        summary->final_body_a.position_m.y,
        summary->final_body_a.velocity_mps.x,
        summary->final_body_a.velocity_mps.y,
        summary->final_body_b.position_m.x,
        summary->final_body_b.position_m.y,
        summary->final_body_b.velocity_mps.x,
        summary->final_body_b.velocity_mps.y,
        summary->final_separation_m,
        summary->linear_momentum_initial_kg_mps.x,
        summary->linear_momentum_initial_kg_mps.y,
        summary->linear_momentum_final_kg_mps.x,
        summary->linear_momentum_final_kg_mps.y,
        summary->linear_momentum_drift_kg_mps,
        summary->angular_momentum_initial_kg_m2ps,
        summary->angular_momentum_final_kg_m2ps,
        summary->angular_momentum_drift_kg_m2ps,
        summary->kinetic_energy_initial_j,
        summary->kinetic_energy_final_j,
        summary->kinetic_energy_ratio,
        summary->had_contact ? 1 : 0,
        summary->final_separated ? 1 : 0);

    return written > 0 && (size_t)written < buffer_size;
}

bool ball_rigid_collision_timeline_write_json_summary(
    const BallRigidCollisionTimelineSummary2D* summary,
    const char* output_path) {
    if (summary == NULL || output_path == NULL || output_path[0] == '\0') {
        errno = EINVAL;
        return false;
    }

    FILE* stream = fopen(output_path, "w");
    if (stream == NULL) {
        return false;
    }

    fprintf(stream, "{\n");
    fprintf(stream, "  \"summary_mode\": \"rigid_collision_timeline\",\n");
    fprintf(stream, "  \"profile\": \"%s\",\n", summary->profile_name);
    fprintf(stream, "  \"scene\": \"%s\",\n", summary->scene_name);
    fprintf(stream, "  \"fixture\": \"%s\",\n", summary->fixture_name);
    fprintf(stream, "  \"frames\": %d,\n", summary->frame_count);
    fprintf(stream, "  \"fixed_tick_hz\": %d,\n", summary->fixed_tick_hz);
    fprintf(stream, "  \"dt_s\": %.6f,\n", summary->dt_s);
    fprintf(stream, "  \"first_contact\": {\n");
    fprintf(stream, "    \"frame\": %d,\n", summary->first_contact_frame);
    fprintf(stream, "    \"time_s\": %.6f,\n", summary->first_contact_time_s);
    fprintf(stream, "    \"contact_points\": %d,\n", summary->first_contact.contact_point_count);
    fprintf(stream, "    \"depth_m\": %.6f,\n", summary->first_contact.penetration_depth_m);
    fprintf(stream, "    \"normal\": [%.6f, %.6f],\n", summary->first_contact.normal_from_a_to_b.x, summary->first_contact.normal_from_a_to_b.y);
    fprintf(stream, "    \"normal_impulse_kg_mps\": %.6f\n", summary->first_solver_result.normal_impulse_kg_mps);
    fprintf(stream, "  },\n");
    fprintf(stream, "  \"final\": {\n");
    fprintf(stream, "    \"body_a_position_m\": [%.6f, %.6f],\n", summary->final_body_a.position_m.x, summary->final_body_a.position_m.y);
    fprintf(stream, "    \"body_a_velocity_mps\": [%.6f, %.6f],\n", summary->final_body_a.velocity_mps.x, summary->final_body_a.velocity_mps.y);
    fprintf(stream, "    \"body_b_position_m\": [%.6f, %.6f],\n", summary->final_body_b.position_m.x, summary->final_body_b.position_m.y);
    fprintf(stream, "    \"body_b_velocity_mps\": [%.6f, %.6f],\n", summary->final_body_b.velocity_mps.x, summary->final_body_b.velocity_mps.y);
    fprintf(stream, "    \"separation_m\": %.6f\n", summary->final_separation_m);
    fprintf(stream, "  },\n");
    fprintf(stream, "  \"metrics\": {\n");
    fprintf(stream, "    \"linear_momentum_drift_kg_mps\": %.6f,\n", summary->linear_momentum_drift_kg_mps);
    fprintf(stream, "    \"angular_momentum_drift_kg_m2ps\": %.6f,\n", summary->angular_momentum_drift_kg_m2ps);
    fprintf(stream, "    \"kinetic_energy_ratio\": %.6f\n", summary->kinetic_energy_ratio);
    fprintf(stream, "  },\n");
    fprintf(stream, "  \"samples\": [\n");
    for (int i = 0; i < summary->sample_count; ++i) {
        const BallRigidCollisionTimelineSample2D* sample = &summary->samples[i];
        fprintf(stream,
                "    {\"frame\": %d, \"time_s\": %.6f, \"body_a_position_m\": [%.6f, %.6f], \"body_b_position_m\": [%.6f, %.6f], \"contact_count\": %d}%s\n",
                sample->frame_index,
                sample->time_s,
                sample->body_a.position_m.x,
                sample->body_a.position_m.y,
                sample->body_b.position_m.x,
                sample->body_b.position_m.y,
                sample->contact_count,
                i + 1 < summary->sample_count ? "," : "");
    }
    fprintf(stream, "  ],\n");
    fprintf(stream, "  \"artifacts\": {\n");
    fprintf(stream, "    \"timeline_summary_json\": \"timeline_summary.json\",\n");
    fprintf(stream, "    \"frames_dir\": \"frames\",\n");
    fprintf(stream, "    \"preview_mp4\": null\n");
    fprintf(stream, "  },\n");
    fprintf(stream, "  \"runtime_behavior\": \"summary_only\"\n");
    fprintf(stream, "}\n");

    if (fclose(stream) != 0) {
        return false;
    }
    return true;
}

bool ball_rigid_collision_timeline_write_output(
    const BallRigidCollisionTimelineSummary2D* summary,
    const char* output_dir) {
    char output_path[PATH_MAX];

    if (summary == NULL || output_dir == NULL || output_dir[0] == '\0') {
        errno = EINVAL;
        return false;
    }
    if (timeline_ensure_directory_exists(output_dir) != 0) {
        return false;
    }
    if (snprintf(output_path, sizeof(output_path), "%s/timeline_summary.json", output_dir) >=
        (int)sizeof(output_path)) {
        errno = ENAMETOOLONG;
        return false;
    }
    return ball_rigid_collision_timeline_write_json_summary(summary, output_path);
}
