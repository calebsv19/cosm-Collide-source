#include "physics/rigid3d/rigid_collision_scenario_visual_evidence_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static bool finite_vec(BallCollisionVec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static bool normalize_orientation(BallCollisionQuat3D* q) {
    const double n2 = q->w*q->w + q->x*q->x + q->y*q->y + q->z*q->z;
    if (!isfinite(n2) || !(n2 > 0.0)) return false;
    const double inverse = 1.0 / sqrt(n2);
    q->w *= inverse; q->x *= inverse; q->y *= inverse; q->z *= inverse;
    if (q->w < 0.0) {
        q->w = -q->w; q->x = -q->x; q->y = -q->y; q->z = -q->z;
    }
    return true;
}

void ball_rigid_collision_visual_stream_3d_init(
    BallRigidCollisionVisualStream3D* stream) {
    if (stream) *stream = (BallRigidCollisionVisualStream3D){0};
}

void ball_rigid_collision_visual_stream_3d_free(
    BallRigidCollisionVisualStream3D* stream) {
    if (!stream) return;
    free(stream->frames);
    *stream = (BallRigidCollisionVisualStream3D){0};
}

bool ball_rigid_collision_visual_stream_3d_begin(
    BallRigidCollisionVisualStream3D* stream, const char* scenario_id,
    uint32_t scenario_version, double fixed_dt_s, size_t frame_capacity) {
    if (!stream || !scenario_id || !scenario_id[0] || !scenario_version ||
        !isfinite(fixed_dt_s) || !(fixed_dt_s > 0.0) || !frame_capacity)
        return false;
    ball_rigid_collision_visual_stream_3d_free(stream);
    BallRigidCollisionVisualFrame3D* frames = calloc(frame_capacity, sizeof(*frames));
    if (!frames) return false;
    stream->schema_version = BALL_RIGID_COLLISION_VISUAL_STREAM_3D_SCHEMA_V1;
    stream->scenario_version = scenario_version;
    snprintf(stream->scenario_id, sizeof(stream->scenario_id), "%s", scenario_id);
    stream->fixed_dt_s = fixed_dt_s;
    stream->frame_capacity = frame_capacity;
    stream->frames = frames;
    return true;
}

bool ball_rigid_collision_visual_stream_3d_append(
    BallRigidCollisionVisualStream3D* stream,
    const BallRigidCollisionVisualFrame3D* frame) {
    if (!stream || !frame || !stream->frames ||
        stream->frame_count >= stream->frame_capacity ||
        frame->body_count == 0 ||
        frame->body_count > BALL_RIGID_COLLISION_VISUAL_STREAM_3D_MAX_BODIES ||
        (stream->frame_count && frame->tick !=
            stream->frames[stream->frame_count - 1].tick + 1)) return false;
    BallRigidCollisionVisualFrame3D owned = *frame;
    for (size_t i = 0; i < owned.body_count; ++i) {
        BallRigidCollisionVisualBody3D* body = &owned.bodies[i];
        if (!finite_vec(body->position_m) || !finite_vec(body->linear_velocity_mps) ||
            !finite_vec(body->angular_velocity_radps) ||
            !normalize_orientation(&body->orientation)) return false;
    }
    stream->frames[stream->frame_count++] = owned;
    return true;
}

bool ball_rigid_collision_visual_stream_3d_validate(
    const BallRigidCollisionVisualStream3D* stream) {
    if (!stream || stream->schema_version !=
            BALL_RIGID_COLLISION_VISUAL_STREAM_3D_SCHEMA_V1 ||
        !stream->scenario_version || !stream->scenario_id[0] ||
        !(stream->fixed_dt_s > 0.0) || !stream->frames || !stream->frame_count ||
        stream->frame_count > stream->frame_capacity) return false;
    for (size_t i = 0; i < stream->frame_count; ++i) {
        const BallRigidCollisionVisualFrame3D* frame = &stream->frames[i];
        if (frame->tick != i || frame->body_count == 0 ||
            frame->body_count > BALL_RIGID_COLLISION_VISUAL_STREAM_3D_MAX_BODIES)
            return false;
        for (size_t b = 0; b < frame->body_count; ++b) {
            const BallRigidCollisionVisualBody3D* body = &frame->bodies[b];
            const double q2 = body->orientation.w*body->orientation.w +
                body->orientation.x*body->orientation.x +
                body->orientation.y*body->orientation.y +
                body->orientation.z*body->orientation.z;
            if (!finite_vec(body->position_m) || !finite_vec(body->linear_velocity_mps) ||
                !finite_vec(body->angular_velocity_radps) || fabs(q2 - 1.0) > 1e-12)
                return false;
        }
    }
    return true;
}

const BallRigidCollisionVisualFrame3D*
ball_rigid_collision_visual_stream_3d_frame(
    const BallRigidCollisionVisualStream3D* stream, uint64_t tick) {
    if (!stream || !stream->frames || tick >= stream->frame_count) return NULL;
    return stream->frames[tick].tick == tick ? &stream->frames[tick] : NULL;
}

static bool close_scalar(double a, double b) {
    return fabs(a - b) <= 1e-10 * fmax(1.0, fmax(fabs(a), fabs(b)));
}

static bool close_vec(BallCollisionVec3 a, BallCollisionVec3 b) {
    return close_scalar(a.x,b.x) && close_scalar(a.y,b.y) && close_scalar(a.z,b.z);
}

bool ball_rigid_collision_visual_stream_3d_check_trace(
    const BallRigidCollisionVisualStream3D* stream,
    const BallRigidCollisionScenarioTrace3D* trace,
    bool trace_has_orientation) {
    if (!ball_rigid_collision_visual_stream_3d_validate(stream) || !trace ||
        !ball_rigid_collision_scenario_trace_3d_validate(trace)) return false;
    for (size_t i = 0; i < trace->event_count; ++i) {
        const BallRigidCollisionScenarioEvent3D* event = &trace->events[i];
        const BallRigidCollisionVisualFrame3D* frame =
            ball_rigid_collision_visual_stream_3d_frame(stream, event->tick);
        if (!frame || !close_vec(frame->bodies[0].position_m,
                                 event->body_position_m) ||
            !close_vec(frame->bodies[0].linear_velocity_mps,
                       event->body_velocity_mps) ||
            !close_vec(frame->bodies[0].angular_velocity_radps,
                       event->body_angular_velocity_radps) ||
            !close_scalar(frame->penetration_depth_m,
                          event->penetration_depth_m) ||
            !close_scalar(frame->normal_impulse_kg_mps,
                          event->normal_impulse_kg_mps) ||
            !close_scalar(frame->position_correction_m,
                          event->position_correction_m)) return false;
        if (trace_has_orientation) {
            BallCollisionQuat3D q = event->body_orientation;
            if (!normalize_orientation(&q) ||
                !(close_scalar(frame->bodies[0].orientation.w, q.w) &&
                  close_scalar(frame->bodies[0].orientation.x, q.x) &&
                  close_scalar(frame->bodies[0].orientation.y, q.y) &&
                  close_scalar(frame->bodies[0].orientation.z, q.z))) return false;
        }
    }
    return true;
}
