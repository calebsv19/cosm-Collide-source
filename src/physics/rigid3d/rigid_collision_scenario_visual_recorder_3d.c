#include "physics/rigid3d/rigid_collision_scenario_visual_recorder_3d.h"

#if defined(BALL_BOUNCE_SIM_SINGLE_THREAD_RECORDER)
static BallRigidCollisionVisualRecorder3D* active_recorder;
#else
static _Thread_local BallRigidCollisionVisualRecorder3D* active_recorder;
#endif

void ball_rigid_collision_visual_recorder_3d_set_active(
    BallRigidCollisionVisualRecorder3D* recorder) {
    active_recorder = recorder;
}

BallRigidCollisionVisualRecorder3D*
ball_rigid_collision_visual_recorder_3d_active(void) {
    return active_recorder;
}

bool ball_rigid_collision_visual_recorder_3d_begin(
    BallRigidCollisionVisualRecorder3D* recorder,
    BallRigidCollisionVisualStream3D* stream,
    const BallRigidCollisionScenarioDescriptor3D* descriptor,
    double fixed_dt_s, size_t frame_capacity) {
    if (!recorder || !stream || !descriptor ||
        !ball_rigid_collision_visual_stream_3d_begin(
            stream, descriptor->scenario_id, descriptor->scenario_version,
            fixed_dt_s, frame_capacity)) return false;
    *recorder = (BallRigidCollisionVisualRecorder3D){.stream = stream};
    return true;
}

static BallRigidCollisionVisualBody3D visual_body(
    const BallRigid3DCompoundBody* body, BallRigidCollisionVisualBodyKind3D kind,
    BallRigidCollisionVisualMotion3D motion, size_t representation_slot,
    BallCollisionVec3 half_extent) {
    return (BallRigidCollisionVisualBody3D){
        .body_id = body->body.id, .kind = kind, .motion = motion,
        .representation_slot = representation_slot,
        .half_extent_m = half_extent, .position_m = body->body.position_m,
        .orientation = body->body.orientation,
        .linear_velocity_mps = body->body.velocity_mps,
        .angular_velocity_radps = body->body.angular_velocity_radps};
}

bool ball_rigid_collision_visual_recorder_3d_capture(
    BallRigidCollisionVisualRecorder3D* recorder, uint64_t tick,
    const BallRigid3DCompoundBody* primary,
    const BallRigid3DCompoundBody* secondary,
    BallConvexPenetrationKind3D query_kind, double penetration_depth_m,
    double normal_impulse_kg_mps, double position_correction_m,
    uint64_t target_children_mask, size_t primary_target_child,
    BallRigidCollisionVisualSemanticPhase3D semantic_phase) {
    if (!recorder) return true;
    if (!recorder->stream || !primary) return false;
    BallRigidCollisionVisualFrame3D frame = {
        .tick = tick, .body_count = secondary ? 2 : 1,
        .query_kind = query_kind,
        .contact_active = query_kind == BALL_CONVEX_PENETRATION_3D_OVERLAP,
        .floor_visible = recorder->floor_visible,
        .query_only = recorder->query_only,
        .penetration_depth_m = penetration_depth_m,
        .normal_impulse_kg_mps = normal_impulse_kg_mps,
        .position_correction_m = position_correction_m,
        .target_children_mask = target_children_mask,
        .primary_target_child = primary_target_child,
        .semantic_phase = semantic_phase};
    frame.bodies[0] = visual_body(primary, recorder->primary_kind,
                                  recorder->primary_motion,
                                  recorder->primary_representation_slot,
                                  recorder->primary_half_extent_m);
    if (recorder->primary_motion == BALL_RIGID_COLLISION_VISUAL_MOTION_3D_SCRIPTED)
        frame.bodies[0].linear_velocity_mps =
            recorder->primary_scripted_velocity_mps;
    frame.bodies[0].supported = frame.contact_active && recorder->floor_visible;
    if (secondary)
        frame.bodies[1] = visual_body(secondary, recorder->secondary_kind,
                                      recorder->secondary_motion,
                                      recorder->secondary_representation_slot,
                                      recorder->secondary_half_extent_m);
    return ball_rigid_collision_visual_stream_3d_append(recorder->stream, &frame);
}

bool ball_rigid_collision_visual_recorder_3d_set_latest_state(
    BallRigidCollisionVisualRecorder3D* recorder, bool primary_supported,
    bool secondary_supported, bool primary_sleeping, bool secondary_sleeping) {
    if (!recorder) return true;
    if (!recorder->stream || !recorder->stream->frame_count) return false;
    BallRigidCollisionVisualFrame3D* frame =
        &recorder->stream->frames[recorder->stream->frame_count - 1];
    frame->bodies[0].supported = primary_supported;
    frame->bodies[0].sleeping = primary_sleeping;
    if (frame->body_count > 1) {
        frame->bodies[1].supported = secondary_supported;
        frame->bodies[1].sleeping = secondary_sleeping;
    }
    return true;
}
