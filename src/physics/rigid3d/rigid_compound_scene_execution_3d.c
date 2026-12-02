#include "physics/rigid3d/rigid_compound_scene_execution_3d.h"

#include <stdlib.h>

static bool copy_frames(const BallRigidGeneratedSceneExecutionResult3D* source,
    BallRigidCompoundSceneResult3D* output) {
    output->frame_count = source->stream.frame_count;
    output->frames = calloc(output->frame_count, sizeof(output->frames[0]));
    if (!output->frames) return false;
    for (size_t i = 0; i < output->frame_count; ++i) {
        const BallRigidCollisionVisualFrame3D* from = &source->stream.frames[i];
        BallRigidCompoundSceneFrame3D* to = &output->frames[i];
        if (from->body_count != BALL_RIGID_COMPOUND_SCENE_BODY_COUNT_3D || from->query_only) return false;
        to->tick = from->tick; to->contact_active = from->contact_active;
        to->target_children_mask = from->target_children_mask;
        to->penetration_depth_m = from->penetration_depth_m;
        to->normal_impulse_kg_mps = from->normal_impulse_kg_mps;
        to->position_correction_m = from->position_correction_m;
        for (size_t j = 0; j < BALL_RIGID_COMPOUND_SCENE_BODY_COUNT_3D; ++j) {
            to->bodies[j] = (BallRigidCompoundSceneTransform3D){
                from->bodies[j].body_id, from->bodies[j].position_m,
                from->bodies[j].orientation, from->bodies[j].linear_velocity_mps,
                from->bodies[j].angular_velocity_radps};
        }
    }
    return true;
}
bool ball_rigid_compound_scene_execute_3d(const BallRigidCompoundSceneRequest3D* request,
    const BallCollisionRepresentationArtifact3D* const artifacts[
        BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D], bool reverse_registration,
    BallRigidCompoundSceneResult3D* output) {
    BallRigidGeneratedSceneExecutionResult3D oracle;
    BallRigidCompoundSceneRequestFailure3D request_failure;
    if (!output) return false;
    ball_rigid_compound_scene_result_3d_init(output);
    if (!ball_rigid_compound_scene_request_3d_validate(request, &request_failure)) {
        output->request_digest = request ? request->request_digest : 0;
        output->behavior = BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_INVALID_INITIAL_STATE;
        output->failure = BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_DESCRIPTOR;
        output->result_digest = ball_rigid_compound_scene_result_3d_digest(output);
        return true;
    }
    output->request_digest = request->request_digest;
    if (!ball_rigid_generated_scene_execute_3d(&request->resolved_pair, artifacts,
            reverse_registration, &oracle)) return false;
    output->oracle_execution_digest = oracle.execution_digest;
    output->accepted = oracle.accepted; output->behavior = oracle.behavior;
    output->failure = oracle.failure; output->evidence = oracle.evidence;
    output->episodes = oracle.episodes;
    if (oracle.accepted && !copy_frames(&oracle, output)) {
        free(output->frames);
        output->frames = NULL;
        output->frame_count = 0;
        output->accepted = false;
        output->failure = BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_RECORDER;
    }
    output->result_digest = ball_rigid_compound_scene_result_3d_digest(output);
    ball_rigid_generated_scene_execution_result_3d_free(&oracle);
    return true;
}
