#include "physics/rigid3d/rigid_compound_scene_replay_3d.h"

#include <string.h>

bool ball_rigid_compound_scene_replay_3d(
    const BallRigidCompoundSceneRequest3D* request,
    const BallRigidCompoundSceneResult3D* expected,
    const BallCollisionRepresentationArtifact3D* const artifacts[
        BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    BallRigidCompoundSceneReplay3D* output) {
    BallRigidCompoundSceneReplay3D replay;
    if (!request || !expected || !artifacts || !output ||
        !ball_rigid_compound_scene_request_3d_validate(request, NULL) ||
        !ball_rigid_compound_scene_result_3d_validate(expected) ||
        expected->request_digest != request->request_digest)
        return false;
    memset(&replay, 0, sizeof(replay));
    ball_rigid_compound_scene_result_3d_init(&replay.result);
    if (!ball_rigid_compound_scene_execute_3d(
            request, artifacts, false, &replay.result))
        return false;
    replay.exact_match = ball_rigid_compound_scene_result_3d_validate(
            &replay.result) &&
        replay.result.result_digest == expected->result_digest &&
        replay.result.oracle_execution_digest == expected->oracle_execution_digest &&
        replay.result.accepted == expected->accepted &&
        replay.result.behavior == expected->behavior &&
        replay.result.failure == expected->failure;
    *output = replay;
    return true;
}

void ball_rigid_compound_scene_replay_3d_free(
    BallRigidCompoundSceneReplay3D* replay) {
    if (!replay)
        return;
    ball_rigid_compound_scene_result_3d_free(&replay->result);
    memset(replay, 0, sizeof(*replay));
}
