#ifndef BALL_RIGID_COMPOUND_SCENE_REPLAY_3D_H
#define BALL_RIGID_COMPOUND_SCENE_REPLAY_3D_H

#include "physics/rigid3d/rigid_compound_scene_execution_3d.h"

typedef struct BallRigidCompoundSceneReplay3D {
    bool exact_match;
    BallRigidCompoundSceneResult3D result;
} BallRigidCompoundSceneReplay3D;

bool ball_rigid_compound_scene_replay_3d(
    const BallRigidCompoundSceneRequest3D* request,
    const BallRigidCompoundSceneResult3D* expected,
    const BallCollisionRepresentationArtifact3D* const artifacts[
        BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    BallRigidCompoundSceneReplay3D* output);
void ball_rigid_compound_scene_replay_3d_free(
    BallRigidCompoundSceneReplay3D* replay);

#endif
