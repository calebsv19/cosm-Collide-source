#ifndef BALL_RIGID_COMPOUND_SCENE_EXECUTION_3D_H
#define BALL_RIGID_COMPOUND_SCENE_EXECUTION_3D_H

#include "physics/rigid3d/rigid_compound_scene_descriptor_3d.h"
#include "physics/rigid3d/rigid_compound_scene_result_3d.h"

bool ball_rigid_compound_scene_execute_3d(
    const BallRigidCompoundSceneRequest3D* request,
    const BallCollisionRepresentationArtifact3D* const artifacts[
        BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    bool reverse_registration, BallRigidCompoundSceneResult3D* output);

#endif
