#ifndef BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BUILDER_3D_H
#define BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BUILDER_3D_H

#include "artifacts/compound_scene_renderer_handoff_3d.h"

bool ball_compound_scene_renderer_handoff_3d_from_fixture(
    const char* fixture_reference,
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    const BallCollisionRepresentationArtifact3D* const
        installed_artifacts[BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BODY_COUNT_3D],
    BallCompoundSceneRendererHandoff3D* output,
    BallCompoundSceneRendererHandoffFailure3D* failure);

#endif
