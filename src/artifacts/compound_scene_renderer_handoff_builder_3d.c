#include "artifacts/compound_scene_renderer_handoff_builder_3d.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void fail(BallCompoundSceneRendererHandoffFailure3D* failure,
                 BallCompoundSceneRendererHandoffFailure3D value) {
    if (failure)
        *failure = value;
}

bool ball_compound_scene_renderer_handoff_3d_from_fixture(
    const char* fixture_reference,
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    const BallCollisionRepresentationArtifact3D* const
        installed_artifacts[BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BODY_COUNT_3D],
    BallCompoundSceneRendererHandoff3D* output,
    BallCompoundSceneRendererHandoffFailure3D* failure) {
    fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_NONE);
    if (!fixture_reference || !fixture || !installed_artifacts || !output ||
        strlen(fixture_reference) >=
            sizeof(((BallCompoundSceneRendererHandoff3D*)0)->fixture_reference) ||
        !ball_rigid_compound_scene_transform_fixture_3d_validate(fixture)) {
        fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_INPUT);
        return false;
    }
    BallCompoundSceneRendererHandoff3D handoff;
    ball_compound_scene_renderer_handoff_3d_init(&handoff);
    snprintf(handoff.schema, sizeof(handoff.schema), "%s",
        BALL_COMPOUND_SCENE_RENDERER_HANDOFF_SCHEMA_3D);
    handoff.schema_version =
        BALL_COMPOUND_SCENE_RENDERER_HANDOFF_CODEC_VERSION_3D;
    snprintf(handoff.handoff_id, sizeof(handoff.handoff_id), "%s",
        BALL_COMPOUND_SCENE_RENDERER_HANDOFF_ID_3D);
    snprintf(handoff.fixture_reference, sizeof(handoff.fixture_reference), "%s",
        fixture_reference);
    handoff.fixture_digest = fixture->fixture_digest;
    handoff.seed = fixture->seed;
    handoff.fixed_dt_s = fixture->fixed_dt_s;
    for (size_t body = 0;
         body < BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BODY_COUNT_3D; ++body) {
        if (!installed_artifacts[body] ||
            !ball_compound_scene_source_mesh_binding_3d_from_artifact(
                fixture, body, installed_artifacts[body],
                &handoff.bindings[body])) {
            fail(failure,
                BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_PROVENANCE);
            return false;
        }
    }
    handoff.frame_count = fixture->frame_count;
    handoff.frames = calloc(handoff.frame_count, sizeof(*handoff.frames));
    if (!handoff.frames) {
        fail(failure,
            BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_ALLOCATION);
        return false;
    }
    memcpy(handoff.frames, fixture->frames,
        handoff.frame_count * sizeof(*handoff.frames));
    handoff.handoff_digest =
        ball_compound_scene_renderer_handoff_3d_digest(&handoff);
    if (!ball_compound_scene_renderer_handoff_3d_validate(&handoff)) {
        ball_compound_scene_renderer_handoff_3d_free(&handoff);
        fail(failure,
            BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_PROVENANCE);
        return false;
    }
    *output = handoff;
    return true;
}
