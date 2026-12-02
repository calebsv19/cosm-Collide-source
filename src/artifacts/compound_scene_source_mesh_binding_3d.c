#include "artifacts/compound_scene_source_mesh_binding_3d.h"

#include <stdio.h>
#include <string.h>

static const char* role_name(BallCollisionRepresentationRole3D role) {
    if (role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE)
        return "authored_reference";
    if (role == BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT)
        return "compiler_output";
    return NULL;
}

bool ball_compound_scene_source_mesh_binding_3d_from_artifact(
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    size_t body_index,
    const BallCollisionRepresentationArtifact3D* installed_artifact,
    BallCompoundSceneSourceMeshBinding3D* output) {
    if (!fixture || !installed_artifact || !output || body_index >=
            BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D ||
        !ball_rigid_compound_scene_transform_fixture_3d_validate(fixture))
        return false;
    const char* expected_role = role_name(fixture->representation_role);
    const BallRigidCompoundSceneTransformFixtureSource3D* source =
        &fixture->sources[body_index];
    if (!expected_role || strcmp(installed_artifact->metadata.status, "accepted") ||
        strcmp(installed_artifact->metadata.source_asset_id,
            source->source_asset_id) ||
        strcmp(installed_artifact->metadata.source_sha256,
            source->source_sha256) ||
        strcmp(installed_artifact->metadata.role_id, expected_role) ||
        !ball_collision_principal_frame_3d_validate(
            &installed_artifact->source_frame))
        return false;
    BallCompoundSceneSourceMeshBinding3D binding = {0};
    snprintf(binding.schema, sizeof(binding.schema), "%s",
        BALL_COMPOUND_SCENE_SOURCE_MESH_BINDING_SCHEMA_3D);
    binding.fixture_digest = fixture->fixture_digest;
    binding.body_index = body_index;
    binding.body_id = source->body_id;
    snprintf(binding.source_asset_id, sizeof(binding.source_asset_id), "%s",
        source->source_asset_id);
    snprintf(binding.source_sha256, sizeof(binding.source_sha256), "%s",
        source->source_sha256);
    snprintf(binding.representation_role,
        sizeof(binding.representation_role), "%s", expected_role);
    binding.source_center_m = installed_artifact->source_frame.source_center_m;
    binding.principal_to_source =
        installed_artifact->source_frame.principal_to_source;
    binding.binding_digest =
        ball_compound_scene_source_mesh_binding_3d_digest(&binding);
    if (!ball_compound_scene_source_mesh_binding_3d_validate(&binding))
        return false;
    *output = binding;
    return true;
}
