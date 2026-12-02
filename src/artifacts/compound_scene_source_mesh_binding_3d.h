#ifndef BALL_COMPOUND_SCENE_SOURCE_MESH_BINDING_3D_H
#define BALL_COMPOUND_SCENE_SOURCE_MESH_BINDING_3D_H

#include "physics/collision3d/collision_representation_artifact_3d.h"
#include "physics/rigid3d/rigid_compound_scene_transform_fixture_3d.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define BALL_COMPOUND_SCENE_SOURCE_MESH_BINDING_SCHEMA_3D \
    "ball_compound_scene_source_mesh_binding_v1"

/* Renderer-facing bridge only. It preserves the immutable source-to-principal
 * frame and source identity, but deliberately exports no collision children. */
typedef struct BallCompoundSceneSourceMeshBinding3D {
    char schema[64];
    uint64_t fixture_digest;
    size_t body_index;
    int body_id;
    char source_asset_id[64];
    char source_sha256[65];
    char representation_role[32];
    BallCollisionVec3 source_center_m;
    BallCollisionMat3D principal_to_source;
    uint64_t binding_digest;
} BallCompoundSceneSourceMeshBinding3D;

bool ball_compound_scene_source_mesh_binding_3d_from_artifact(
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    size_t body_index,
    const BallCollisionRepresentationArtifact3D* installed_artifact,
    BallCompoundSceneSourceMeshBinding3D* output);
bool ball_compound_scene_source_mesh_binding_3d_validate(
    const BallCompoundSceneSourceMeshBinding3D* binding);
uint64_t ball_compound_scene_source_mesh_binding_3d_digest(
    const BallCompoundSceneSourceMeshBinding3D* binding);

#endif
