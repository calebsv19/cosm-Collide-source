#include "physics/rigid3d/rigid_z_up_migration_3d.h"

#include "physics/rigid3d/rigid_coordinate_frame_3d.h"

#include <string.h>

static const BallRigidGeneratedSceneShape3D* find_shape(
    const BallRigidGeneratedSceneCatalog3D* catalog,
    BallCollisionRepresentationFixtureId3D fixture_id) {
    if (!catalog)
        return NULL;
    for (size_t index = 0; index < catalog->shape_count; ++index)
        if (catalog->shapes[index].fixture_id == fixture_id)
            return &catalog->shapes[index];
    return NULL;
}

static const BallCollisionRepresentationArtifact3D* find_artifact(
    const BallRigidGeneratedSceneShape3D* shape,
    const BallCollisionRepresentationArtifact3D* const artifacts[
        BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D]) {
    const char* role = shape
        ? ball_rigid_generated_scene_role_3d_name(shape->representation_role)
        : NULL;
    if (!shape || !artifacts || !role)
        return NULL;
    for (size_t index = 0;
         index < BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D; ++index) {
        const BallCollisionRepresentationArtifact3D* artifact =
            artifacts[index];
        if (!artifact || strcmp(artifact->metadata.calibration_id,
                                shape->calibration_id))
            continue;
        if (strcmp(artifact->metadata.role_id, role) ||
            strcmp(artifact->metadata.manifest_sha256,
                   shape->manifest_sha256) ||
            strcmp(artifact->metadata.source_asset_id,
                   shape->source_asset_id) ||
            strcmp(artifact->metadata.source_sha256, shape->source_sha256) ||
            artifact->metadata.geometry_hash != shape->geometry_hash ||
            artifact->metadata.body_hash != shape->body_hash ||
            !ball_collision_compound_asset_3d_validate(
                &artifact->owned.compound))
            return NULL;
        return artifact;
    }
    return NULL;
}

bool ball_rigid_generated_scene_descriptor_z_up_3d_from_legacy(
    const BallRigidGeneratedSceneDescriptor3D* legacy,
    const BallCollisionRepresentationArtifact3D* const legacy_artifacts[
        BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    const BallRigidGeneratedSceneCatalog3D* z_up_catalog,
    const BallCollisionRepresentationArtifact3D* const z_up_artifacts[
        BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    BallRigidGeneratedSceneDescriptor3D* output) {
    if (!legacy || !legacy_artifacts || !z_up_catalog || !z_up_artifacts ||
        !output ||
        !ball_rigid_generated_scene_descriptor_3d_validate(legacy) ||
        !ball_rigid_generated_scene_catalog_3d_validate(z_up_catalog) ||
        legacy->representation_role != z_up_catalog->representation_role)
        return false;
    BallRigidGeneratedSceneDescriptor3D mapped = *legacy;
    for (size_t index = 0;
         index < BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D; ++index) {
        BallRigidGeneratedSceneBodyDescriptor3D* body = &mapped.bodies[index];
        const BallRigidGeneratedSceneShape3D* shape = find_shape(
            z_up_catalog, legacy->bodies[index].shape.fixture_id);
        const BallCollisionRepresentationArtifact3D* legacy_artifact =
            find_artifact(&legacy->bodies[index].shape, legacy_artifacts);
        const BallCollisionRepresentationArtifact3D* z_up_artifact =
            find_artifact(shape, z_up_artifacts);
        if (!shape || !legacy_artifact || !z_up_artifact ||
            !ball_rigid_coordinate_y_up_to_z_up_principal_orientation_3d(
                legacy->bodies[index].orientation,
                &legacy_artifact->source_frame,
                &z_up_artifact->source_frame, &body->orientation))
            return false;
        body->shape = *shape;
        body->position_m = ball_rigid_coordinate_y_up_to_z_up_vec_3d(
            legacy->bodies[index].position_m);
        body->linear_velocity_mps =
            ball_rigid_coordinate_y_up_to_z_up_vec_3d(
                legacy->bodies[index].linear_velocity_mps);
        body->angular_velocity_radps =
            ball_rigid_coordinate_y_up_to_z_up_vec_3d(
                legacy->bodies[index].angular_velocity_radps);
    }
    mapped.descriptor_digest =
        ball_rigid_generated_scene_descriptor_3d_digest(&mapped);
    if (!ball_rigid_generated_scene_descriptor_3d_validate(&mapped))
        return false;
    *output = mapped;
    return true;
}

bool ball_rigid_compound_scene_pair_room_spec_z_up_3d_from_legacy(
    const BallRigidCompoundScenePairRoomSpec3D* legacy,
    BallRigidCompoundScenePairRoomSpec3D* output) {
    if (!legacy || !output ||
        !ball_rigid_compound_scene_pair_room_spec_3d_validate(legacy))
        return false;
    BallRigidCompoundScenePairRoomSpec3D mapped = *legacy;
    mapped.dynamic_translation_m =
        ball_rigid_coordinate_y_up_to_z_up_vec_3d(
            legacy->dynamic_translation_m);
    for (size_t index = 0; index < legacy->wall_count; ++index) {
        const size_t legacy_index = index == 4 ? 5 : index == 5 ? 4 : index;
        mapped.walls[index] = legacy->walls[legacy_index];
        mapped.walls[index].body_id =
            BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_BODY_ID_BASE_3D +
            (int)index;
        mapped.walls[index].center_m =
            ball_rigid_coordinate_y_up_to_z_up_vec_3d(
                legacy->walls[legacy_index].center_m);
        mapped.walls[index].half_extent_m = (BallCollisionVec3){
            legacy->walls[legacy_index].half_extent_m.x,
            legacy->walls[legacy_index].half_extent_m.z,
            legacy->walls[legacy_index].half_extent_m.y};
    }
    mapped.spec_digest =
        ball_rigid_compound_scene_pair_room_spec_3d_digest(&mapped);
    if (!ball_rigid_compound_scene_pair_room_spec_3d_validate(&mapped))
        return false;
    *output = mapped;
    return true;
}
