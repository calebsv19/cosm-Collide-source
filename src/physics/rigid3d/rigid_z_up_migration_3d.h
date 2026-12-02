#ifndef BALL_RIGID_Z_UP_MIGRATION_3D_H
#define BALL_RIGID_Z_UP_MIGRATION_3D_H

#include "physics/rigid3d/rigid_compound_scene_pair_room_3d.h"

bool ball_rigid_generated_scene_descriptor_z_up_3d_from_legacy(
    const BallRigidGeneratedSceneDescriptor3D* legacy,
    const BallCollisionRepresentationArtifact3D* const legacy_artifacts[
        BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    const BallRigidGeneratedSceneCatalog3D* z_up_catalog,
    const BallCollisionRepresentationArtifact3D* const z_up_artifacts[
        BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    BallRigidGeneratedSceneDescriptor3D* output);
bool ball_rigid_compound_scene_pair_room_spec_z_up_3d_from_legacy(
    const BallRigidCompoundScenePairRoomSpec3D* legacy,
    BallRigidCompoundScenePairRoomSpec3D* output);

#endif
