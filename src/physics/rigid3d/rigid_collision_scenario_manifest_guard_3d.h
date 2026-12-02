#ifndef BALL_RIGID_COLLISION_SCENARIO_MANIFEST_GUARD_3D_H
#define BALL_RIGID_COLLISION_SCENARIO_MANIFEST_GUARD_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "physics/collision3d/collision_representation_manifest_3d.h"

#define BALL_RIGID_COLLISION_SCENARIO_REPRESENTATION_MANIFEST_PATH_3D \
    "assets/collision3d/compound_calibration_stl/evidence/representation_manifest_v1.json"
#define BALL_RIGID_COLLISION_SCENARIO_REPRESENTATION_MANIFEST_SHA256_3D \
    "209481c245f42b06275eb1160a35d34fd4523abc26b22a8a1428c3a21e4dd3e9"

typedef struct BallRigidCollisionScenarioRepresentationPin3D {
    BallCollisionRepresentationFixtureId3D fixture_id;
    const char* calibration_id;
    const char* source_asset_id;
    const char* source_sha256;
    size_t authored_reference_child_count;
    size_t compiler_output_child_count;
    uint64_t authored_reference_geometry_hash;
    uint64_t compiler_source_hash;
    uint64_t compiler_settings_hash;
    uint64_t compiler_output_hash;
} BallRigidCollisionScenarioRepresentationPin3D;

const BallRigidCollisionScenarioRepresentationPin3D*
ball_rigid_collision_scenario_representation_pin_3d(
    BallCollisionRepresentationFixtureId3D fixture_id);
bool ball_rigid_collision_scenario_representation_set_3d_validate(
    const BallCollisionRepresentationSet3D* set,
    unsigned required_capabilities);
bool ball_rigid_collision_scenario_representation_set_z_up_3d_validate(
    const BallCollisionRepresentationSet3D* set,
    unsigned required_capabilities);

#endif
