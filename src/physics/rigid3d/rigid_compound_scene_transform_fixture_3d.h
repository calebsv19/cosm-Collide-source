#ifndef BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_3D_H
#define BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "physics/rigid3d/rigid_compound_scene_pair_room_3d.h"

#define BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_SCHEMA_3D \
    "ball_rigid_compound_scene_transform_fixture_v1"
#define BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_ID_3D \
    "phase43_pair_room_transform_fixture_v1"

enum {
    BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_CODEC_VERSION_3D = 1,
    BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D = 2,
    BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_TEXT_CAPACITY_3D = 262144
};

/* Source-mesh identity only. Collision proxy geometry and child hulls are not
 * part of this renderer-facing fixture. */
typedef struct BallRigidCompoundSceneTransformFixtureSource3D {
    int body_id;
    char source_asset_id[64];
    char source_sha256[65];
} BallRigidCompoundSceneTransformFixtureSource3D;

typedef struct BallRigidCompoundSceneTransformFixtureTransform3D {
    int body_id;
    BallCollisionVec3 position_m;
    BallCollisionQuat3D orientation;
} BallRigidCompoundSceneTransformFixtureTransform3D;

typedef struct BallRigidCompoundSceneTransformFixtureFrame3D {
    uint64_t tick;
    BallRigidCompoundSceneTransformFixtureTransform3D
        bodies[BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D];
} BallRigidCompoundSceneTransformFixtureFrame3D;

typedef struct BallRigidCompoundSceneTransformFixture3D {
    char schema[64];
    uint32_t schema_version;
    char fixture_id[64];
    uint64_t pair_request_digest;
    uint64_t room_spec_digest;
    uint64_t pair_room_result_digest;
    uint64_t seed;
    BallCollisionRepresentationRole3D representation_role;
    double fixed_dt_s;
    BallRigidCompoundSceneTransformFixtureSource3D
        sources[BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D];
    size_t frame_count;
    BallRigidCompoundSceneTransformFixtureFrame3D* frames;
    uint64_t fixture_digest;
} BallRigidCompoundSceneTransformFixture3D;

typedef enum BallRigidCompoundSceneTransformFixtureFailure3D {
    BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_NONE = 0,
    BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_INPUT,
    BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_PROVENANCE,
    BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_RESULT,
    BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_ALLOCATION,
    BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_CODEC,
    BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_IO
} BallRigidCompoundSceneTransformFixtureFailure3D;

void ball_rigid_compound_scene_transform_fixture_3d_init(
    BallRigidCompoundSceneTransformFixture3D* fixture);
void ball_rigid_compound_scene_transform_fixture_3d_free(
    BallRigidCompoundSceneTransformFixture3D* fixture);
bool ball_rigid_compound_scene_transform_fixture_3d_from_pair_room(
    const BallRigidCompoundSceneRequest3D* request,
    const BallRigidCompoundScenePairRoomSpec3D* room_spec,
    const BallRigidCompoundScenePairRoomResult3D* pair_room_result,
    BallRigidCompoundSceneTransformFixture3D* output,
    BallRigidCompoundSceneTransformFixtureFailure3D* failure);
bool ball_rigid_compound_scene_transform_fixture_3d_validate(
    const BallRigidCompoundSceneTransformFixture3D* fixture);
uint64_t ball_rigid_compound_scene_transform_fixture_3d_digest(
    const BallRigidCompoundSceneTransformFixture3D* fixture);
bool ball_rigid_compound_scene_transform_fixture_3d_format(
    const BallRigidCompoundSceneTransformFixture3D* fixture, char* output,
    size_t output_size);
bool ball_rigid_compound_scene_transform_fixture_3d_parse(
    const char* text, BallRigidCompoundSceneTransformFixture3D* output,
    BallRigidCompoundSceneTransformFixtureFailure3D* failure);
bool ball_rigid_compound_scene_transform_fixture_3d_write(
    const BallRigidCompoundSceneTransformFixture3D* fixture, const char* path);
bool ball_rigid_compound_scene_transform_fixture_3d_read(
    const char* path, BallRigidCompoundSceneTransformFixture3D* output,
    BallRigidCompoundSceneTransformFixtureFailure3D* failure);
const char* ball_rigid_compound_scene_transform_fixture_failure_3d_name(
    BallRigidCompoundSceneTransformFixtureFailure3D failure);

#endif
