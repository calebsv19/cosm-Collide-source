#ifndef BALL_COMPOUND_SCENE_STATIC_ROOM_3D_H
#define BALL_COMPOUND_SCENE_STATIC_ROOM_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "physics/rigid3d/rigid_compound_scene_transform_fixture_3d.h"

#define BALL_COMPOUND_SCENE_STATIC_ROOM_SCHEMA_3D \
    "ball_compound_scene_static_room_v1"
#define BALL_COMPOUND_SCENE_STATIC_ROOM_ID_3D \
    "phase43_pair_room_static_room_v1"
#define BALL_COMPOUND_SCENE_STATIC_ROOM_COORDINATE_SYSTEM_3D \
    "right_handed_y_up_meters"

enum {
    BALL_COMPOUND_SCENE_STATIC_ROOM_CODEC_VERSION_3D = 1,
    BALL_COMPOUND_SCENE_STATIC_ROOM_SURFACE_COUNT_3D = 6,
    BALL_COMPOUND_SCENE_STATIC_ROOM_TEXT_CAPACITY_3D = 16384
};

typedef enum BallCompoundSceneStaticRoomRole3D {
    BALL_COMPOUND_SCENE_STATIC_ROOM_ROLE_3D_FLOOR = 0,
    BALL_COMPOUND_SCENE_STATIC_ROOM_ROLE_3D_CEILING,
    BALL_COMPOUND_SCENE_STATIC_ROOM_ROLE_3D_X_MIN,
    BALL_COMPOUND_SCENE_STATIC_ROOM_ROLE_3D_X_MAX,
    BALL_COMPOUND_SCENE_STATIC_ROOM_ROLE_3D_Z_MIN,
    BALL_COMPOUND_SCENE_STATIC_ROOM_ROLE_3D_Z_MAX
} BallCompoundSceneStaticRoomRole3D;

typedef struct BallCompoundSceneStaticRoomProvenance3D {
    uint64_t pair_request_digest;
    uint64_t room_spec_digest;
    uint64_t pair_room_result_digest;
    uint64_t transform_fixture_digest;
    uint64_t seed;
    double fixed_dt_s;
} BallCompoundSceneStaticRoomProvenance3D;

typedef struct BallCompoundSceneStaticRoomSurface3D {
    BallCompoundSceneStaticRoomRole3D role;
    char surface_id[32];
    int body_id;
    uint8_t contact_mask_bit;
    BallCollisionVec3 collision_box_center_m;
    BallCollisionVec3 collision_box_half_extent_m;
    BallCollisionQuat3D collision_box_orientation;
    BallCollisionVec3 interior_plane_origin_m;
    BallCollisionVec3 inward_normal;
    BallCollisionVec3 tangent_u;
    BallCollisionVec3 tangent_v;
    double half_extent_u_m;
    double half_extent_v_m;
    double restitution;
    double friction;
    uint64_t surface_digest;
} BallCompoundSceneStaticRoomSurface3D;

typedef struct BallCompoundSceneStaticRoom3D {
    char schema[64];
    uint32_t schema_version;
    char artifact_id[64];
    char room_id[64];
    char coordinate_system[64];
    BallCompoundSceneStaticRoomProvenance3D provenance;
    uint32_t surface_count;
    BallCompoundSceneStaticRoomSurface3D
        surfaces[BALL_COMPOUND_SCENE_STATIC_ROOM_SURFACE_COUNT_3D];
    uint64_t surface_set_digest;
    uint64_t artifact_digest;
} BallCompoundSceneStaticRoom3D;

typedef enum BallCompoundSceneStaticRoomFailure3D {
    BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_NONE = 0,
    BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_INPUT,
    BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_PROVENANCE,
    BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_GEOMETRY,
    BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_CODEC,
    BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_IO
} BallCompoundSceneStaticRoomFailure3D;

void ball_compound_scene_static_room_3d_init(
    BallCompoundSceneStaticRoom3D* room);
bool ball_compound_scene_static_room_3d_from_pair_room(
    const BallRigidCompoundScenePairRoomSpec3D* spec,
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    BallCompoundSceneStaticRoom3D* output,
    BallCompoundSceneStaticRoomFailure3D* failure);
bool ball_compound_scene_static_room_3d_validate(
    const BallCompoundSceneStaticRoom3D* room);
uint64_t ball_compound_scene_static_room_surface_3d_digest(
    const BallCompoundSceneStaticRoomSurface3D* surface);
uint64_t ball_compound_scene_static_room_surface_set_3d_digest(
    const BallCompoundSceneStaticRoom3D* room);
uint64_t ball_compound_scene_static_room_3d_digest(
    const BallCompoundSceneStaticRoom3D* room);
bool ball_compound_scene_static_room_interior_plane_3d_derive(
    BallCompoundSceneStaticRoomRole3D role,
    BallCollisionVec3 collision_box_center_m,
    BallCollisionVec3 collision_box_half_extent_m,
    BallCollisionVec3* origin_m, BallCollisionVec3* inward_normal,
    BallCollisionVec3* tangent_u, BallCollisionVec3* tangent_v,
    double* half_extent_u_m, double* half_extent_v_m);
const char* ball_compound_scene_static_room_role_3d_name(
    BallCompoundSceneStaticRoomRole3D role);
const char* ball_compound_scene_static_room_failure_3d_name(
    BallCompoundSceneStaticRoomFailure3D failure);

bool ball_compound_scene_static_room_3d_format(
    const BallCompoundSceneStaticRoom3D* room,
    char* output, size_t output_size);
bool ball_compound_scene_static_room_3d_parse(
    const char* text, BallCompoundSceneStaticRoom3D* output,
    BallCompoundSceneStaticRoomFailure3D* failure);
bool ball_compound_scene_static_room_3d_write(
    const BallCompoundSceneStaticRoom3D* room, const char* path);
bool ball_compound_scene_static_room_3d_read(
    const char* path, BallCompoundSceneStaticRoom3D* output,
    BallCompoundSceneStaticRoomFailure3D* failure);

#endif
