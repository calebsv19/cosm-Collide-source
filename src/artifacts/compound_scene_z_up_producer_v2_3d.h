#ifndef BALL_COMPOUND_SCENE_Z_UP_PRODUCER_V2_3D_H
#define BALL_COMPOUND_SCENE_Z_UP_PRODUCER_V2_3D_H

#include "physics/rigid3d/rigid_compound_scene_transform_fixture_3d.h"
#include "physics/rigid3d/rigid_coordinate_frame_3d.h"

#define BALL_RIGID_GENERATED_SCENE_Z_UP_SCHEMA_V2_3D \
    "ball_rigid_generated_scene_z_up_v2"
#define BALL_COMPOUND_SCENE_HANDOFF_Z_UP_SCHEMA_V2_3D \
    "ball_compound_scene_handoff_z_up_v2"
#define BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_SCHEMA_V2_3D \
    "ball_compound_scene_static_room_z_up_v2"
#define BALL_COMPOUND_SCENE_SOURCE_BINDING_Z_UP_SCHEMA_V2_3D \
    "ball_compound_scene_source_binding_z_up_v2"

enum {
    BALL_COMPOUND_SCENE_Z_UP_SCHEMA_VERSION_V2_3D = 2,
    BALL_COMPOUND_SCENE_Z_UP_BODY_COUNT_V2_3D = 2,
    BALL_COMPOUND_SCENE_Z_UP_SURFACE_COUNT_V2_3D = 6,
    BALL_RIGID_GENERATED_SCENE_Z_UP_TEXT_CAPACITY_V2_3D = 65536,
    BALL_COMPOUND_SCENE_HANDOFF_Z_UP_TEXT_CAPACITY_V2_3D = 524288,
    BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_TEXT_CAPACITY_V2_3D = 32768
};

typedef enum BallCompoundSceneZUpCodecFailureV2_3D {
    BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_NONE_V2_3D = 0,
    BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_INPUT_V2_3D,
    BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_SCHEMA_V2_3D,
    BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D,
    BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_ALLOCATION_V2_3D,
    BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_IO_V2_3D
} BallCompoundSceneZUpCodecFailureV2_3D;

typedef struct BallRigidGeneratedSceneZUpV2_3D {
    char schema[64];
    uint32_t schema_version;
    char coordinate_system[64];
    BallRigidGeneratedSceneDescriptor3D resolved;
    uint64_t digest;
} BallRigidGeneratedSceneZUpV2_3D;

typedef struct BallCompoundSceneHandoffZUpSourceV2_3D {
    char schema[64];
    uint64_t descriptor_digest;
    size_t body_index;
    int body_id;
    char source_asset_id[64];
    char source_sha256[65];
    char representation_role[32];
    BallCollisionVec3 source_center_m;
    BallCollisionMat3D principal_to_source;
    uint64_t geometry_hash;
    uint64_t body_hash;
    uint64_t binding_digest;
} BallCompoundSceneHandoffZUpSourceV2_3D;

typedef struct BallCompoundSceneHandoffZUpV2_3D {
    char schema[64];
    uint32_t schema_version;
    char coordinate_system[64];
    uint64_t descriptor_digest;
    uint64_t request_digest;
    uint64_t room_spec_digest;
    uint64_t result_digest;
    uint64_t seed;
    double fixed_dt_s;
    BallCompoundSceneHandoffZUpSourceV2_3D
        sources[BALL_COMPOUND_SCENE_Z_UP_BODY_COUNT_V2_3D];
    size_t frame_count;
    BallRigidCompoundSceneTransformFixtureFrame3D* frames;
    uint64_t digest;
} BallCompoundSceneHandoffZUpV2_3D;

typedef enum BallCompoundSceneStaticRoomZUpRoleV2_3D {
    BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_ROLE_FLOOR_V2_3D = 0,
    BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_ROLE_CEILING_V2_3D,
    BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_ROLE_X_MIN_V2_3D,
    BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_ROLE_X_MAX_V2_3D,
    BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_ROLE_Y_MIN_V2_3D,
    BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_ROLE_Y_MAX_V2_3D
} BallCompoundSceneStaticRoomZUpRoleV2_3D;

typedef struct BallCompoundSceneStaticRoomZUpSurfaceV2_3D {
    BallCompoundSceneStaticRoomZUpRoleV2_3D role;
    char surface_id[32];
    int body_id;
    uint8_t contact_mask_bit;
    BallCollisionVec3 collision_box_center_m;
    BallCollisionVec3 collision_box_half_extent_m;
    BallCollisionVec3 interior_plane_origin_m;
    BallCollisionVec3 inward_normal;
    BallCollisionVec3 tangent_u;
    BallCollisionVec3 tangent_v;
    double half_extent_u_m;
    double half_extent_v_m;
    double restitution;
    double friction;
    uint64_t digest;
} BallCompoundSceneStaticRoomZUpSurfaceV2_3D;

typedef struct BallCompoundSceneStaticRoomZUpV2_3D {
    char schema[64];
    uint32_t schema_version;
    char coordinate_system[64];
    uint64_t request_digest;
    uint64_t room_spec_digest;
    uint64_t result_digest;
    uint64_t handoff_digest;
    uint32_t surface_count;
    BallCompoundSceneStaticRoomZUpSurfaceV2_3D
        surfaces[BALL_COMPOUND_SCENE_Z_UP_SURFACE_COUNT_V2_3D];
    uint64_t surface_set_digest;
    uint64_t digest;
} BallCompoundSceneStaticRoomZUpV2_3D;

typedef struct BallCompoundSceneZUpProducerV2_3D {
    BallRigidGeneratedSceneZUpV2_3D descriptor;
    BallCompoundSceneHandoffZUpV2_3D handoff;
    BallCompoundSceneStaticRoomZUpV2_3D room;
} BallCompoundSceneZUpProducerV2_3D;

void ball_compound_scene_handoff_z_up_v2_3d_init(
    BallCompoundSceneHandoffZUpV2_3D* handoff);
void ball_compound_scene_handoff_z_up_v2_3d_free(
    BallCompoundSceneHandoffZUpV2_3D* handoff);
void ball_compound_scene_z_up_producer_v2_3d_init(
    BallCompoundSceneZUpProducerV2_3D* producer);
void ball_compound_scene_z_up_producer_v2_3d_free(
    BallCompoundSceneZUpProducerV2_3D* producer);
bool ball_compound_scene_z_up_producer_v2_3d_build(
    const BallRigidGeneratedSceneDescriptor3D* descriptor,
    const BallRigidCompoundSceneRequest3D* request,
    const BallRigidCompoundScenePairRoomSpec3D* room_spec,
    const BallRigidCompoundScenePairRoomResult3D* result,
    const BallCollisionRepresentationArtifact3D* const
        source_artifacts[BALL_COMPOUND_SCENE_Z_UP_BODY_COUNT_V2_3D],
    BallCompoundSceneZUpProducerV2_3D* output);
bool ball_rigid_generated_scene_z_up_v2_3d_validate(
    const BallRigidGeneratedSceneZUpV2_3D* descriptor);
bool ball_compound_scene_handoff_z_up_v2_3d_validate(
    const BallCompoundSceneHandoffZUpV2_3D* handoff);
bool ball_compound_scene_static_room_z_up_v2_3d_validate(
    const BallCompoundSceneStaticRoomZUpV2_3D* room);
uint64_t ball_rigid_generated_scene_z_up_v2_3d_digest(
    const BallRigidGeneratedSceneZUpV2_3D* descriptor);
uint64_t ball_compound_scene_handoff_z_up_v2_3d_digest(
    const BallCompoundSceneHandoffZUpV2_3D* handoff);
uint64_t ball_compound_scene_source_binding_z_up_v2_3d_digest(
    const BallCompoundSceneHandoffZUpSourceV2_3D* source);
uint64_t ball_compound_scene_static_room_z_up_v2_3d_digest(
    const BallCompoundSceneStaticRoomZUpV2_3D* room);
const char* ball_compound_scene_static_room_z_up_role_v2_3d_name(
    BallCompoundSceneStaticRoomZUpRoleV2_3D role);
bool ball_rigid_generated_scene_z_up_v2_3d_format(
    const BallRigidGeneratedSceneZUpV2_3D* descriptor,
    char* output, size_t output_size);
bool ball_rigid_generated_scene_z_up_v2_3d_parse(
    const char* text, BallRigidGeneratedSceneZUpV2_3D* output,
    BallCompoundSceneZUpCodecFailureV2_3D* failure);
bool ball_compound_scene_handoff_z_up_v2_3d_format(
    const BallCompoundSceneHandoffZUpV2_3D* handoff,
    char* output, size_t output_size);
bool ball_compound_scene_handoff_z_up_v2_3d_parse(
    const char* text, BallCompoundSceneHandoffZUpV2_3D* output,
    BallCompoundSceneZUpCodecFailureV2_3D* failure);
bool ball_compound_scene_static_room_z_up_v2_3d_format(
    const BallCompoundSceneStaticRoomZUpV2_3D* room,
    char* output, size_t output_size);
bool ball_compound_scene_static_room_z_up_v2_3d_parse(
    const char* text, BallCompoundSceneStaticRoomZUpV2_3D* output,
    BallCompoundSceneZUpCodecFailureV2_3D* failure);
const char* ball_compound_scene_z_up_codec_failure_v2_3d_name(
    BallCompoundSceneZUpCodecFailureV2_3D failure);

#endif
