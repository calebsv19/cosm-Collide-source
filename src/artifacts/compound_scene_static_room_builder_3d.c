#include "artifacts/compound_scene_static_room_3d.h"

#include <stdio.h>

static void fail(BallCompoundSceneStaticRoomFailure3D* failure,
                 BallCompoundSceneStaticRoomFailure3D value) {
    if (failure)
        *failure = value;
}

bool ball_compound_scene_static_room_3d_from_pair_room(
    const BallRigidCompoundScenePairRoomSpec3D* spec,
    const BallRigidCompoundSceneTransformFixture3D* fixture,
    BallCompoundSceneStaticRoom3D* output,
    BallCompoundSceneStaticRoomFailure3D* failure) {
    fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_NONE);
    if (!spec || !fixture || !output) {
        fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_INPUT);
        return false;
    }
    if (!ball_rigid_compound_scene_pair_room_spec_3d_validate(spec) ||
        !ball_rigid_compound_scene_transform_fixture_3d_validate(fixture) ||
        fixture->room_spec_digest != spec->spec_digest ||
        fixture->fixed_dt_s != spec->fixed_dt_s) {
        fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_PROVENANCE);
        return false;
    }
    BallCompoundSceneStaticRoom3D room;
    ball_compound_scene_static_room_3d_init(&room);
    snprintf(room.schema, sizeof(room.schema), "%s",
        BALL_COMPOUND_SCENE_STATIC_ROOM_SCHEMA_3D);
    room.schema_version = BALL_COMPOUND_SCENE_STATIC_ROOM_CODEC_VERSION_3D;
    snprintf(room.artifact_id, sizeof(room.artifact_id), "%s",
        BALL_COMPOUND_SCENE_STATIC_ROOM_ID_3D);
    snprintf(room.room_id, sizeof(room.room_id), "%s", spec->room_id);
    snprintf(room.coordinate_system, sizeof(room.coordinate_system), "%s",
        BALL_COMPOUND_SCENE_STATIC_ROOM_COORDINATE_SYSTEM_3D);
    room.provenance = (BallCompoundSceneStaticRoomProvenance3D){
        .pair_request_digest = fixture->pair_request_digest,
        .room_spec_digest = fixture->room_spec_digest,
        .pair_room_result_digest = fixture->pair_room_result_digest,
        .transform_fixture_digest = fixture->fixture_digest,
        .seed = fixture->seed,
        .fixed_dt_s = fixture->fixed_dt_s,
    };
    room.surface_count = BALL_COMPOUND_SCENE_STATIC_ROOM_SURFACE_COUNT_3D;
    for (size_t i = 0; i < room.surface_count; ++i) {
        const BallRigidCompoundScenePairRoomWall3D* wall = &spec->walls[i];
        BallCompoundSceneStaticRoomSurface3D* surface = &room.surfaces[i];
        surface->role = (BallCompoundSceneStaticRoomRole3D)i;
        snprintf(surface->surface_id, sizeof(surface->surface_id), "%s",
            ball_compound_scene_static_room_role_3d_name(surface->role));
        surface->body_id = wall->body_id;
        surface->contact_mask_bit = (uint8_t)(UINT8_C(1) << i);
        surface->collision_box_center_m = wall->center_m;
        surface->collision_box_half_extent_m = wall->half_extent_m;
        surface->collision_box_orientation = (BallCollisionQuat3D){1,0,0,0};
        surface->restitution = wall->restitution;
        surface->friction = wall->friction;
        if (!ball_compound_scene_static_room_interior_plane_3d_derive(
                surface->role, surface->collision_box_center_m,
                surface->collision_box_half_extent_m,
                &surface->interior_plane_origin_m, &surface->inward_normal,
                &surface->tangent_u, &surface->tangent_v,
                &surface->half_extent_u_m, &surface->half_extent_v_m)) {
            fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_GEOMETRY);
            return false;
        }
        surface->surface_digest =
            ball_compound_scene_static_room_surface_3d_digest(surface);
    }
    room.surface_set_digest =
        ball_compound_scene_static_room_surface_set_3d_digest(&room);
    room.artifact_digest = ball_compound_scene_static_room_3d_digest(&room);
    if (!ball_compound_scene_static_room_3d_validate(&room)) {
        fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_GEOMETRY);
        return false;
    }
    *output = room;
    return true;
}
