#include "artifacts/compound_scene_static_room_3d.h"

#include <math.h>
#include <string.h>

static uint64_t hash_byte(uint64_t hash, unsigned char value) {
    return (hash ^ value) * UINT64_C(1099511628211);
}
static uint64_t hash_u64(uint64_t hash, uint64_t value) {
    for (size_t i = 0; i < 8; ++i)
        hash = hash_byte(hash, (unsigned char)(value >> (i * 8u)));
    return hash;
}
static uint64_t hash_double(uint64_t hash, double value) {
    uint64_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    return hash_u64(hash, bits);
}
static uint64_t hash_string(uint64_t hash, const char* value) {
    if (!value)
        return hash_u64(hash, 0);
    for (size_t i = 0;; ++i) {
        hash = hash_byte(hash, (unsigned char)value[i]);
        if (!value[i])
            return hash;
    }
}
static uint64_t hash_vec3(uint64_t hash, BallCollisionVec3 value) {
    hash = hash_double(hash, value.x);
    hash = hash_double(hash, value.y);
    return hash_double(hash, value.z);
}
static uint64_t hash_quat(uint64_t hash, BallCollisionQuat3D value) {
    hash = hash_double(hash, value.w);
    hash = hash_double(hash, value.x);
    hash = hash_double(hash, value.y);
    return hash_double(hash, value.z);
}
static bool finite_vec3(BallCollisionVec3 value) {
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}
static bool same_vec3(BallCollisionVec3 a, BallCollisionVec3 b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}
static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return (BallCollisionVec3){a.x + b.x, a.y + b.y, a.z + b.z};
}

void ball_compound_scene_static_room_3d_init(
    BallCompoundSceneStaticRoom3D* room) {
    if (room)
        memset(room, 0, sizeof(*room));
}

const char* ball_compound_scene_static_room_role_3d_name(
    BallCompoundSceneStaticRoomRole3D role) {
    static const char* names[] = {
        "floor", "ceiling", "x_min", "x_max", "z_min", "z_max"};
    return role >= BALL_COMPOUND_SCENE_STATIC_ROOM_ROLE_3D_FLOOR &&
        role <= BALL_COMPOUND_SCENE_STATIC_ROOM_ROLE_3D_Z_MAX
        ? names[(size_t)role] : NULL;
}

bool ball_compound_scene_static_room_interior_plane_3d_derive(
    BallCompoundSceneStaticRoomRole3D role,
    BallCollisionVec3 center, BallCollisionVec3 half,
    BallCollisionVec3* origin, BallCollisionVec3* normal,
    BallCollisionVec3* tangent_u, BallCollisionVec3* tangent_v,
    double* half_u, double* half_v) {
    if (!origin || !normal || !tangent_u || !tangent_v || !half_u ||
        !half_v || !finite_vec3(center) || !finite_vec3(half) ||
        half.x <= 0.0 || half.y <= 0.0 || half.z <= 0.0)
        return false;
    static const BallCollisionVec3 normals[6] = {
        {0,1,0}, {0,-1,0}, {1,0,0}, {-1,0,0}, {0,0,1}, {0,0,-1}};
    static const BallCollisionVec3 tangents_u[6] = {
        {1,0,0}, {1,0,0}, {0,1,0}, {0,1,0}, {1,0,0}, {1,0,0}};
    static const BallCollisionVec3 tangents_v[6] = {
        {0,0,1}, {0,0,1}, {0,0,1}, {0,0,1}, {0,1,0}, {0,1,0}};
    if (role < BALL_COMPOUND_SCENE_STATIC_ROOM_ROLE_3D_FLOOR ||
        role > BALL_COMPOUND_SCENE_STATIC_ROOM_ROLE_3D_Z_MAX)
        return false;
    *normal = normals[(size_t)role];
    *tangent_u = tangents_u[(size_t)role];
    *tangent_v = tangents_v[(size_t)role];
    const BallCollisionVec3 face_offset = {
        normal->x * half.x, normal->y * half.y, normal->z * half.z};
    *origin = add(center, face_offset);
    if (role <= BALL_COMPOUND_SCENE_STATIC_ROOM_ROLE_3D_CEILING) {
        *half_u = half.x;
        *half_v = half.z;
    } else if (role <= BALL_COMPOUND_SCENE_STATIC_ROOM_ROLE_3D_X_MAX) {
        *half_u = half.y;
        *half_v = half.z;
    } else {
        *half_u = half.x;
        *half_v = half.y;
    }
    return true;
}

uint64_t ball_compound_scene_static_room_surface_3d_digest(
    const BallCompoundSceneStaticRoomSurface3D* surface) {
    if (!surface)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_u64(hash, (uint64_t)surface->role);
    hash = hash_string(hash, surface->surface_id);
    hash = hash_u64(hash, (uint64_t)surface->body_id);
    hash = hash_u64(hash, surface->contact_mask_bit);
    hash = hash_vec3(hash, surface->collision_box_center_m);
    hash = hash_vec3(hash, surface->collision_box_half_extent_m);
    hash = hash_quat(hash, surface->collision_box_orientation);
    hash = hash_vec3(hash, surface->interior_plane_origin_m);
    hash = hash_vec3(hash, surface->inward_normal);
    hash = hash_vec3(hash, surface->tangent_u);
    hash = hash_vec3(hash, surface->tangent_v);
    hash = hash_double(hash, surface->half_extent_u_m);
    hash = hash_double(hash, surface->half_extent_v_m);
    hash = hash_double(hash, surface->restitution);
    return hash_double(hash, surface->friction);
}

uint64_t ball_compound_scene_static_room_surface_set_3d_digest(
    const BallCompoundSceneStaticRoom3D* room) {
    if (!room)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_u64(hash, room->provenance.room_spec_digest);
    hash = hash_u64(hash, room->surface_count);
    for (size_t i = 0; i < BALL_COMPOUND_SCENE_STATIC_ROOM_SURFACE_COUNT_3D;
         ++i)
        hash = hash_u64(hash, room->surfaces[i].surface_digest);
    return hash;
}

uint64_t ball_compound_scene_static_room_3d_digest(
    const BallCompoundSceneStaticRoom3D* room) {
    if (!room)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_string(hash, room->schema);
    hash = hash_u64(hash, room->schema_version);
    hash = hash_string(hash, room->artifact_id);
    hash = hash_string(hash, room->room_id);
    hash = hash_string(hash, room->coordinate_system);
    hash = hash_u64(hash, room->provenance.pair_request_digest);
    hash = hash_u64(hash, room->provenance.room_spec_digest);
    hash = hash_u64(hash, room->provenance.pair_room_result_digest);
    hash = hash_u64(hash, room->provenance.transform_fixture_digest);
    hash = hash_u64(hash, room->provenance.seed);
    hash = hash_double(hash, room->provenance.fixed_dt_s);
    hash = hash_u64(hash, room->surface_count);
    hash = hash_u64(hash, room->surface_set_digest);
    for (size_t i = 0; i < BALL_COMPOUND_SCENE_STATIC_ROOM_SURFACE_COUNT_3D;
         ++i)
        hash = hash_u64(hash, room->surfaces[i].surface_digest);
    return hash;
}

static bool surface_valid(const BallCompoundSceneStaticRoomSurface3D* surface,
                          size_t index) {
    BallCollisionVec3 origin, normal, tangent_u, tangent_v;
    double half_u = 0.0, half_v = 0.0;
    const char* role_name = ball_compound_scene_static_room_role_3d_name(
        (BallCompoundSceneStaticRoomRole3D)index);
    return surface && role_name &&
        surface->role == (BallCompoundSceneStaticRoomRole3D)index &&
        !strcmp(surface->surface_id, role_name) &&
        surface->body_id ==
            BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_BODY_ID_BASE_3D +
                (int)index &&
        surface->contact_mask_bit == (uint8_t)(UINT8_C(1) << index) &&
        surface->collision_box_orientation.w == 1.0 &&
        surface->collision_box_orientation.x == 0.0 &&
        surface->collision_box_orientation.y == 0.0 &&
        surface->collision_box_orientation.z == 0.0 &&
        ball_compound_scene_static_room_interior_plane_3d_derive(
            surface->role, surface->collision_box_center_m,
            surface->collision_box_half_extent_m, &origin, &normal,
            &tangent_u, &tangent_v, &half_u, &half_v) &&
        same_vec3(surface->interior_plane_origin_m, origin) &&
        same_vec3(surface->inward_normal, normal) &&
        same_vec3(surface->tangent_u, tangent_u) &&
        same_vec3(surface->tangent_v, tangent_v) &&
        surface->half_extent_u_m == half_u &&
        surface->half_extent_v_m == half_v &&
        isfinite(surface->restitution) && surface->restitution >= 0.0 &&
        surface->restitution <= 1.0 && isfinite(surface->friction) &&
        surface->friction >= 0.0 && surface->surface_digest != 0 &&
        surface->surface_digest ==
            ball_compound_scene_static_room_surface_3d_digest(surface);
}

bool ball_compound_scene_static_room_3d_validate(
    const BallCompoundSceneStaticRoom3D* room) {
    if (!room || strcmp(room->schema, BALL_COMPOUND_SCENE_STATIC_ROOM_SCHEMA_3D) ||
        room->schema_version != BALL_COMPOUND_SCENE_STATIC_ROOM_CODEC_VERSION_3D ||
        strcmp(room->artifact_id, BALL_COMPOUND_SCENE_STATIC_ROOM_ID_3D) ||
        strcmp(room->room_id, BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_ID_3D) ||
        strcmp(room->coordinate_system,
            BALL_COMPOUND_SCENE_STATIC_ROOM_COORDINATE_SYSTEM_3D) ||
        !room->provenance.pair_request_digest ||
        !room->provenance.room_spec_digest ||
        !room->provenance.pair_room_result_digest ||
        !room->provenance.transform_fixture_digest ||
        !room->provenance.seed ||
        room->provenance.fixed_dt_s != 1.0 / 240.0 ||
        room->surface_count != BALL_COMPOUND_SCENE_STATIC_ROOM_SURFACE_COUNT_3D)
        return false;
    for (size_t i = 0; i < room->surface_count; ++i)
        if (!surface_valid(&room->surfaces[i], i))
            return false;
    return room->surface_set_digest ==
            ball_compound_scene_static_room_surface_set_3d_digest(room) &&
        room->artifact_digest == ball_compound_scene_static_room_3d_digest(room);
}

const char* ball_compound_scene_static_room_failure_3d_name(
    BallCompoundSceneStaticRoomFailure3D failure) {
    static const char* names[] = {
        "none", "input", "provenance", "geometry", "codec", "io"};
    return failure >= BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_NONE &&
        failure <= BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_IO
        ? names[(size_t)failure] : "unknown";
}
