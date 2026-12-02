#include "artifacts/compound_scene_z_up_producer_v2_3d.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

static uint64_t hash_bytes(uint64_t hash, const void* bytes, size_t size) {
    const unsigned char* data = bytes;
    for (size_t i = 0; i < size; ++i)
        hash = (hash ^ data[i]) * UINT64_C(1099511628211);
    return hash;
}
static uint64_t hash_u64(uint64_t hash, uint64_t value) {
    return hash_bytes(hash, &value, sizeof(value));
}
static uint64_t hash_double(uint64_t hash, double value) {
    uint64_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    return hash_u64(hash, bits);
}
static uint64_t hash_string(uint64_t hash, const char* value) {
    return hash_bytes(hash, value, strlen(value) + 1);
}
static uint64_t hash_vec(uint64_t hash, BallCollisionVec3 value) {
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
static uint64_t hash_mat3(uint64_t hash, BallCollisionMat3D value) {
    for (size_t row = 0; row < 3; ++row)
        for (size_t column = 0; column < 3; ++column)
            hash = hash_double(hash, value.m[row][column]);
    return hash;
}
static bool finite_vec(BallCollisionVec3 value) {
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}
static bool unit_vec(BallCollisionVec3 value) {
    return finite_vec(value) && fabs(value.x*value.x + value.y*value.y +
        value.z*value.z - 1.0) <= 1e-12;
}
static bool rotation_matrix(BallCollisionMat3D value) {
    for (size_t row = 0; row < 3; ++row)
        for (size_t column = 0; column < 3; ++column)
            if (!isfinite(value.m[row][column]))
                return false;
    const double determinant =
        value.m[0][0] * (value.m[1][1] * value.m[2][2] -
                         value.m[1][2] * value.m[2][1]) -
        value.m[0][1] * (value.m[1][0] * value.m[2][2] -
                         value.m[1][2] * value.m[2][0]) +
        value.m[0][2] * (value.m[1][0] * value.m[2][1] -
                         value.m[1][1] * value.m[2][0]);
    if (fabs(determinant - 1.0) > 1e-8)
        return false;
    for (size_t a = 0; a < 3; ++a)
        for (size_t b = 0; b < 3; ++b) {
            double dot = 0.0;
            for (size_t row = 0; row < 3; ++row)
                dot += value.m[row][a] * value.m[row][b];
            if (fabs(dot - (a == b ? 1.0 : 0.0)) > 1e-8)
                return false;
        }
    return true;
}

void ball_compound_scene_handoff_z_up_v2_3d_init(
    BallCompoundSceneHandoffZUpV2_3D* handoff) {
    if (handoff)
        memset(handoff, 0, sizeof(*handoff));
}

void ball_compound_scene_handoff_z_up_v2_3d_free(
    BallCompoundSceneHandoffZUpV2_3D* handoff) {
    if (!handoff)
        return;
    free(handoff->frames);
    memset(handoff, 0, sizeof(*handoff));
}

void ball_compound_scene_z_up_producer_v2_3d_init(
    BallCompoundSceneZUpProducerV2_3D* producer) {
    if (producer)
        memset(producer, 0, sizeof(*producer));
}

void ball_compound_scene_z_up_producer_v2_3d_free(
    BallCompoundSceneZUpProducerV2_3D* producer) {
    if (!producer)
        return;
    ball_compound_scene_handoff_z_up_v2_3d_free(&producer->handoff);
    memset(producer, 0, sizeof(*producer));
}

uint64_t ball_rigid_generated_scene_z_up_v2_3d_digest(
    const BallRigidGeneratedSceneZUpV2_3D* descriptor) {
    if (!descriptor)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_string(hash, descriptor->schema);
    hash = hash_u64(hash, descriptor->schema_version);
    hash = hash_string(hash, descriptor->coordinate_system);
    return hash_u64(hash, descriptor->resolved.descriptor_digest);
}

bool ball_rigid_generated_scene_z_up_v2_3d_validate(
    const BallRigidGeneratedSceneZUpV2_3D* descriptor) {
    return descriptor && !strcmp(descriptor->schema,
            BALL_RIGID_GENERATED_SCENE_Z_UP_SCHEMA_V2_3D) &&
        descriptor->schema_version ==
            BALL_COMPOUND_SCENE_Z_UP_SCHEMA_VERSION_V2_3D &&
        !strcmp(descriptor->coordinate_system,
                BALL_RIGID_COORDINATE_SYSTEM_3D) &&
        ball_rigid_generated_scene_descriptor_3d_validate(
            &descriptor->resolved) &&
        descriptor->digest ==
            ball_rigid_generated_scene_z_up_v2_3d_digest(descriptor);
}

uint64_t ball_compound_scene_source_binding_z_up_v2_3d_digest(
    const BallCompoundSceneHandoffZUpSourceV2_3D* source) {
    if (!source)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_string(hash, source->schema);
    hash = hash_u64(hash, source->descriptor_digest);
    hash = hash_u64(hash, source->body_index);
    hash = hash_u64(hash, (uint64_t)source->body_id);
    hash = hash_string(hash, source->source_asset_id);
    hash = hash_string(hash, source->source_sha256);
    hash = hash_string(hash, source->representation_role);
    hash = hash_vec(hash, source->source_center_m);
    hash = hash_mat3(hash, source->principal_to_source);
    hash = hash_u64(hash, source->geometry_hash);
    return hash_u64(hash, source->body_hash);
}

uint64_t ball_compound_scene_handoff_z_up_v2_3d_digest(
    const BallCompoundSceneHandoffZUpV2_3D* handoff) {
    if (!handoff)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_string(hash, handoff->schema);
    hash = hash_u64(hash, handoff->schema_version);
    hash = hash_string(hash, handoff->coordinate_system);
    hash = hash_u64(hash, handoff->descriptor_digest);
    hash = hash_u64(hash, handoff->request_digest);
    hash = hash_u64(hash, handoff->room_spec_digest);
    hash = hash_u64(hash, handoff->result_digest);
    hash = hash_u64(hash, handoff->seed);
    hash = hash_double(hash, handoff->fixed_dt_s);
    for (size_t i = 0; i < BALL_COMPOUND_SCENE_Z_UP_BODY_COUNT_V2_3D; ++i) {
        const BallCompoundSceneHandoffZUpSourceV2_3D* source =
            &handoff->sources[i];
        hash = hash_u64(hash, source->binding_digest);
    }
    hash = hash_u64(hash, handoff->frame_count);
    for (size_t i = 0; i < handoff->frame_count; ++i) {
        hash = hash_u64(hash, handoff->frames[i].tick);
        for (size_t body = 0; body < BALL_COMPOUND_SCENE_Z_UP_BODY_COUNT_V2_3D;
             ++body) {
            const BallRigidCompoundSceneTransformFixtureTransform3D* value =
                &handoff->frames[i].bodies[body];
            hash = hash_u64(hash, (uint64_t)value->body_id);
            hash = hash_vec(hash, value->position_m);
            hash = hash_quat(hash, value->orientation);
        }
    }
    return hash;
}

bool ball_compound_scene_handoff_z_up_v2_3d_validate(
    const BallCompoundSceneHandoffZUpV2_3D* handoff) {
    if (!handoff || strcmp(handoff->schema,
            BALL_COMPOUND_SCENE_HANDOFF_Z_UP_SCHEMA_V2_3D) ||
        handoff->schema_version !=
            BALL_COMPOUND_SCENE_Z_UP_SCHEMA_VERSION_V2_3D ||
        strcmp(handoff->coordinate_system, BALL_RIGID_COORDINATE_SYSTEM_3D) ||
        !handoff->descriptor_digest || !handoff->request_digest ||
        !handoff->room_spec_digest || !handoff->result_digest ||
        !isfinite(handoff->fixed_dt_s) || !(handoff->fixed_dt_s > 0.0) ||
        !handoff->frames || handoff->frame_count < 2 ||
        handoff->frame_count > BALL_RIGID_GENERATED_SCENE_MAXIMUM_TICKS_3D + 1)
        return false;
    for (size_t body = 0; body < BALL_COMPOUND_SCENE_Z_UP_BODY_COUNT_V2_3D;
         ++body) {
        const BallCompoundSceneHandoffZUpSourceV2_3D* source =
            &handoff->sources[body];
        if (strcmp(source->schema,
                BALL_COMPOUND_SCENE_SOURCE_BINDING_Z_UP_SCHEMA_V2_3D) ||
            source->descriptor_digest != handoff->descriptor_digest ||
            source->body_index != body || !source->body_id ||
            !source->source_asset_id[0] ||
            !source->source_sha256[0] || !source->geometry_hash ||
            !source->body_hash || !source->representation_role[0] ||
            !finite_vec(source->source_center_m) ||
            !rotation_matrix(source->principal_to_source) ||
            source->binding_digest !=
                ball_compound_scene_source_binding_z_up_v2_3d_digest(source) ||
            (body && source->body_id == handoff->sources[0].body_id))
            return false;
    }
    for (size_t i = 0; i < handoff->frame_count; ++i) {
        if (handoff->frames[i].tick != i)
            return false;
        for (size_t body = 0; body < BALL_COMPOUND_SCENE_Z_UP_BODY_COUNT_V2_3D;
             ++body) {
            const BallRigidCompoundSceneTransformFixtureTransform3D* value =
                &handoff->frames[i].bodies[body];
            if (value->body_id != handoff->sources[body].body_id ||
                !finite_vec(value->position_m) ||
                !isfinite(value->orientation.w) ||
                !finite_vec((BallCollisionVec3){value->orientation.x,
                                                value->orientation.y,
                                                value->orientation.z}))
                return false;
        }
    }
    return handoff->digest ==
        ball_compound_scene_handoff_z_up_v2_3d_digest(handoff);
}

const char* ball_compound_scene_static_room_z_up_role_v2_3d_name(
    BallCompoundSceneStaticRoomZUpRoleV2_3D role) {
    static const char* names[] = {
        "floor", "ceiling", "x_min", "x_max", "y_min", "y_max"};
    return role >= 0 && role < BALL_COMPOUND_SCENE_Z_UP_SURFACE_COUNT_V2_3D
        ? names[role] : NULL;
}

static uint64_t surface_digest(
    const BallCompoundSceneStaticRoomZUpSurfaceV2_3D* surface) {
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_u64(hash, surface->role);
    hash = hash_string(hash, surface->surface_id);
    hash = hash_u64(hash, (uint64_t)surface->body_id);
    hash = hash_u64(hash, surface->contact_mask_bit);
    hash = hash_vec(hash, surface->collision_box_center_m);
    hash = hash_vec(hash, surface->collision_box_half_extent_m);
    hash = hash_vec(hash, surface->interior_plane_origin_m);
    hash = hash_vec(hash, surface->inward_normal);
    hash = hash_vec(hash, surface->tangent_u);
    hash = hash_vec(hash, surface->tangent_v);
    hash = hash_double(hash, surface->half_extent_u_m);
    hash = hash_double(hash, surface->half_extent_v_m);
    hash = hash_double(hash, surface->restitution);
    return hash_double(hash, surface->friction);
}

uint64_t ball_compound_scene_static_room_z_up_v2_3d_digest(
    const BallCompoundSceneStaticRoomZUpV2_3D* room) {
    if (!room)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_string(hash, room->schema);
    hash = hash_u64(hash, room->schema_version);
    hash = hash_string(hash, room->coordinate_system);
    hash = hash_u64(hash, room->request_digest);
    hash = hash_u64(hash, room->room_spec_digest);
    hash = hash_u64(hash, room->result_digest);
    hash = hash_u64(hash, room->handoff_digest);
    hash = hash_u64(hash, room->surface_count);
    return hash_u64(hash, room->surface_set_digest);
}

bool ball_compound_scene_static_room_z_up_v2_3d_validate(
    const BallCompoundSceneStaticRoomZUpV2_3D* room) {
    if (!room || strcmp(room->schema,
            BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_SCHEMA_V2_3D) ||
        room->schema_version !=
            BALL_COMPOUND_SCENE_Z_UP_SCHEMA_VERSION_V2_3D ||
        strcmp(room->coordinate_system, BALL_RIGID_COORDINATE_SYSTEM_3D) ||
        !room->request_digest || !room->room_spec_digest ||
        !room->result_digest || !room->handoff_digest ||
        room->surface_count != BALL_COMPOUND_SCENE_Z_UP_SURFACE_COUNT_V2_3D)
        return false;
    uint64_t set_hash = UINT64_C(1469598103934665603);
    for (size_t i = 0; i < room->surface_count; ++i) {
        const BallCompoundSceneStaticRoomZUpSurfaceV2_3D* surface =
            &room->surfaces[i];
        const char* role = ball_compound_scene_static_room_z_up_role_v2_3d_name(
            surface->role);
        if (!role || surface->role !=
                (BallCompoundSceneStaticRoomZUpRoleV2_3D)i ||
            strcmp(surface->surface_id, role) ||
            surface->body_id !=
                BALL_RIGID_COMPOUND_SCENE_PAIR_ROOM_WALL_BODY_ID_BASE_3D +
                    (int)i ||
            surface->contact_mask_bit != (uint8_t)(1u << i) ||
            !finite_vec(surface->collision_box_center_m) ||
            !finite_vec(surface->collision_box_half_extent_m) ||
            !finite_vec(surface->interior_plane_origin_m) ||
            !unit_vec(surface->inward_normal) || !unit_vec(surface->tangent_u) ||
            !unit_vec(surface->tangent_v) || !(surface->half_extent_u_m > 0) ||
            !(surface->half_extent_v_m > 0) ||
            surface->digest != surface_digest(surface))
            return false;
        set_hash = hash_u64(set_hash, surface->digest);
    }
    return set_hash == room->surface_set_digest && room->digest ==
        ball_compound_scene_static_room_z_up_v2_3d_digest(room);
}

static void derive_surface(size_t index,
                           BallCompoundSceneStaticRoomZUpSurfaceV2_3D* value) {
    const BallCollisionVec3 center = value->collision_box_center_m;
    const BallCollisionVec3 half = value->collision_box_half_extent_m;
    if (index == 0 || index == 1) {
        const double sign = index == 0 ? 1.0 : -1.0;
        value->interior_plane_origin_m =
            (BallCollisionVec3){center.x, center.y, center.z + sign*half.z};
        value->inward_normal = (BallCollisionVec3){0,0,sign};
        value->tangent_u = (BallCollisionVec3){1,0,0};
        value->tangent_v = (BallCollisionVec3){0,1,0};
        value->half_extent_u_m = half.x;
        value->half_extent_v_m = half.y;
    } else if (index == 2 || index == 3) {
        const double sign = index == 2 ? 1.0 : -1.0;
        value->interior_plane_origin_m =
            (BallCollisionVec3){center.x + sign*half.x, center.y, center.z};
        value->inward_normal = (BallCollisionVec3){sign,0,0};
        value->tangent_u = (BallCollisionVec3){0,1,0};
        value->tangent_v = (BallCollisionVec3){0,0,1};
        value->half_extent_u_m = half.y;
        value->half_extent_v_m = half.z;
    } else {
        const double sign = index == 4 ? 1.0 : -1.0;
        value->interior_plane_origin_m =
            (BallCollisionVec3){center.x, center.y + sign*half.y, center.z};
        value->inward_normal = (BallCollisionVec3){0,sign,0};
        value->tangent_u = (BallCollisionVec3){1,0,0};
        value->tangent_v = (BallCollisionVec3){0,0,1};
        value->half_extent_u_m = half.x;
        value->half_extent_v_m = half.z;
    }
}

bool ball_compound_scene_z_up_producer_v2_3d_build(
    const BallRigidGeneratedSceneDescriptor3D* descriptor,
    const BallRigidCompoundSceneRequest3D* request,
    const BallRigidCompoundScenePairRoomSpec3D* room_spec,
    const BallRigidCompoundScenePairRoomResult3D* result,
    const BallCollisionRepresentationArtifact3D* const source_artifacts[
        BALL_COMPOUND_SCENE_Z_UP_BODY_COUNT_V2_3D],
    BallCompoundSceneZUpProducerV2_3D* output) {
    if (!descriptor || !request || !room_spec || !result ||
        !source_artifacts || !output ||
        !ball_rigid_generated_scene_descriptor_3d_validate(descriptor) ||
        !ball_rigid_compound_scene_request_3d_validate(request, NULL) ||
        !ball_rigid_compound_scene_pair_room_spec_3d_validate(room_spec) ||
        !ball_rigid_compound_scene_pair_room_result_3d_validate(result) ||
        !result->accepted || request->resolved_pair.descriptor_digest !=
            descriptor->descriptor_digest || result->pair_request_digest !=
            request->request_digest || result->room_spec_digest !=
            room_spec->spec_digest)
        return false;
    BallCompoundSceneZUpProducerV2_3D built;
    ball_compound_scene_z_up_producer_v2_3d_init(&built);
    strcpy(built.descriptor.schema,
           BALL_RIGID_GENERATED_SCENE_Z_UP_SCHEMA_V2_3D);
    built.descriptor.schema_version =
        BALL_COMPOUND_SCENE_Z_UP_SCHEMA_VERSION_V2_3D;
    strcpy(built.descriptor.coordinate_system, BALL_RIGID_COORDINATE_SYSTEM_3D);
    built.descriptor.resolved = *descriptor;
    built.descriptor.digest =
        ball_rigid_generated_scene_z_up_v2_3d_digest(&built.descriptor);

    strcpy(built.handoff.schema,
           BALL_COMPOUND_SCENE_HANDOFF_Z_UP_SCHEMA_V2_3D);
    built.handoff.schema_version =
        BALL_COMPOUND_SCENE_Z_UP_SCHEMA_VERSION_V2_3D;
    strcpy(built.handoff.coordinate_system, BALL_RIGID_COORDINATE_SYSTEM_3D);
    built.handoff.descriptor_digest = built.descriptor.digest;
    built.handoff.request_digest = request->request_digest;
    built.handoff.room_spec_digest = room_spec->spec_digest;
    built.handoff.result_digest = result->result_digest;
    built.handoff.seed = descriptor->seed;
    built.handoff.fixed_dt_s = room_spec->fixed_dt_s;
    built.handoff.frame_count = result->frame_count;
    built.handoff.frames = calloc(result->frame_count,
                                  sizeof(*built.handoff.frames));
    if (!built.handoff.frames)
        return false;
    for (size_t body = 0; body < BALL_COMPOUND_SCENE_Z_UP_BODY_COUNT_V2_3D;
         ++body) {
        const BallRigidGeneratedSceneBodyDescriptor3D* source =
            &descriptor->bodies[body];
        const BallCollisionRepresentationArtifact3D* artifact =
            source_artifacts[body];
        if (!artifact || strcmp(artifact->metadata.status, "accepted") ||
            strcmp(artifact->metadata.source_asset_id,
                   source->shape.source_asset_id) ||
            strcmp(artifact->metadata.source_sha256,
                   source->shape.source_sha256) ||
            artifact->metadata.geometry_hash != source->shape.geometry_hash ||
            artifact->metadata.body_hash != source->shape.body_hash ||
            !ball_collision_principal_frame_3d_validate(
                &artifact->source_frame)) {
            ball_compound_scene_z_up_producer_v2_3d_free(&built);
            return false;
        }
        strcpy(built.handoff.sources[body].schema,
               BALL_COMPOUND_SCENE_SOURCE_BINDING_Z_UP_SCHEMA_V2_3D);
        built.handoff.sources[body].descriptor_digest =
            built.descriptor.digest;
        built.handoff.sources[body].body_index = body;
        built.handoff.sources[body].body_id = source->body_id;
        strcpy(built.handoff.sources[body].source_asset_id,
               source->shape.source_asset_id);
        strcpy(built.handoff.sources[body].source_sha256,
               source->shape.source_sha256);
        strcpy(built.handoff.sources[body].representation_role,
               artifact->metadata.role_id);
        built.handoff.sources[body].source_center_m =
            artifact->source_frame.source_center_m;
        built.handoff.sources[body].principal_to_source =
            artifact->source_frame.principal_to_source;
        built.handoff.sources[body].geometry_hash = source->shape.geometry_hash;
        built.handoff.sources[body].body_hash = source->shape.body_hash;
        built.handoff.sources[body].binding_digest =
            ball_compound_scene_source_binding_z_up_v2_3d_digest(
                &built.handoff.sources[body]);
    }
    for (size_t i = 0; i < result->frame_count; ++i) {
        built.handoff.frames[i].tick = result->frames[i].tick;
        for (size_t body = 0; body < BALL_COMPOUND_SCENE_Z_UP_BODY_COUNT_V2_3D;
             ++body) {
            built.handoff.frames[i].bodies[body] =
                (BallRigidCompoundSceneTransformFixtureTransform3D){
                    .body_id = result->frames[i].bodies[body].body_id,
                    .position_m = result->frames[i].bodies[body].position_m,
                    .orientation = result->frames[i].bodies[body].orientation};
        }
    }
    built.handoff.digest =
        ball_compound_scene_handoff_z_up_v2_3d_digest(&built.handoff);

    strcpy(built.room.schema,
           BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_SCHEMA_V2_3D);
    built.room.schema_version =
        BALL_COMPOUND_SCENE_Z_UP_SCHEMA_VERSION_V2_3D;
    strcpy(built.room.coordinate_system, BALL_RIGID_COORDINATE_SYSTEM_3D);
    built.room.request_digest = request->request_digest;
    built.room.room_spec_digest = room_spec->spec_digest;
    built.room.result_digest = result->result_digest;
    built.room.handoff_digest = built.handoff.digest;
    built.room.surface_count = BALL_COMPOUND_SCENE_Z_UP_SURFACE_COUNT_V2_3D;
    uint64_t set_hash = UINT64_C(1469598103934665603);
    for (size_t i = 0; i < built.room.surface_count; ++i) {
        const BallRigidCompoundScenePairRoomWall3D* wall = &room_spec->walls[i];
        BallCompoundSceneStaticRoomZUpSurfaceV2_3D* surface =
            &built.room.surfaces[i];
        surface->role = (BallCompoundSceneStaticRoomZUpRoleV2_3D)i;
        strcpy(surface->surface_id,
            ball_compound_scene_static_room_z_up_role_v2_3d_name(surface->role));
        surface->body_id = wall->body_id;
        surface->contact_mask_bit = (uint8_t)(1u << i);
        surface->collision_box_center_m = wall->center_m;
        surface->collision_box_half_extent_m = wall->half_extent_m;
        surface->restitution = wall->restitution;
        surface->friction = wall->friction;
        derive_surface(i, surface);
        surface->digest = surface_digest(surface);
        set_hash = hash_u64(set_hash, surface->digest);
    }
    built.room.surface_set_digest = set_hash;
    built.room.digest =
        ball_compound_scene_static_room_z_up_v2_3d_digest(&built.room);
    if (!ball_rigid_generated_scene_z_up_v2_3d_validate(&built.descriptor) ||
        !ball_compound_scene_handoff_z_up_v2_3d_validate(&built.handoff) ||
        !ball_compound_scene_static_room_z_up_v2_3d_validate(&built.room)) {
        ball_compound_scene_z_up_producer_v2_3d_free(&built);
        return false;
    }
    ball_compound_scene_z_up_producer_v2_3d_free(output);
    *output = built;
    return true;
}
