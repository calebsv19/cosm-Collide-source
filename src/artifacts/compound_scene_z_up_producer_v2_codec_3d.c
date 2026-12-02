#include "artifacts/compound_scene_z_up_producer_v2_3d.h"

#include "physics/rigid3d/rigid_compound_scene_codec_3d.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct TextWriter {
    char* output;
    size_t size;
    size_t offset;
    bool ok;
} TextWriter;

static void fail(BallCompoundSceneZUpCodecFailureV2_3D* failure,
                 BallCompoundSceneZUpCodecFailureV2_3D value) {
    if (failure)
        *failure = value;
}

static void append(TextWriter* writer, const char* format, ...) {
    if (!writer || !writer->ok || writer->offset >= writer->size)
        return;
    va_list args;
    va_start(args, format);
    const int count = vsnprintf(writer->output + writer->offset,
        writer->size - writer->offset, format, args);
    va_end(args);
    if (count < 0 || (size_t)count >= writer->size - writer->offset) {
        writer->ok = false;
        return;
    }
    writer->offset += (size_t)count;
}

static bool next_line(const char** cursor, char* line, size_t line_size) {
    if (!cursor || !*cursor || !line || line_size < 2)
        return false;
    const char* newline = strchr(*cursor, '\n');
    if (!newline || newline == *cursor ||
        (size_t)(newline - *cursor) >= line_size)
        return false;
    const size_t length = (size_t)(newline - *cursor);
    memcpy(line, *cursor, length);
    line[length] = '\0';
    *cursor = newline + 1;
    return true;
}

bool ball_rigid_generated_scene_z_up_v2_3d_format(
    const BallRigidGeneratedSceneZUpV2_3D* descriptor,
    char* output, size_t output_size) {
    if (!output || !output_size ||
        !ball_rigid_generated_scene_z_up_v2_3d_validate(descriptor))
        return false;
    char* request_text = malloc(
        BALL_RIGID_COMPOUND_SCENE_REQUEST_TEXT_CAPACITY_3D);
    if (!request_text)
        return false;
    BallRigidCompoundSceneRequest3D request;
    const bool request_ok = ball_rigid_compound_scene_request_3d_from_generated(
        &descriptor->resolved, &request) &&
        ball_rigid_compound_scene_request_3d_format(
            &request, request_text,
            BALL_RIGID_COMPOUND_SCENE_REQUEST_TEXT_CAPACITY_3D);
    if (!request_ok) {
        free(request_text);
        return false;
    }
    TextWriter writer = {output, output_size, 0, true};
    append(&writer, "%s\nversion %u\ncoordinate_system %s\n"
        "digest %016llx\nrequest_begin\n%srequest_end\n",
        descriptor->schema, descriptor->schema_version,
        descriptor->coordinate_system,
        (unsigned long long)descriptor->digest, request_text);
    free(request_text);
    return writer.ok;
}

bool ball_rigid_generated_scene_z_up_v2_3d_parse(
    const char* text, BallRigidGeneratedSceneZUpV2_3D* output,
    BallCompoundSceneZUpCodecFailureV2_3D* failure) {
    fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_NONE_V2_3D);
    if (!text || !output) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_INPUT_V2_3D);
        return false;
    }
    char schema[64], coordinate[64];
    unsigned version = 0;
    unsigned long long digest = 0;
    int payload_offset = -1;
    if (sscanf(text, "%63[^\n]\nversion %u\ncoordinate_system %63s\n"
            "digest %llx\nrequest_begin\n%n",
            schema, &version, coordinate, &digest, &payload_offset) != 4 ||
        payload_offset < 0 ||
        strcmp(schema, BALL_RIGID_GENERATED_SCENE_Z_UP_SCHEMA_V2_3D) ||
        version != BALL_COMPOUND_SCENE_Z_UP_SCHEMA_VERSION_V2_3D ||
        strcmp(coordinate, BALL_RIGID_COORDINATE_SYSTEM_3D)) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_SCHEMA_V2_3D);
        return false;
    }
    const char* payload = text + payload_offset;
    const char* end = strstr(payload, "request_end\n");
    if (!end || end[12] != '\0' || end == payload) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
        return false;
    }
    const size_t payload_size = (size_t)(end - payload);
    char* request_text = malloc(payload_size + 1);
    if (!request_text) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_ALLOCATION_V2_3D);
        return false;
    }
    memcpy(request_text, payload, payload_size);
    request_text[payload_size] = '\0';
    BallRigidCompoundSceneRequest3D request;
    BallRigidCompoundSceneCodecFailure3D request_failure;
    const bool parsed = ball_rigid_compound_scene_request_3d_parse(
        request_text, &request, &request_failure);
    free(request_text);
    if (!parsed) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
        return false;
    }
    BallRigidGeneratedSceneZUpV2_3D value = {0};
    strcpy(value.schema, schema);
    value.schema_version = version;
    strcpy(value.coordinate_system, coordinate);
    value.resolved = request.resolved_pair;
    value.digest = (uint64_t)digest;
    if (!ball_rigid_generated_scene_z_up_v2_3d_validate(&value)) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
        return false;
    }
    char* canonical = malloc(BALL_RIGID_GENERATED_SCENE_Z_UP_TEXT_CAPACITY_V2_3D);
    const bool canonical_ok = canonical &&
        ball_rigid_generated_scene_z_up_v2_3d_format(
            &value, canonical,
            BALL_RIGID_GENERATED_SCENE_Z_UP_TEXT_CAPACITY_V2_3D) &&
        !strcmp(text, canonical);
    free(canonical);
    if (!canonical_ok) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
        return false;
    }
    *output = value;
    return true;
}

bool ball_compound_scene_handoff_z_up_v2_3d_format(
    const BallCompoundSceneHandoffZUpV2_3D* handoff,
    char* output, size_t output_size) {
    if (!output || !output_size ||
        !ball_compound_scene_handoff_z_up_v2_3d_validate(handoff))
        return false;
    TextWriter writer = {output, output_size, 0, true};
    append(&writer, "%s\nversion %u\ncoordinate_system %s\n"
        "provenance %016llx %016llx %016llx %016llx %016llx %a\n",
        handoff->schema, handoff->schema_version, handoff->coordinate_system,
        (unsigned long long)handoff->descriptor_digest,
        (unsigned long long)handoff->request_digest,
        (unsigned long long)handoff->room_spec_digest,
        (unsigned long long)handoff->result_digest,
        (unsigned long long)handoff->seed, handoff->fixed_dt_s);
    for (size_t i = 0; i < BALL_COMPOUND_SCENE_Z_UP_BODY_COUNT_V2_3D; ++i) {
        const BallCompoundSceneHandoffZUpSourceV2_3D* source =
            &handoff->sources[i];
        append(&writer,
            "source %s %016llx %zu %d %s %s %s "
            "%a %a %a "
            "%a %a %a %a %a %a %a %a %a "
            "%016llx %016llx %016llx\n",
            source->schema,
            (unsigned long long)source->descriptor_digest,
            source->body_index, source->body_id,
            source->source_asset_id, source->source_sha256,
            source->representation_role,
            source->source_center_m.x, source->source_center_m.y,
            source->source_center_m.z,
            source->principal_to_source.m[0][0],
            source->principal_to_source.m[0][1],
            source->principal_to_source.m[0][2],
            source->principal_to_source.m[1][0],
            source->principal_to_source.m[1][1],
            source->principal_to_source.m[1][2],
            source->principal_to_source.m[2][0],
            source->principal_to_source.m[2][1],
            source->principal_to_source.m[2][2],
            (unsigned long long)source->geometry_hash,
            (unsigned long long)source->body_hash,
            (unsigned long long)source->binding_digest);
    }
    append(&writer, "frame_count %zu\n", handoff->frame_count);
    for (size_t i = 0; i < handoff->frame_count; ++i) {
        const BallRigidCompoundSceneTransformFixtureFrame3D* frame =
            &handoff->frames[i];
        append(&writer, "frame %llu",
               (unsigned long long)frame->tick);
        for (size_t body = 0; body < BALL_COMPOUND_SCENE_Z_UP_BODY_COUNT_V2_3D;
             ++body) {
            const BallRigidCompoundSceneTransformFixtureTransform3D* value =
                &frame->bodies[body];
            append(&writer, " %d %a %a %a %a %a %a %a", value->body_id,
                value->position_m.x, value->position_m.y, value->position_m.z,
                value->orientation.w, value->orientation.x,
                value->orientation.y, value->orientation.z);
        }
        append(&writer, "\n");
    }
    append(&writer, "digest %016llx\nend\n",
           (unsigned long long)handoff->digest);
    return writer.ok;
}

bool ball_compound_scene_handoff_z_up_v2_3d_parse(
    const char* text, BallCompoundSceneHandoffZUpV2_3D* output,
    BallCompoundSceneZUpCodecFailureV2_3D* failure) {
    fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_NONE_V2_3D);
    if (!text || !output) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_INPUT_V2_3D);
        return false;
    }
    BallCompoundSceneHandoffZUpV2_3D value = {0};
    const char* cursor = text;
    char line[2048];
    if (!next_line(&cursor, line, sizeof(line)) ||
        strcmp(line, BALL_COMPOUND_SCENE_HANDOFF_Z_UP_SCHEMA_V2_3D) ||
        !next_line(&cursor, line, sizeof(line)) ||
        sscanf(line, "version %u", &value.schema_version) != 1 ||
        !next_line(&cursor, line, sizeof(line)) ||
        sscanf(line, "coordinate_system %63s", value.coordinate_system) != 1 ||
        !next_line(&cursor, line, sizeof(line))) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_SCHEMA_V2_3D);
        return false;
    }
    strcpy(value.schema, BALL_COMPOUND_SCENE_HANDOFF_Z_UP_SCHEMA_V2_3D);
    unsigned long long descriptor_digest, request_digest, room_digest,
        result_digest, seed;
    if (sscanf(line, "provenance %llx %llx %llx %llx %llx %la",
            &descriptor_digest, &request_digest, &room_digest, &result_digest,
            &seed, &value.fixed_dt_s) != 6) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
        return false;
    }
    value.descriptor_digest = descriptor_digest;
    value.request_digest = request_digest;
    value.room_spec_digest = room_digest;
    value.result_digest = result_digest;
    value.seed = seed;
    for (size_t i = 0; i < BALL_COMPOUND_SCENE_Z_UP_BODY_COUNT_V2_3D; ++i) {
        unsigned long long descriptor, geometry, body_hash, binding;
        if (!next_line(&cursor, line, sizeof(line)) ||
            sscanf(line,
                "source %63s %llx %zu %d %63s %64s %31s "
                "%la %la %la "
                "%la %la %la %la %la %la %la %la %la "
                "%llx %llx %llx",
                value.sources[i].schema, &descriptor,
                &value.sources[i].body_index, &value.sources[i].body_id,
                value.sources[i].source_asset_id,
                value.sources[i].source_sha256,
                value.sources[i].representation_role,
                &value.sources[i].source_center_m.x,
                &value.sources[i].source_center_m.y,
                &value.sources[i].source_center_m.z,
                &value.sources[i].principal_to_source.m[0][0],
                &value.sources[i].principal_to_source.m[0][1],
                &value.sources[i].principal_to_source.m[0][2],
                &value.sources[i].principal_to_source.m[1][0],
                &value.sources[i].principal_to_source.m[1][1],
                &value.sources[i].principal_to_source.m[1][2],
                &value.sources[i].principal_to_source.m[2][0],
                &value.sources[i].principal_to_source.m[2][1],
                &value.sources[i].principal_to_source.m[2][2],
                &geometry, &body_hash, &binding) != 22) {
            fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
            return false;
        }
        value.sources[i].descriptor_digest = descriptor;
        value.sources[i].geometry_hash = geometry;
        value.sources[i].body_hash = body_hash;
        value.sources[i].binding_digest = binding;
    }
    if (!next_line(&cursor, line, sizeof(line)) ||
        sscanf(line, "frame_count %zu", &value.frame_count) != 1 ||
        value.frame_count < 2 ||
        value.frame_count > BALL_RIGID_GENERATED_SCENE_MAXIMUM_TICKS_3D + 1) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
        return false;
    }
    value.frames = calloc(value.frame_count, sizeof(*value.frames));
    if (!value.frames) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_ALLOCATION_V2_3D);
        return false;
    }
    for (size_t i = 0; i < value.frame_count; ++i) {
        unsigned long long tick;
        BallRigidCompoundSceneTransformFixtureTransform3D* a =
            &value.frames[i].bodies[0];
        BallRigidCompoundSceneTransformFixtureTransform3D* b =
            &value.frames[i].bodies[1];
        if (!next_line(&cursor, line, sizeof(line)) ||
            sscanf(line,
                "frame %llu %d %la %la %la %la %la %la %la "
                "%d %la %la %la %la %la %la %la",
                &tick, &a->body_id, &a->position_m.x, &a->position_m.y,
                &a->position_m.z, &a->orientation.w, &a->orientation.x,
                &a->orientation.y, &a->orientation.z, &b->body_id,
                &b->position_m.x, &b->position_m.y, &b->position_m.z,
                &b->orientation.w, &b->orientation.x, &b->orientation.y,
                &b->orientation.z) != 17) {
            free(value.frames);
            fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
            return false;
        }
        value.frames[i].tick = tick;
    }
    unsigned long long digest;
    if (!next_line(&cursor, line, sizeof(line)) ||
        sscanf(line, "digest %llx", &digest) != 1 ||
        !next_line(&cursor, line, sizeof(line)) || strcmp(line, "end") ||
        *cursor != '\0') {
        free(value.frames);
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
        return false;
    }
    value.digest = digest;
    if (!ball_compound_scene_handoff_z_up_v2_3d_validate(&value)) {
        free(value.frames);
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
        return false;
    }
    char* canonical = malloc(
        BALL_COMPOUND_SCENE_HANDOFF_Z_UP_TEXT_CAPACITY_V2_3D);
    const bool canonical_ok = canonical &&
        ball_compound_scene_handoff_z_up_v2_3d_format(
            &value, canonical,
            BALL_COMPOUND_SCENE_HANDOFF_Z_UP_TEXT_CAPACITY_V2_3D) &&
        !strcmp(text, canonical);
    free(canonical);
    if (!canonical_ok) {
        free(value.frames);
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
        return false;
    }
    ball_compound_scene_handoff_z_up_v2_3d_free(output);
    *output = value;
    return true;
}

bool ball_compound_scene_static_room_z_up_v2_3d_format(
    const BallCompoundSceneStaticRoomZUpV2_3D* room,
    char* output, size_t output_size) {
    if (!output || !output_size ||
        !ball_compound_scene_static_room_z_up_v2_3d_validate(room))
        return false;
    TextWriter writer = {output, output_size, 0, true};
    append(&writer, "%s\nversion %u\ncoordinate_system %s\n"
        "provenance %016llx %016llx %016llx %016llx\n"
        "surface_count %u\n",
        room->schema, room->schema_version, room->coordinate_system,
        (unsigned long long)room->request_digest,
        (unsigned long long)room->room_spec_digest,
        (unsigned long long)room->result_digest,
        (unsigned long long)room->handoff_digest, room->surface_count);
    for (size_t i = 0; i < room->surface_count; ++i) {
        const BallCompoundSceneStaticRoomZUpSurfaceV2_3D* s =
            &room->surfaces[i];
        append(&writer,
            "surface %d %s %d %u "
            "%a %a %a "
            "%a %a %a "
            "%a %a %a "
            "%a %a %a "
            "%a %a %a "
            "%a %a %a "
            "%a %a %a %a %016llx\n",
            s->role, s->surface_id, s->body_id, s->contact_mask_bit,
            s->collision_box_center_m.x, s->collision_box_center_m.y,
            s->collision_box_center_m.z, s->collision_box_half_extent_m.x,
            s->collision_box_half_extent_m.y,
            s->collision_box_half_extent_m.z, s->interior_plane_origin_m.x,
            s->interior_plane_origin_m.y, s->interior_plane_origin_m.z,
            s->inward_normal.x, s->inward_normal.y, s->inward_normal.z,
            s->tangent_u.x, s->tangent_u.y, s->tangent_u.z,
            s->tangent_v.x, s->tangent_v.y, s->tangent_v.z,
            s->half_extent_u_m, s->half_extent_v_m, s->restitution,
            s->friction, (unsigned long long)s->digest);
    }
    append(&writer, "surface_set_digest %016llx\ndigest %016llx\nend\n",
        (unsigned long long)room->surface_set_digest,
        (unsigned long long)room->digest);
    return writer.ok;
}

bool ball_compound_scene_static_room_z_up_v2_3d_parse(
    const char* text, BallCompoundSceneStaticRoomZUpV2_3D* output,
    BallCompoundSceneZUpCodecFailureV2_3D* failure) {
    fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_NONE_V2_3D);
    if (!text || !output) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_INPUT_V2_3D);
        return false;
    }
    BallCompoundSceneStaticRoomZUpV2_3D value = {0};
    const char* cursor = text;
    char line[4096];
    if (!next_line(&cursor, line, sizeof(line)) ||
        strcmp(line, BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_SCHEMA_V2_3D) ||
        !next_line(&cursor, line, sizeof(line)) ||
        sscanf(line, "version %u", &value.schema_version) != 1 ||
        !next_line(&cursor, line, sizeof(line)) ||
        sscanf(line, "coordinate_system %63s", value.coordinate_system) != 1 ||
        !next_line(&cursor, line, sizeof(line))) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_SCHEMA_V2_3D);
        return false;
    }
    strcpy(value.schema, BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_SCHEMA_V2_3D);
    unsigned long long request, spec, result, handoff;
    if (sscanf(line, "provenance %llx %llx %llx %llx",
            &request, &spec, &result, &handoff) != 4 ||
        !next_line(&cursor, line, sizeof(line)) ||
        sscanf(line, "surface_count %u", &value.surface_count) != 1 ||
        value.surface_count != BALL_COMPOUND_SCENE_Z_UP_SURFACE_COUNT_V2_3D) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
        return false;
    }
    value.request_digest = request;
    value.room_spec_digest = spec;
    value.result_digest = result;
    value.handoff_digest = handoff;
    for (size_t i = 0; i < value.surface_count; ++i) {
        BallCompoundSceneStaticRoomZUpSurfaceV2_3D* s = &value.surfaces[i];
        int role;
        unsigned bit;
        unsigned long long digest;
        if (!next_line(&cursor, line, sizeof(line)) ||
            sscanf(line,
                "surface %d %31s %d %u "
                "%la %la %la "
                "%la %la %la "
                "%la %la %la "
                "%la %la %la "
                "%la %la %la "
                "%la %la %la "
                "%la %la %la %la %llx",
                &role, s->surface_id, &s->body_id, &bit,
                &s->collision_box_center_m.x, &s->collision_box_center_m.y,
                &s->collision_box_center_m.z,
                &s->collision_box_half_extent_m.x,
                &s->collision_box_half_extent_m.y,
                &s->collision_box_half_extent_m.z,
                &s->interior_plane_origin_m.x, &s->interior_plane_origin_m.y,
                &s->interior_plane_origin_m.z, &s->inward_normal.x,
                &s->inward_normal.y, &s->inward_normal.z, &s->tangent_u.x,
                &s->tangent_u.y, &s->tangent_u.z, &s->tangent_v.x,
                &s->tangent_v.y, &s->tangent_v.z, &s->half_extent_u_m,
                &s->half_extent_v_m, &s->restitution, &s->friction,
                &digest) != 27) {
            fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
            return false;
        }
        s->role = (BallCompoundSceneStaticRoomZUpRoleV2_3D)role;
        s->contact_mask_bit = (uint8_t)bit;
        s->digest = digest;
    }
    unsigned long long set_digest, digest;
    if (!next_line(&cursor, line, sizeof(line)) ||
        sscanf(line, "surface_set_digest %llx", &set_digest) != 1 ||
        !next_line(&cursor, line, sizeof(line)) ||
        sscanf(line, "digest %llx", &digest) != 1 ||
        !next_line(&cursor, line, sizeof(line)) || strcmp(line, "end") ||
        *cursor != '\0') {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
        return false;
    }
    value.surface_set_digest = set_digest;
    value.digest = digest;
    if (!ball_compound_scene_static_room_z_up_v2_3d_validate(&value)) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
        return false;
    }
    char canonical[BALL_COMPOUND_SCENE_STATIC_ROOM_Z_UP_TEXT_CAPACITY_V2_3D];
    if (!ball_compound_scene_static_room_z_up_v2_3d_format(
            &value, canonical, sizeof(canonical)) || strcmp(text, canonical)) {
        fail(failure, BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_PAYLOAD_V2_3D);
        return false;
    }
    *output = value;
    return true;
}

const char* ball_compound_scene_z_up_codec_failure_v2_3d_name(
    BallCompoundSceneZUpCodecFailureV2_3D failure) {
    static const char* names[] = {
        "none", "input", "schema", "payload", "allocation", "io"};
    return failure >= 0 && failure <=
        BALL_COMPOUND_SCENE_Z_UP_CODEC_FAILURE_IO_V2_3D
        ? names[failure] : "unknown";
}
