#include "artifacts/compound_scene_static_room_3d.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { BALL_STATIC_ROOM_PAYLOAD_CAPACITY_3D = 4096 };

typedef struct Writer3D {
    unsigned char* bytes;
    size_t size;
    size_t capacity;
    bool ok;
} Writer3D;

typedef struct Reader3D {
    const unsigned char* bytes;
    size_t size;
    size_t offset;
    bool ok;
} Reader3D;

static void fail(BallCompoundSceneStaticRoomFailure3D* failure,
                 BallCompoundSceneStaticRoomFailure3D value) {
    if (failure)
        *failure = value;
}

static uint64_t hash_bytes(uint64_t hash, const void* data, size_t size) {
    const unsigned char* bytes = data;
    for (size_t i = 0; i < size; ++i) {
        hash ^= bytes[i];
        hash *= UINT64_C(1099511628211);
    }
    return hash;
}

static void writer_put(Writer3D* writer, const void* data, size_t size) {
    if (!writer || !writer->ok || !data || size > writer->capacity - writer->size) {
        if (writer)
            writer->ok = false;
        return;
    }
    memcpy(writer->bytes + writer->size, data, size);
    writer->size += size;
}
static void writer_u32(Writer3D* writer, uint32_t value) {
    unsigned char bytes[4];
    for (size_t i = 0; i < sizeof(bytes); ++i)
        bytes[i] = (unsigned char)(value >> (8u * i));
    writer_put(writer, bytes, sizeof(bytes));
}
static void writer_u64(Writer3D* writer, uint64_t value) {
    unsigned char bytes[8];
    for (size_t i = 0; i < sizeof(bytes); ++i)
        bytes[i] = (unsigned char)(value >> (8u * i));
    writer_put(writer, bytes, sizeof(bytes));
}
static void writer_double(Writer3D* writer, double value) {
    uint64_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    writer_u64(writer, bits);
}
static void writer_string(Writer3D* writer, const char* value) {
    const size_t size = value ? strlen(value) : 0;
    if (size > UINT32_MAX) {
        writer->ok = false;
        return;
    }
    writer_u32(writer, (uint32_t)size);
    if (size)
        writer_put(writer, value, size);
}
static void writer_vec3(Writer3D* writer, BallCollisionVec3 value) {
    writer_double(writer, value.x);
    writer_double(writer, value.y);
    writer_double(writer, value.z);
}
static void writer_quat(Writer3D* writer, BallCollisionQuat3D value) {
    writer_double(writer, value.w);
    writer_double(writer, value.x);
    writer_double(writer, value.y);
    writer_double(writer, value.z);
}

static void reader_get(Reader3D* reader, void* output, size_t size) {
    if (!reader || !reader->ok || !output || size > reader->size - reader->offset) {
        if (reader)
            reader->ok = false;
        return;
    }
    memcpy(output, reader->bytes + reader->offset, size);
    reader->offset += size;
}
static uint32_t reader_u32(Reader3D* reader) {
    unsigned char bytes[4] = {0};
    reader_get(reader, bytes, sizeof(bytes));
    uint32_t value = 0;
    for (size_t i = 0; i < sizeof(bytes); ++i)
        value |= (uint32_t)bytes[i] << (8u * i);
    return value;
}
static uint64_t reader_u64(Reader3D* reader) {
    unsigned char bytes[8] = {0};
    reader_get(reader, bytes, sizeof(bytes));
    uint64_t value = 0;
    for (size_t i = 0; i < sizeof(bytes); ++i)
        value |= (uint64_t)bytes[i] << (8u * i);
    return value;
}
static double reader_double(Reader3D* reader) {
    const uint64_t bits = reader_u64(reader);
    double value = 0.0;
    memcpy(&value, &bits, sizeof(value));
    return value;
}
static void reader_string(Reader3D* reader, char* output, size_t capacity) {
    const uint32_t size = reader_u32(reader);
    if (!reader->ok || !output || !capacity || size >= capacity ||
        size > reader->size - reader->offset) {
        reader->ok = false;
        return;
    }
    reader_get(reader, output, size);
    output[size] = '\0';
}
static BallCollisionVec3 reader_vec3(Reader3D* reader) {
    return (BallCollisionVec3){reader_double(reader), reader_double(reader),
        reader_double(reader)};
}
static BallCollisionQuat3D reader_quat(Reader3D* reader) {
    return (BallCollisionQuat3D){reader_double(reader), reader_double(reader),
        reader_double(reader), reader_double(reader)};
}

static bool encode_payload(const BallCompoundSceneStaticRoom3D* room,
                           unsigned char* payload, size_t capacity,
                           size_t* payload_size) {
    if (!ball_compound_scene_static_room_3d_validate(room) || !payload ||
        !payload_size)
        return false;
    Writer3D writer = {.bytes = payload, .capacity = capacity, .ok = true};
    writer_string(&writer, room->schema);
    writer_u32(&writer, room->schema_version);
    writer_string(&writer, room->artifact_id);
    writer_string(&writer, room->room_id);
    writer_string(&writer, room->coordinate_system);
    writer_u64(&writer, room->provenance.pair_request_digest);
    writer_u64(&writer, room->provenance.room_spec_digest);
    writer_u64(&writer, room->provenance.pair_room_result_digest);
    writer_u64(&writer, room->provenance.transform_fixture_digest);
    writer_u64(&writer, room->provenance.seed);
    writer_double(&writer, room->provenance.fixed_dt_s);
    writer_u32(&writer, room->surface_count);
    for (size_t i = 0; i < room->surface_count; ++i) {
        const BallCompoundSceneStaticRoomSurface3D* surface = &room->surfaces[i];
        writer_u32(&writer, (uint32_t)surface->role);
        writer_string(&writer, surface->surface_id);
        writer_u32(&writer, (uint32_t)surface->body_id);
        writer_u32(&writer, surface->contact_mask_bit);
        writer_vec3(&writer, surface->collision_box_center_m);
        writer_vec3(&writer, surface->collision_box_half_extent_m);
        writer_quat(&writer, surface->collision_box_orientation);
        writer_vec3(&writer, surface->interior_plane_origin_m);
        writer_vec3(&writer, surface->inward_normal);
        writer_vec3(&writer, surface->tangent_u);
        writer_vec3(&writer, surface->tangent_v);
        writer_double(&writer, surface->half_extent_u_m);
        writer_double(&writer, surface->half_extent_v_m);
        writer_double(&writer, surface->restitution);
        writer_double(&writer, surface->friction);
        writer_u64(&writer, surface->surface_digest);
    }
    writer_u64(&writer, room->surface_set_digest);
    writer_u64(&writer, room->artifact_digest);
    *payload_size = writer.size;
    return writer.ok;
}

static bool decode_payload(const unsigned char* payload, size_t payload_size,
                           BallCompoundSceneStaticRoom3D* output) {
    Reader3D reader = {.bytes = payload, .size = payload_size, .ok = true};
    BallCompoundSceneStaticRoom3D room;
    ball_compound_scene_static_room_3d_init(&room);
    reader_string(&reader, room.schema, sizeof(room.schema));
    room.schema_version = reader_u32(&reader);
    reader_string(&reader, room.artifact_id, sizeof(room.artifact_id));
    reader_string(&reader, room.room_id, sizeof(room.room_id));
    reader_string(&reader, room.coordinate_system, sizeof(room.coordinate_system));
    room.provenance.pair_request_digest = reader_u64(&reader);
    room.provenance.room_spec_digest = reader_u64(&reader);
    room.provenance.pair_room_result_digest = reader_u64(&reader);
    room.provenance.transform_fixture_digest = reader_u64(&reader);
    room.provenance.seed = reader_u64(&reader);
    room.provenance.fixed_dt_s = reader_double(&reader);
    room.surface_count = reader_u32(&reader);
    if (room.surface_count != BALL_COMPOUND_SCENE_STATIC_ROOM_SURFACE_COUNT_3D)
        reader.ok = false;
    for (size_t i = 0; reader.ok && i < room.surface_count; ++i) {
        BallCompoundSceneStaticRoomSurface3D* surface = &room.surfaces[i];
        surface->role = (BallCompoundSceneStaticRoomRole3D)reader_u32(&reader);
        reader_string(&reader, surface->surface_id, sizeof(surface->surface_id));
        surface->body_id = (int)reader_u32(&reader);
        surface->contact_mask_bit = (uint8_t)reader_u32(&reader);
        surface->collision_box_center_m = reader_vec3(&reader);
        surface->collision_box_half_extent_m = reader_vec3(&reader);
        surface->collision_box_orientation = reader_quat(&reader);
        surface->interior_plane_origin_m = reader_vec3(&reader);
        surface->inward_normal = reader_vec3(&reader);
        surface->tangent_u = reader_vec3(&reader);
        surface->tangent_v = reader_vec3(&reader);
        surface->half_extent_u_m = reader_double(&reader);
        surface->half_extent_v_m = reader_double(&reader);
        surface->restitution = reader_double(&reader);
        surface->friction = reader_double(&reader);
        surface->surface_digest = reader_u64(&reader);
    }
    room.surface_set_digest = reader_u64(&reader);
    room.artifact_digest = reader_u64(&reader);
    if (!reader.ok || reader.offset != reader.size ||
        !ball_compound_scene_static_room_3d_validate(&room))
        return false;
    *output = room;
    return true;
}

static int hex_digit(char value) {
    if (value >= '0' && value <= '9') return value - '0';
    if (value >= 'a' && value <= 'f') return value - 'a' + 10;
    return -1;
}

bool ball_compound_scene_static_room_3d_format(
    const BallCompoundSceneStaticRoom3D* room,
    char* output, size_t output_size) {
    unsigned char payload[BALL_STATIC_ROOM_PAYLOAD_CAPACITY_3D];
    size_t payload_size = 0;
    if (!output || !output_size ||
        !encode_payload(room, payload, sizeof(payload), &payload_size))
        return false;
    const int prefix_size = snprintf(output, output_size,
        "%s\ncodec_version=%u\npayload_hex=",
        BALL_COMPOUND_SCENE_STATIC_ROOM_SCHEMA_3D,
        BALL_COMPOUND_SCENE_STATIC_ROOM_CODEC_VERSION_3D);
    if (prefix_size < 0 || (size_t)prefix_size >= output_size ||
        payload_size > (output_size - (size_t)prefix_size - 40u) / 2u)
        return false;
    static const char digits[] = "0123456789abcdef";
    size_t offset = (size_t)prefix_size;
    for (size_t i = 0; i < payload_size; ++i) {
        output[offset++] = digits[payload[i] >> 4];
        output[offset++] = digits[payload[i] & 15u];
    }
    const uint64_t digest = hash_bytes(
        UINT64_C(1469598103934665603), payload, payload_size);
    const int suffix_size = snprintf(output + offset, output_size - offset,
        "\npayload_digest=%016llx\n", (unsigned long long)digest);
    return suffix_size > 0 && (size_t)suffix_size < output_size - offset;
}

bool ball_compound_scene_static_room_3d_parse(
    const char* text, BallCompoundSceneStaticRoom3D* output,
    BallCompoundSceneStaticRoomFailure3D* failure) {
    fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_NONE);
    if (!text || !output) {
        fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_INPUT);
        return false;
    }
    char prefix[128];
    const int prefix_size = snprintf(prefix, sizeof(prefix),
        "%s\ncodec_version=%u\npayload_hex=",
        BALL_COMPOUND_SCENE_STATIC_ROOM_SCHEMA_3D,
        BALL_COMPOUND_SCENE_STATIC_ROOM_CODEC_VERSION_3D);
    const char* hex_payload = prefix_size > 0 ? text + prefix_size : text;
    const char* digest_line = prefix_size > 0 &&
        !strncmp(text, prefix, (size_t)prefix_size)
        ? strstr(hex_payload, "\npayload_digest=") : NULL;
    if (!digest_line || ((size_t)(digest_line - hex_payload) & 1u) ||
        strlen(digest_line) != strlen("\npayload_digest=") + 17u ||
        digest_line[strlen("\npayload_digest=") + 16u] != '\n') {
        fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_CODEC);
        return false;
    }
    const size_t payload_size = (size_t)(digest_line - hex_payload) / 2u;
    if (payload_size > BALL_STATIC_ROOM_PAYLOAD_CAPACITY_3D) {
        fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_CODEC);
        return false;
    }
    unsigned char payload[BALL_STATIC_ROOM_PAYLOAD_CAPACITY_3D];
    for (size_t i = 0; i < payload_size; ++i) {
        const int high = hex_digit(hex_payload[i * 2u]);
        const int low = hex_digit(hex_payload[i * 2u + 1u]);
        if (high < 0 || low < 0) {
            fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_CODEC);
            return false;
        }
        payload[i] = (unsigned char)((high << 4) | low);
    }
    uint64_t wanted_digest = 0;
    const char* digest_text = digest_line + strlen("\npayload_digest=");
    for (size_t i = 0; i < 16; ++i) {
        const int digit = hex_digit(digest_text[i]);
        if (digit < 0) {
            fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_CODEC);
            return false;
        }
        wanted_digest = (wanted_digest << 4) | (uint64_t)digit;
    }
    if (hash_bytes(UINT64_C(1469598103934665603), payload, payload_size) !=
            wanted_digest || !decode_payload(payload, payload_size, output)) {
        fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_CODEC);
        return false;
    }
    return true;
}

bool ball_compound_scene_static_room_3d_write(
    const BallCompoundSceneStaticRoom3D* room, const char* path) {
    if (!path)
        return false;
    char* text = malloc(BALL_COMPOUND_SCENE_STATIC_ROOM_TEXT_CAPACITY_3D);
    if (!text)
        return false;
    const bool formatted = ball_compound_scene_static_room_3d_format(
        room, text, BALL_COMPOUND_SCENE_STATIC_ROOM_TEXT_CAPACITY_3D);
    FILE* file = formatted ? fopen(path, "wb") : NULL;
    const size_t size = formatted ? strlen(text) : 0;
    const bool written = file && fwrite(text, 1, size, file) == size;
    const bool closed = !file || fclose(file) == 0;
    free(text);
    return formatted && written && closed;
}

bool ball_compound_scene_static_room_3d_read(
    const char* path, BallCompoundSceneStaticRoom3D* output,
    BallCompoundSceneStaticRoomFailure3D* failure) {
    fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_NONE);
    if (!path || !output) {
        fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_INPUT);
        return false;
    }
    char* text = malloc(BALL_COMPOUND_SCENE_STATIC_ROOM_TEXT_CAPACITY_3D);
    if (!text) {
        fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_IO);
        return false;
    }
    FILE* file = fopen(path, "rb");
    if (!file) {
        free(text);
        fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_IO);
        return false;
    }
    const size_t size = fread(text, 1,
        BALL_COMPOUND_SCENE_STATIC_ROOM_TEXT_CAPACITY_3D - 1u, file);
    const bool read_ok = !ferror(file) && feof(file);
    const bool closed = fclose(file) == 0;
    text[size] = '\0';
    const bool parsed = read_ok && closed &&
        ball_compound_scene_static_room_3d_parse(text, output, failure);
    free(text);
    if (!parsed && (!read_ok || !closed))
        fail(failure, BALL_COMPOUND_SCENE_STATIC_ROOM_FAILURE_3D_IO);
    return parsed;
}
