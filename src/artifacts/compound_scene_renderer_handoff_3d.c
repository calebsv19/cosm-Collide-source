#include "artifacts/compound_scene_renderer_handoff_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { BALL_RENDERER_HANDOFF_PAYLOAD_CAPACITY_3D = 131072 };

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

static void fail(BallCompoundSceneRendererHandoffFailure3D* failure,
                 BallCompoundSceneRendererHandoffFailure3D value) {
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

static uint64_t hash_u64(uint64_t hash, uint64_t value) {
    unsigned char bytes[8];
    for (size_t i = 0; i < sizeof(bytes); ++i)
        bytes[i] = (unsigned char)(value >> (8u * i));
    return hash_bytes(hash, bytes, sizeof(bytes));
}

static uint64_t hash_double(uint64_t hash, double value) {
    uint64_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    return hash_u64(hash, bits);
}

static uint64_t hash_string(uint64_t hash, const char* value) {
    return hash_bytes(hash, value, strlen(value) + 1u);
}

static bool finite_vec3(BallCollisionVec3 value) {
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static bool finite_quat(BallCollisionQuat3D value) {
    return isfinite(value.w) && isfinite(value.x) && isfinite(value.y) &&
        isfinite(value.z);
}

static bool safe_fixture_reference(const char* value) {
    if (!value || !value[0] || value[0] == '/' || strstr(value, "..") ||
        strchr(value, '\\'))
        return false;
    for (const unsigned char* p = (const unsigned char*)value; *p; ++p) {
        if (!( (*p >= 'a' && *p <= 'z') || (*p >= 'A' && *p <= 'Z') ||
               (*p >= '0' && *p <= '9') || *p == '_' || *p == '-' ||
               *p == '.' || *p == '/'))
            return false;
    }
    return true;
}

void ball_compound_scene_renderer_handoff_3d_init(
    BallCompoundSceneRendererHandoff3D* handoff) {
    if (handoff)
        memset(handoff, 0, sizeof(*handoff));
}

void ball_compound_scene_renderer_handoff_3d_free(
    BallCompoundSceneRendererHandoff3D* handoff) {
    if (!handoff)
        return;
    free(handoff->frames);
    ball_compound_scene_renderer_handoff_3d_init(handoff);
}

uint64_t ball_compound_scene_renderer_handoff_3d_digest(
    const BallCompoundSceneRendererHandoff3D* handoff) {
    if (!handoff)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_string(hash, handoff->schema);
    hash = hash_u64(hash, handoff->schema_version);
    hash = hash_string(hash, handoff->handoff_id);
    hash = hash_string(hash, handoff->fixture_reference);
    hash = hash_u64(hash, handoff->fixture_digest);
    hash = hash_u64(hash, handoff->seed);
    hash = hash_double(hash, handoff->fixed_dt_s);
    for (size_t body = 0;
         body < BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BODY_COUNT_3D; ++body)
        hash = hash_u64(hash, handoff->bindings[body].binding_digest);
    hash = hash_u64(hash, handoff->frame_count);
    if (!handoff->frames)
        return hash;
    for (size_t i = 0; i < handoff->frame_count; ++i) {
        const BallRigidCompoundSceneTransformFixtureFrame3D* frame =
            &handoff->frames[i];
        hash = hash_u64(hash, frame->tick);
        for (size_t body = 0;
             body < BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BODY_COUNT_3D; ++body) {
            const BallRigidCompoundSceneTransformFixtureTransform3D* transform =
                &frame->bodies[body];
            hash = hash_u64(hash, (uint64_t)transform->body_id);
            hash = hash_double(hash, transform->position_m.x);
            hash = hash_double(hash, transform->position_m.y);
            hash = hash_double(hash, transform->position_m.z);
            hash = hash_double(hash, transform->orientation.w);
            hash = hash_double(hash, transform->orientation.x);
            hash = hash_double(hash, transform->orientation.y);
            hash = hash_double(hash, transform->orientation.z);
        }
    }
    return hash;
}

bool ball_compound_scene_renderer_handoff_3d_validate(
    const BallCompoundSceneRendererHandoff3D* handoff) {
    if (!handoff || strcmp(handoff->schema,
            BALL_COMPOUND_SCENE_RENDERER_HANDOFF_SCHEMA_3D) ||
        handoff->schema_version !=
            BALL_COMPOUND_SCENE_RENDERER_HANDOFF_CODEC_VERSION_3D ||
        strcmp(handoff->handoff_id,
            BALL_COMPOUND_SCENE_RENDERER_HANDOFF_ID_3D) ||
        !safe_fixture_reference(handoff->fixture_reference) ||
        !handoff->fixture_digest || !handoff->seed ||
        !isfinite(handoff->fixed_dt_s) || handoff->fixed_dt_s <= 0.0 ||
        handoff->frame_count < 2 ||
        handoff->frame_count > BALL_RIGID_GENERATED_SCENE_MAXIMUM_TICKS_3D + 1 ||
        !handoff->frames)
        return false;
    for (size_t body = 0;
         body < BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BODY_COUNT_3D; ++body) {
        const BallCompoundSceneSourceMeshBinding3D* binding =
            &handoff->bindings[body];
        if (!ball_compound_scene_source_mesh_binding_3d_validate(binding) ||
            binding->fixture_digest != handoff->fixture_digest ||
            binding->body_index != body || binding->body_id <= 0 ||
            (body && binding->body_id == handoff->bindings[0].body_id) ||
            (body && !strcmp(binding->source_asset_id,
                handoff->bindings[0].source_asset_id)))
            return false;
    }
    for (size_t i = 0; i < handoff->frame_count; ++i) {
        const BallRigidCompoundSceneTransformFixtureFrame3D* frame =
            &handoff->frames[i];
        if (frame->tick != i)
            return false;
        for (size_t body = 0;
             body < BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BODY_COUNT_3D; ++body) {
            const BallRigidCompoundSceneTransformFixtureTransform3D* transform =
                &frame->bodies[body];
            if (transform->body_id != handoff->bindings[body].body_id ||
                !finite_vec3(transform->position_m) ||
                !finite_quat(transform->orientation))
                return false;
        }
    }
    return handoff->handoff_digest ==
        ball_compound_scene_renderer_handoff_3d_digest(handoff);
}

bool ball_compound_scene_renderer_handoff_3d_replay_frame(
    const BallCompoundSceneRendererHandoff3D* handoff, uint64_t tick,
    BallRigidCompoundSceneTransformFixtureFrame3D* output) {
    if (!output || !ball_compound_scene_renderer_handoff_3d_validate(handoff) ||
        tick >= handoff->frame_count || handoff->frames[tick].tick != tick)
        return false;
    *output = handoff->frames[tick];
    return true;
}

static void writer_put(Writer3D* writer, const void* value, size_t size) {
    if (!writer || !writer->ok || !value || size > writer->capacity - writer->size) {
        if (writer)
            writer->ok = false;
        return;
    }
    memcpy(writer->bytes + writer->size, value, size);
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
    const size_t size = strlen(value);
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

static void writer_mat3(Writer3D* writer, BallCollisionMat3D value) {
    for (size_t row = 0; row < 3; ++row)
        for (size_t column = 0; column < 3; ++column)
            writer_double(writer, value.m[row][column]);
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

static BallCollisionMat3D reader_mat3(Reader3D* reader) {
    BallCollisionMat3D value = {0};
    for (size_t row = 0; row < 3; ++row)
        for (size_t column = 0; column < 3; ++column)
            value.m[row][column] = reader_double(reader);
    return value;
}

static void encode_binding(Writer3D* writer,
                           const BallCompoundSceneSourceMeshBinding3D* binding) {
    writer_string(writer, binding->schema);
    writer_u64(writer, binding->fixture_digest);
    writer_u64(writer, binding->body_index);
    writer_u32(writer, (uint32_t)binding->body_id);
    writer_string(writer, binding->source_asset_id);
    writer_string(writer, binding->source_sha256);
    writer_string(writer, binding->representation_role);
    writer_vec3(writer, binding->source_center_m);
    writer_mat3(writer, binding->principal_to_source);
    writer_u64(writer, binding->binding_digest);
}

static void decode_binding(Reader3D* reader,
                           BallCompoundSceneSourceMeshBinding3D* binding) {
    reader_string(reader, binding->schema, sizeof(binding->schema));
    binding->fixture_digest = reader_u64(reader);
    binding->body_index = (size_t)reader_u64(reader);
    binding->body_id = (int)reader_u32(reader);
    reader_string(reader, binding->source_asset_id,
        sizeof(binding->source_asset_id));
    reader_string(reader, binding->source_sha256,
        sizeof(binding->source_sha256));
    reader_string(reader, binding->representation_role,
        sizeof(binding->representation_role));
    binding->source_center_m = reader_vec3(reader);
    binding->principal_to_source = reader_mat3(reader);
    binding->binding_digest = reader_u64(reader);
}

static bool encode_payload(const BallCompoundSceneRendererHandoff3D* handoff,
                           unsigned char* payload, size_t capacity,
                           size_t* payload_size) {
    if (!ball_compound_scene_renderer_handoff_3d_validate(handoff) ||
        !payload || !payload_size)
        return false;
    Writer3D writer = {.bytes = payload, .capacity = capacity, .ok = true};
    writer_string(&writer, handoff->schema);
    writer_u32(&writer, handoff->schema_version);
    writer_string(&writer, handoff->handoff_id);
    writer_string(&writer, handoff->fixture_reference);
    writer_u64(&writer, handoff->fixture_digest);
    writer_u64(&writer, handoff->seed);
    writer_double(&writer, handoff->fixed_dt_s);
    for (size_t body = 0;
         body < BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BODY_COUNT_3D; ++body)
        encode_binding(&writer, &handoff->bindings[body]);
    writer_u32(&writer, (uint32_t)handoff->frame_count);
    for (size_t i = 0; i < handoff->frame_count; ++i) {
        writer_u64(&writer, handoff->frames[i].tick);
        for (size_t body = 0;
             body < BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BODY_COUNT_3D; ++body) {
            const BallRigidCompoundSceneTransformFixtureTransform3D* transform =
                &handoff->frames[i].bodies[body];
            writer_u32(&writer, (uint32_t)transform->body_id);
            writer_vec3(&writer, transform->position_m);
            writer_quat(&writer, transform->orientation);
        }
    }
    writer_u64(&writer, handoff->handoff_digest);
    *payload_size = writer.size;
    return writer.ok;
}

static bool decode_payload(const unsigned char* payload, size_t payload_size,
                           BallCompoundSceneRendererHandoff3D* output) {
    Reader3D reader = {.bytes = payload, .size = payload_size, .ok = true};
    BallCompoundSceneRendererHandoff3D handoff;
    ball_compound_scene_renderer_handoff_3d_init(&handoff);
    reader_string(&reader, handoff.schema, sizeof(handoff.schema));
    handoff.schema_version = reader_u32(&reader);
    reader_string(&reader, handoff.handoff_id, sizeof(handoff.handoff_id));
    reader_string(&reader, handoff.fixture_reference,
        sizeof(handoff.fixture_reference));
    handoff.fixture_digest = reader_u64(&reader);
    handoff.seed = reader_u64(&reader);
    handoff.fixed_dt_s = reader_double(&reader);
    for (size_t body = 0;
         body < BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BODY_COUNT_3D; ++body)
        decode_binding(&reader, &handoff.bindings[body]);
    handoff.frame_count = reader_u32(&reader);
    if (handoff.frame_count > BALL_RIGID_GENERATED_SCENE_MAXIMUM_TICKS_3D + 1)
        reader.ok = false;
    if (reader.ok) {
        handoff.frames = calloc(handoff.frame_count, sizeof(*handoff.frames));
        if (!handoff.frames)
            reader.ok = false;
    }
    for (size_t i = 0; reader.ok && i < handoff.frame_count; ++i) {
        handoff.frames[i].tick = reader_u64(&reader);
        for (size_t body = 0;
             body < BALL_COMPOUND_SCENE_RENDERER_HANDOFF_BODY_COUNT_3D; ++body) {
            handoff.frames[i].bodies[body].body_id = (int)reader_u32(&reader);
            handoff.frames[i].bodies[body].position_m = reader_vec3(&reader);
            handoff.frames[i].bodies[body].orientation = reader_quat(&reader);
        }
    }
    handoff.handoff_digest = reader_u64(&reader);
    if (!reader.ok || reader.offset != reader.size ||
        !ball_compound_scene_renderer_handoff_3d_validate(&handoff)) {
        ball_compound_scene_renderer_handoff_3d_free(&handoff);
        return false;
    }
    *output = handoff;
    return true;
}

static uint64_t payload_digest(const unsigned char* payload,
                               size_t payload_size) {
    return hash_bytes(UINT64_C(1469598103934665603), payload, payload_size);
}

static int hex_digit(char value) {
    if (value >= '0' && value <= '9')
        return value - '0';
    if (value >= 'a' && value <= 'f')
        return value - 'a' + 10;
    return -1;
}

bool ball_compound_scene_renderer_handoff_3d_format(
    const BallCompoundSceneRendererHandoff3D* handoff,
    char* output, size_t output_size) {
    if (!output || !output_size)
        return false;
    unsigned char payload[BALL_RENDERER_HANDOFF_PAYLOAD_CAPACITY_3D];
    size_t payload_size = 0;
    if (!encode_payload(handoff, payload, sizeof(payload), &payload_size))
        return false;
    const int prefix_size = snprintf(output, output_size,
        "%s\ncodec_version=%u\npayload_hex=",
        BALL_COMPOUND_SCENE_RENDERER_HANDOFF_SCHEMA_3D,
        BALL_COMPOUND_SCENE_RENDERER_HANDOFF_CODEC_VERSION_3D);
    if (prefix_size < 0 || (size_t)prefix_size >= output_size ||
        payload_size > (output_size - (size_t)prefix_size - 40u) / 2u)
        return false;
    static const char digits[] = "0123456789abcdef";
    size_t offset = (size_t)prefix_size;
    for (size_t i = 0; i < payload_size; ++i) {
        output[offset++] = digits[payload[i] >> 4];
        output[offset++] = digits[payload[i] & 15u];
    }
    const int suffix_size = snprintf(output + offset, output_size - offset,
        "\npayload_digest=%016llx\n",
        (unsigned long long)payload_digest(payload, payload_size));
    return suffix_size > 0 && (size_t)suffix_size < output_size - offset;
}

bool ball_compound_scene_renderer_handoff_3d_parse(
    const char* text, BallCompoundSceneRendererHandoff3D* output,
    BallCompoundSceneRendererHandoffFailure3D* failure) {
    fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_NONE);
    if (!text || !output) {
        fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_INPUT);
        return false;
    }
    char prefix[128];
    const int prefix_size = snprintf(prefix, sizeof(prefix),
        "%s\ncodec_version=%u\npayload_hex=",
        BALL_COMPOUND_SCENE_RENDERER_HANDOFF_SCHEMA_3D,
        BALL_COMPOUND_SCENE_RENDERER_HANDOFF_CODEC_VERSION_3D);
    if (prefix_size < 0 || (size_t)prefix_size >= sizeof(prefix) ||
        strncmp(text, prefix, (size_t)prefix_size)) {
        fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_CODEC);
        return false;
    }
    const char* hex_payload = text + prefix_size;
    const char* digest_line = strstr(hex_payload, "\npayload_digest=");
    if (!digest_line || ((size_t)(digest_line - hex_payload) & 1u) ||
        strlen(digest_line) != strlen("\npayload_digest=") + 17u ||
        digest_line[strlen("\npayload_digest=") + 16u] != '\n') {
        fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_CODEC);
        return false;
    }
    const size_t payload_size = (size_t)(digest_line - hex_payload) / 2u;
    if (payload_size > BALL_RENDERER_HANDOFF_PAYLOAD_CAPACITY_3D) {
        fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_CODEC);
        return false;
    }
    unsigned char payload[BALL_RENDERER_HANDOFF_PAYLOAD_CAPACITY_3D];
    for (size_t i = 0; i < payload_size; ++i) {
        const int high = hex_digit(hex_payload[i * 2u]);
        const int low = hex_digit(hex_payload[i * 2u + 1u]);
        if (high < 0 || low < 0) {
            fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_CODEC);
            return false;
        }
        payload[i] = (unsigned char)((high << 4) | low);
    }
    uint64_t wanted_digest = 0;
    const char* digest_text = digest_line + strlen("\npayload_digest=");
    for (size_t i = 0; i < 16; ++i) {
        const int digit = hex_digit(digest_text[i]);
        if (digit < 0) {
            fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_CODEC);
            return false;
        }
        wanted_digest = (wanted_digest << 4) | (uint64_t)digit;
    }
    if (payload_digest(payload, payload_size) != wanted_digest ||
        !decode_payload(payload, payload_size, output)) {
        fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_CODEC);
        return false;
    }
    return true;
}

bool ball_compound_scene_renderer_handoff_3d_write(
    const BallCompoundSceneRendererHandoff3D* handoff, const char* path) {
    if (!path)
        return false;
    char* text = malloc(BALL_COMPOUND_SCENE_RENDERER_HANDOFF_TEXT_CAPACITY_3D);
    if (!text)
        return false;
    const bool formatted = ball_compound_scene_renderer_handoff_3d_format(
        handoff, text, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_TEXT_CAPACITY_3D);
    FILE* file = formatted ? fopen(path, "wb") : NULL;
    const size_t size = formatted ? strlen(text) : 0;
    const bool written = file && fwrite(text, 1, size, file) == size;
    const bool closed = !file || fclose(file) == 0;
    free(text);
    return formatted && written && closed;
}

bool ball_compound_scene_renderer_handoff_3d_read(
    const char* path, BallCompoundSceneRendererHandoff3D* output,
    BallCompoundSceneRendererHandoffFailure3D* failure) {
    fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_NONE);
    if (!path || !output) {
        fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_INPUT);
        return false;
    }
    char* text = malloc(BALL_COMPOUND_SCENE_RENDERER_HANDOFF_TEXT_CAPACITY_3D);
    if (!text) {
        fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_ALLOCATION);
        return false;
    }
    FILE* file = fopen(path, "rb");
    if (!file) {
        free(text);
        fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_IO);
        return false;
    }
    const size_t size = fread(text, 1,
        BALL_COMPOUND_SCENE_RENDERER_HANDOFF_TEXT_CAPACITY_3D - 1u, file);
    const bool read_ok = !ferror(file) && feof(file);
    const bool closed = fclose(file) == 0;
    text[size] = '\0';
    const bool parsed = read_ok && closed &&
        ball_compound_scene_renderer_handoff_3d_parse(text, output, failure);
    free(text);
    if (!parsed && (!read_ok || !closed))
        fail(failure, BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_IO);
    return parsed;
}

const char* ball_compound_scene_renderer_handoff_failure_3d_name(
    BallCompoundSceneRendererHandoffFailure3D failure) {
    switch (failure) {
        case BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_NONE:
            return "none";
        case BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_INPUT:
            return "input";
        case BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_PROVENANCE:
            return "provenance";
        case BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_ALLOCATION:
            return "allocation";
        case BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_CODEC:
            return "codec";
        case BALL_COMPOUND_SCENE_RENDERER_HANDOFF_FAILURE_3D_IO:
            return "io";
    }
    return "unknown";
}
