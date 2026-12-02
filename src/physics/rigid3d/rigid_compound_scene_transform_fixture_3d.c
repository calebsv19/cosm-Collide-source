#include "physics/rigid3d/rigid_compound_scene_transform_fixture_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { P43_TRANSFORM_FIXTURE_PAYLOAD_CAPACITY = 131072 };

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

static uint64_t hash_bytes(uint64_t hash, const void* data, size_t size) {
    const unsigned char* bytes = data;
    for (size_t i = 0; i < size; ++i) {
        hash ^= bytes[i];
        hash *= UINT64_C(1099511628211);
    }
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
static bool finite_quat(BallCollisionQuat3D value) {
    return isfinite(value.w) && isfinite(value.x) && isfinite(value.y) &&
        isfinite(value.z);
}
static void set_failure(BallRigidCompoundSceneTransformFixtureFailure3D* failure,
                        BallRigidCompoundSceneTransformFixtureFailure3D value) {
    if (failure)
        *failure = value;
}

void ball_rigid_compound_scene_transform_fixture_3d_init(
    BallRigidCompoundSceneTransformFixture3D* fixture) {
    if (fixture)
        memset(fixture, 0, sizeof(*fixture));
}
void ball_rigid_compound_scene_transform_fixture_3d_free(
    BallRigidCompoundSceneTransformFixture3D* fixture) {
    if (!fixture)
        return;
    free(fixture->frames);
    memset(fixture, 0, sizeof(*fixture));
}

uint64_t ball_rigid_compound_scene_transform_fixture_3d_digest(
    const BallRigidCompoundSceneTransformFixture3D* fixture) {
    if (!fixture)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_string(hash, fixture->schema);
    hash = hash_u64(hash, fixture->schema_version);
    hash = hash_string(hash, fixture->fixture_id);
    hash = hash_u64(hash, fixture->pair_request_digest);
    hash = hash_u64(hash, fixture->room_spec_digest);
    hash = hash_u64(hash, fixture->pair_room_result_digest);
    hash = hash_u64(hash, fixture->seed);
    hash = hash_u64(hash, fixture->representation_role);
    hash = hash_double(hash, fixture->fixed_dt_s);
    for (size_t i = 0; i < BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D;
         ++i) {
        const BallRigidCompoundSceneTransformFixtureSource3D* source =
            &fixture->sources[i];
        hash = hash_u64(hash, (uint64_t)source->body_id);
        hash = hash_string(hash, source->source_asset_id);
        hash = hash_string(hash, source->source_sha256);
    }
    hash = hash_u64(hash, fixture->frame_count);
    for (size_t i = 0; i < fixture->frame_count; ++i) {
        const BallRigidCompoundSceneTransformFixtureFrame3D* frame =
            &fixture->frames[i];
        hash = hash_u64(hash, frame->tick);
        for (size_t body = 0;
             body < BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D;
             ++body) {
            const BallRigidCompoundSceneTransformFixtureTransform3D* transform =
                &frame->bodies[body];
            hash = hash_u64(hash, (uint64_t)transform->body_id);
            hash = hash_vec3(hash, transform->position_m);
            hash = hash_quat(hash, transform->orientation);
        }
    }
    return hash;
}

bool ball_rigid_compound_scene_transform_fixture_3d_validate(
    const BallRigidCompoundSceneTransformFixture3D* fixture) {
    if (!fixture || strcmp(fixture->schema,
            BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_SCHEMA_3D) ||
        fixture->schema_version !=
            BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_CODEC_VERSION_3D ||
        strcmp(fixture->fixture_id,
            BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_ID_3D) ||
        !fixture->pair_request_digest || !fixture->room_spec_digest ||
        !fixture->pair_room_result_digest || !fixture->seed ||
        !isfinite(fixture->fixed_dt_s) || fixture->fixed_dt_s <= 0 ||
        fixture->representation_role < BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE ||
        fixture->representation_role > BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT ||
        !fixture->frames || fixture->frame_count < 2 ||
        fixture->frame_count > BALL_RIGID_GENERATED_SCENE_MAXIMUM_TICKS_3D + 1)
        return false;
    for (size_t i = 0; i < BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D;
         ++i) {
        const BallRigidCompoundSceneTransformFixtureSource3D* source =
            &fixture->sources[i];
        if (!source->body_id || !source->source_asset_id[0] ||
            !source->source_sha256[0] ||
            (i && source->body_id == fixture->sources[0].body_id))
            return false;
    }
    for (size_t i = 0; i < fixture->frame_count; ++i) {
        const BallRigidCompoundSceneTransformFixtureFrame3D* frame =
            &fixture->frames[i];
        if (frame->tick != i)
            return false;
        for (size_t body = 0;
             body < BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D;
             ++body) {
            const BallRigidCompoundSceneTransformFixtureTransform3D* transform =
                &frame->bodies[body];
            if (transform->body_id != fixture->sources[body].body_id ||
                !finite_vec3(transform->position_m) ||
                !finite_quat(transform->orientation))
                return false;
        }
    }
    return fixture->fixture_digest ==
        ball_rigid_compound_scene_transform_fixture_3d_digest(fixture);
}

bool ball_rigid_compound_scene_transform_fixture_3d_from_pair_room(
    const BallRigidCompoundSceneRequest3D* request,
    const BallRigidCompoundScenePairRoomSpec3D* room_spec,
    const BallRigidCompoundScenePairRoomResult3D* pair_room_result,
    BallRigidCompoundSceneTransformFixture3D* output,
    BallRigidCompoundSceneTransformFixtureFailure3D* failure) {
    set_failure(failure, BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_NONE);
    if (!request || !room_spec || !pair_room_result || !output) {
        set_failure(failure, BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_INPUT);
        return false;
    }
    if (!ball_rigid_compound_scene_request_3d_validate(request, NULL) ||
        !ball_rigid_compound_scene_pair_room_spec_3d_validate(room_spec) ||
        !ball_rigid_compound_scene_pair_room_result_3d_validate(pair_room_result)) {
        set_failure(failure, BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_PROVENANCE);
        return false;
    }
    if (!pair_room_result->accepted ||
        pair_room_result->pair_request_digest != request->request_digest ||
        pair_room_result->room_spec_digest != room_spec->spec_digest) {
        set_failure(failure, BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_RESULT);
        return false;
    }
    BallRigidCompoundSceneTransformFixture3D fixture;
    ball_rigid_compound_scene_transform_fixture_3d_init(&fixture);
    snprintf(fixture.schema, sizeof(fixture.schema), "%s",
        BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_SCHEMA_3D);
    fixture.schema_version = BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_CODEC_VERSION_3D;
    snprintf(fixture.fixture_id, sizeof(fixture.fixture_id), "%s",
        BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_ID_3D);
    fixture.pair_request_digest = request->request_digest;
    fixture.room_spec_digest = room_spec->spec_digest;
    fixture.pair_room_result_digest = pair_room_result->result_digest;
    fixture.seed = request->resolved_pair.seed;
    fixture.representation_role = request->resolved_pair.representation_role;
    fixture.fixed_dt_s = room_spec->fixed_dt_s;
    fixture.frame_count = pair_room_result->frame_count;
    fixture.frames = calloc(fixture.frame_count, sizeof(*fixture.frames));
    if (!fixture.frames) {
        set_failure(failure, BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_ALLOCATION);
        return false;
    }
    for (size_t body = 0;
         body < BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D;
         ++body) {
        const BallRigidGeneratedSceneBodyDescriptor3D* input_body =
            &request->resolved_pair.bodies[body];
        BallRigidCompoundSceneTransformFixtureSource3D* source =
            &fixture.sources[body];
        source->body_id = input_body->body_id;
        snprintf(source->source_asset_id, sizeof(source->source_asset_id), "%s",
            input_body->shape.source_asset_id);
        snprintf(source->source_sha256, sizeof(source->source_sha256), "%s",
            input_body->shape.source_sha256);
    }
    for (size_t i = 0; i < fixture.frame_count; ++i) {
        const BallRigidCompoundScenePairRoomFrame3D* input_frame =
            &pair_room_result->frames[i];
        BallRigidCompoundSceneTransformFixtureFrame3D* frame = &fixture.frames[i];
        frame->tick = input_frame->tick;
        for (size_t body = 0;
             body < BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D;
             ++body) {
            frame->bodies[body].body_id = input_frame->bodies[body].body_id;
            frame->bodies[body].position_m = input_frame->bodies[body].position_m;
            frame->bodies[body].orientation = input_frame->bodies[body].orientation;
        }
    }
    fixture.fixture_digest =
        ball_rigid_compound_scene_transform_fixture_3d_digest(&fixture);
    if (!ball_rigid_compound_scene_transform_fixture_3d_validate(&fixture)) {
        ball_rigid_compound_scene_transform_fixture_3d_free(&fixture);
        set_failure(failure, BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_RESULT);
        return false;
    }
    ball_rigid_compound_scene_transform_fixture_3d_free(output);
    *output = fixture;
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
        bytes[i] = (unsigned char)(value >> (8 * i));
    writer_put(writer, bytes, sizeof(bytes));
}
static void writer_u64(Writer3D* writer, uint64_t value) {
    unsigned char bytes[8];
    for (size_t i = 0; i < sizeof(bytes); ++i)
        bytes[i] = (unsigned char)(value >> (8 * i));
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
    writer_double(writer, value.x); writer_double(writer, value.y);
    writer_double(writer, value.z);
}
static void writer_quat(Writer3D* writer, BallCollisionQuat3D value) {
    writer_double(writer, value.w); writer_double(writer, value.x);
    writer_double(writer, value.y); writer_double(writer, value.z);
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
    unsigned char bytes[4] = {0}; uint32_t value = 0;
    reader_get(reader, bytes, sizeof(bytes));
    for (size_t i = 0; i < sizeof(bytes); ++i)
        value |= (uint32_t)bytes[i] << (8 * i);
    return value;
}
static uint64_t reader_u64(Reader3D* reader) {
    unsigned char bytes[8] = {0}; uint64_t value = 0;
    reader_get(reader, bytes, sizeof(bytes));
    for (size_t i = 0; i < sizeof(bytes); ++i)
        value |= (uint64_t)bytes[i] << (8 * i);
    return value;
}
static double reader_double(Reader3D* reader) {
    const uint64_t bits = reader_u64(reader); double value = 0;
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

static bool encode_fixture(const BallRigidCompoundSceneTransformFixture3D* fixture,
                           unsigned char* payload, size_t* payload_size) {
    Writer3D writer = {.bytes = payload, .capacity = P43_TRANSFORM_FIXTURE_PAYLOAD_CAPACITY,
        .ok = true};
    writer_string(&writer, fixture->schema); writer_u32(&writer, fixture->schema_version);
    writer_string(&writer, fixture->fixture_id);
    writer_u64(&writer, fixture->pair_request_digest);
    writer_u64(&writer, fixture->room_spec_digest);
    writer_u64(&writer, fixture->pair_room_result_digest);
    writer_u64(&writer, fixture->seed); writer_u32(&writer, fixture->representation_role);
    writer_double(&writer, fixture->fixed_dt_s);
    for (size_t i = 0; i < BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D;
         ++i) {
        writer_u32(&writer, (uint32_t)fixture->sources[i].body_id);
        writer_string(&writer, fixture->sources[i].source_asset_id);
        writer_string(&writer, fixture->sources[i].source_sha256);
    }
    writer_u32(&writer, (uint32_t)fixture->frame_count);
    for (size_t i = 0; i < fixture->frame_count; ++i) {
        writer_u64(&writer, fixture->frames[i].tick);
        for (size_t body = 0;
             body < BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D;
             ++body) {
            const BallRigidCompoundSceneTransformFixtureTransform3D* transform =
                &fixture->frames[i].bodies[body];
            writer_u32(&writer, (uint32_t)transform->body_id);
            writer_vec3(&writer, transform->position_m);
            writer_quat(&writer, transform->orientation);
        }
    }
    writer_u64(&writer, fixture->fixture_digest);
    *payload_size = writer.size;
    return writer.ok;
}
static bool decode_fixture(const unsigned char* payload, size_t payload_size,
                           BallRigidCompoundSceneTransformFixture3D* output) {
    Reader3D reader = {.bytes = payload, .size = payload_size, .ok = true};
    BallRigidCompoundSceneTransformFixture3D fixture;
    ball_rigid_compound_scene_transform_fixture_3d_init(&fixture);
    reader_string(&reader, fixture.schema, sizeof(fixture.schema));
    fixture.schema_version = reader_u32(&reader);
    reader_string(&reader, fixture.fixture_id, sizeof(fixture.fixture_id));
    fixture.pair_request_digest = reader_u64(&reader);
    fixture.room_spec_digest = reader_u64(&reader);
    fixture.pair_room_result_digest = reader_u64(&reader);
    fixture.seed = reader_u64(&reader);
    fixture.representation_role = (BallCollisionRepresentationRole3D)reader_u32(&reader);
    fixture.fixed_dt_s = reader_double(&reader);
    for (size_t i = 0; i < BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D;
         ++i) {
        fixture.sources[i].body_id = (int)reader_u32(&reader);
        reader_string(&reader, fixture.sources[i].source_asset_id,
            sizeof(fixture.sources[i].source_asset_id));
        reader_string(&reader, fixture.sources[i].source_sha256,
            sizeof(fixture.sources[i].source_sha256));
    }
    fixture.frame_count = reader_u32(&reader);
    if (fixture.frame_count > BALL_RIGID_GENERATED_SCENE_MAXIMUM_TICKS_3D + 1)
        reader.ok = false;
    if (reader.ok) {
        fixture.frames = calloc(fixture.frame_count, sizeof(*fixture.frames));
        if (!fixture.frames)
            reader.ok = false;
    }
    for (size_t i = 0; reader.ok && i < fixture.frame_count; ++i) {
        fixture.frames[i].tick = reader_u64(&reader);
        for (size_t body = 0;
             body < BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_BODY_COUNT_3D;
             ++body) {
            fixture.frames[i].bodies[body].body_id = (int)reader_u32(&reader);
            fixture.frames[i].bodies[body].position_m = reader_vec3(&reader);
            fixture.frames[i].bodies[body].orientation = reader_quat(&reader);
        }
    }
    fixture.fixture_digest = reader_u64(&reader);
    if (!reader.ok || reader.offset != reader.size ||
        !ball_rigid_compound_scene_transform_fixture_3d_validate(&fixture)) {
        ball_rigid_compound_scene_transform_fixture_3d_free(&fixture);
        return false;
    }
    *output = fixture;
    return true;
}
static uint64_t payload_digest(const unsigned char* payload, size_t payload_size) {
    return hash_bytes(UINT64_C(1469598103934665603), payload, payload_size);
}
static int hex_digit(char value) {
    if (value >= '0' && value <= '9') return value - '0';
    if (value >= 'a' && value <= 'f') return 10 + value - 'a';
    return -1;
}
static bool format_payload(const unsigned char* payload, size_t payload_size,
                           char* output, size_t output_size) {
    static const char hex[] = "0123456789abcdef";
    const int prefix = snprintf(output, output_size, "%s\ncodec_version=%u\npayload_hex=",
        BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_SCHEMA_3D,
        BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_CODEC_VERSION_3D);
    if (prefix < 0 || (size_t)prefix >= output_size)
        return false;
    size_t offset = (size_t)prefix;
    for (size_t i = 0; i < payload_size; ++i) {
        if (offset + 3 > output_size)
            return false;
        output[offset++] = hex[payload[i] >> 4];
        output[offset++] = hex[payload[i] & 15];
    }
    const int suffix = snprintf(output + offset, output_size - offset,
        "\npayload_digest=%016llx\n",
        (unsigned long long)payload_digest(payload, payload_size));
    return suffix >= 0 && (size_t)suffix < output_size - offset;
}
static bool parse_payload(const char* text, unsigned char* payload,
                          size_t payload_capacity, size_t* payload_size) {
    char prefix[128];
    const int prefix_size = snprintf(prefix, sizeof(prefix),
        "%s\ncodec_version=%u\npayload_hex=",
        BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_SCHEMA_3D,
        BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_CODEC_VERSION_3D);
    if (prefix_size < 0 || !text || strncmp(text, prefix, (size_t)prefix_size))
        return false;
    const char* hex_payload = text + prefix_size;
    const char* digest_line = strstr(hex_payload, "\npayload_digest=");
    if (!digest_line || ((size_t)(digest_line - hex_payload) & 1u) ||
        strlen(digest_line) != strlen("\npayload_digest=") + 17 ||
        digest_line[strlen("\npayload_digest=") + 16] != '\n')
        return false;
    *payload_size = (size_t)(digest_line - hex_payload) / 2;
    if (!*payload_size || *payload_size > payload_capacity)
        return false;
    uint64_t wanted_digest = 0;
    for (size_t i = 0; i < 16; ++i) {
        const int digit = hex_digit(digest_line[strlen("\npayload_digest=") + i]);
        if (digit < 0)
            return false;
        wanted_digest = (wanted_digest << 4) | (uint64_t)digit;
    }
    for (size_t i = 0; i < *payload_size; ++i) {
        const int high = hex_digit(hex_payload[2 * i]);
        const int low = hex_digit(hex_payload[2 * i + 1]);
        if (high < 0 || low < 0)
            return false;
        payload[i] = (unsigned char)((high << 4) | low);
    }
    return payload_digest(payload, *payload_size) == wanted_digest;
}

bool ball_rigid_compound_scene_transform_fixture_3d_format(
    const BallRigidCompoundSceneTransformFixture3D* fixture, char* output,
    size_t output_size) {
    unsigned char payload[P43_TRANSFORM_FIXTURE_PAYLOAD_CAPACITY];
    size_t payload_size = 0;
    return fixture && output &&
        ball_rigid_compound_scene_transform_fixture_3d_validate(fixture) &&
        encode_fixture(fixture, payload, &payload_size) &&
        format_payload(payload, payload_size, output, output_size);
}
bool ball_rigid_compound_scene_transform_fixture_3d_parse(
    const char* text, BallRigidCompoundSceneTransformFixture3D* output,
    BallRigidCompoundSceneTransformFixtureFailure3D* failure) {
    unsigned char payload[P43_TRANSFORM_FIXTURE_PAYLOAD_CAPACITY];
    size_t payload_size = 0;
    BallRigidCompoundSceneTransformFixture3D fixture;
    ball_rigid_compound_scene_transform_fixture_3d_init(&fixture);
    set_failure(failure, BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_NONE);
    if (!text || !output) {
        set_failure(failure, BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_INPUT);
        return false;
    }
    if (!parse_payload(text, payload, sizeof(payload), &payload_size) ||
        !decode_fixture(payload, payload_size, &fixture)) {
        set_failure(failure, BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_CODEC);
        return false;
    }
    char* canonical = malloc(BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_TEXT_CAPACITY_3D);
    const bool canonical_match = canonical &&
        ball_rigid_compound_scene_transform_fixture_3d_format(&fixture, canonical,
            BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_TEXT_CAPACITY_3D) &&
        !strcmp(text, canonical);
    free(canonical);
    if (!canonical_match) {
        ball_rigid_compound_scene_transform_fixture_3d_free(&fixture);
        set_failure(failure, BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_CODEC);
        return false;
    }
    ball_rigid_compound_scene_transform_fixture_3d_free(output);
    *output = fixture;
    return true;
}
bool ball_rigid_compound_scene_transform_fixture_3d_write(
    const BallRigidCompoundSceneTransformFixture3D* fixture, const char* path) {
    char* text = malloc(BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_TEXT_CAPACITY_3D);
    const bool formatted = text &&
        ball_rigid_compound_scene_transform_fixture_3d_format(fixture, text,
            BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_TEXT_CAPACITY_3D);
    FILE* file = formatted && path && path[0] ? fopen(path, "wb") : NULL;
    const bool written = file && fwrite(text, 1, strlen(text), file) == strlen(text);
    const bool closed = !file || fclose(file) == 0;
    free(text);
    return formatted && written && closed;
}
bool ball_rigid_compound_scene_transform_fixture_3d_read(
    const char* path, BallRigidCompoundSceneTransformFixture3D* output,
    BallRigidCompoundSceneTransformFixtureFailure3D* failure) {
    char* text = malloc(BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_TEXT_CAPACITY_3D);
    FILE* file = text && path && path[0] ? fopen(path, "rb") : NULL;
    if (!file) {
        free(text);
        set_failure(failure, BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_IO);
        return false;
    }
    const size_t size = fread(text, 1,
        BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_TEXT_CAPACITY_3D - 1, file);
    const bool read_ok = !ferror(file) && feof(file);
    const bool closed = fclose(file) == 0;
    text[size] = '\0';
    const bool parsed = read_ok && closed &&
        ball_rigid_compound_scene_transform_fixture_3d_parse(text, output, failure);
    free(text);
    if (!parsed && (!read_ok || !closed))
        set_failure(failure, BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_IO);
    return parsed;
}
const char* ball_rigid_compound_scene_transform_fixture_failure_3d_name(
    BallRigidCompoundSceneTransformFixtureFailure3D failure) {
    switch (failure) {
    case BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_NONE: return "none";
    case BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_INPUT: return "input";
    case BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_PROVENANCE: return "provenance";
    case BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_RESULT: return "result";
    case BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_ALLOCATION: return "allocation";
    case BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_CODEC: return "codec";
    case BALL_RIGID_COMPOUND_SCENE_TRANSFORM_FIXTURE_FAILURE_3D_IO: return "io";
    }
    return "unknown";
}
