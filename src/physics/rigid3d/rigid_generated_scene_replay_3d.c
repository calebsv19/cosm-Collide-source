#include "physics/rigid3d/rigid_generated_scene_replay_3d.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { P41_S4_PAYLOAD_CAPACITY = 8192 };

typedef struct PayloadWriter {
    unsigned char* bytes;
    size_t capacity;
    size_t count;
    bool ok;
} PayloadWriter;

typedef struct PayloadReader {
    const unsigned char* bytes;
    size_t count;
    size_t offset;
    bool ok;
} PayloadReader;

static void put_bytes(PayloadWriter* writer, const void* bytes, size_t count) {
    if (!writer || !writer->ok || !bytes ||
        count > writer->capacity - writer->count) {
        if (writer)
            writer->ok = false;
        return;
    }
    memcpy(writer->bytes + writer->count, bytes, count);
    writer->count += count;
}

static void put_u8(PayloadWriter* writer, uint8_t value) {
    put_bytes(writer, &value, sizeof(value));
}

static void put_u32(PayloadWriter* writer, uint32_t value) {
    unsigned char bytes[4];
    for (size_t i = 0; i < sizeof(bytes); ++i)
        bytes[i] = (unsigned char)(value >> (i * 8));
    put_bytes(writer, bytes, sizeof(bytes));
}

static void put_u64(PayloadWriter* writer, uint64_t value) {
    unsigned char bytes[8];
    for (size_t i = 0; i < sizeof(bytes); ++i)
        bytes[i] = (unsigned char)(value >> (i * 8));
    put_bytes(writer, bytes, sizeof(bytes));
}

static void put_double(PayloadWriter* writer, double value) {
    uint64_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    put_u64(writer, bits);
}

static void put_string(PayloadWriter* writer, const char* value) {
    const size_t length = value ? strlen(value) : 0;
    if (length > UINT32_MAX) {
        writer->ok = false;
        return;
    }
    put_u32(writer, (uint32_t)length);
    if (length)
        put_bytes(writer, value, length);
}

static void put_vec3(PayloadWriter* writer, BallCollisionVec3 value) {
    put_double(writer, value.x);
    put_double(writer, value.y);
    put_double(writer, value.z);
}

static void put_quat(PayloadWriter* writer, BallCollisionQuat3D value) {
    put_double(writer, value.w);
    put_double(writer, value.x);
    put_double(writer, value.y);
    put_double(writer, value.z);
}

static void put_shape(
    PayloadWriter* writer, const BallRigidGeneratedSceneShape3D* shape) {
    put_u32(writer, (uint32_t)shape->fixture_id);
    put_u32(writer, (uint32_t)shape->representation_role);
    put_string(writer, shape->calibration_id);
    put_string(writer, shape->source_asset_id);
    put_string(writer, shape->manifest_sha256);
    put_string(writer, shape->source_sha256);
    put_u64(writer, shape->geometry_hash);
    put_u64(writer, shape->body_hash);
    put_double(writer, shape->bounding_radius_m);
}

static void put_descriptor(
    PayloadWriter* writer,
    const BallRigidGeneratedSceneDescriptor3D* descriptor) {
    put_string(writer, descriptor->schema);
    put_string(writer, descriptor->generator_id);
    put_string(writer, descriptor->prng_id);
    put_u32(writer, descriptor->generator_version);
    put_u64(writer, descriptor->seed);
    put_u64(writer, descriptor->generator_final_state);
    put_u64(writer, descriptor->descriptor_digest);
    put_u32(writer, (uint32_t)descriptor->representation_role);
    put_u32(writer, descriptor->attempts_used);
    put_u32(writer, descriptor->maximum_attempts);
    put_double(writer, descriptor->fixed_dt_s);
    put_u32(writer, descriptor->maximum_ticks);
    put_u32(writer, descriptor->separation_hold_ticks);
    put_u32(writer, descriptor->episode_capacity);
    put_double(writer, descriptor->initial_gap_m);
    put_double(writer, descriptor->initial_closing_speed_mps);
    for (size_t i = 0;
         i < BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D; ++i) {
        const BallRigidGeneratedSceneBodyDescriptor3D* body =
            &descriptor->bodies[i];
        put_u32(writer, (uint32_t)body->body_id);
        put_shape(writer, &body->shape);
        put_vec3(writer, body->position_m);
        put_quat(writer, body->orientation);
        put_vec3(writer, body->linear_velocity_mps);
        put_vec3(writer, body->angular_velocity_radps);
        put_double(writer, body->mass_kg);
        put_double(writer, body->restitution);
        put_double(writer, body->friction);
    }
}

static void put_evidence(
    PayloadWriter* writer,
    const BallRigidGeneratedSceneExecutionEvidence3D* evidence) {
    put_u32(writer, evidence->ticks_executed);
    put_u32(writer, evidence->terminal_separation_frames);
    put_u64(writer, (uint64_t)evidence->maximum_retained_contacts);
    put_u8(writer, evidence->capacity_pressure);
    put_u8(writer, evidence->finite_state);
    put_u8(writer, evidence->exact_initial_separation);
    put_u8(writer, evidence->response_velocity_change);
    put_u8(writer, evidence->response_angular_change);
    put_u8(writer, evidence->provenance_complete);
    put_double(writer, evidence->maximum_penetration_m);
    put_double(writer, evidence->maximum_position_correction_m);
    put_double(writer, evidence->maximum_normal_impulse_kg_mps);
    put_double(writer, evidence->initial_kinetic_energy_j);
    put_double(writer, evidence->maximum_kinetic_energy_j);
    put_double(writer, evidence->final_kinetic_energy_j);
    put_double(writer, evidence->maximum_momentum_error_kg_mps);
    put_double(writer, evidence->maximum_linear_velocity_change_mps);
    put_double(writer, evidence->maximum_angular_velocity_change_radps);
    for (size_t i = 0;
         i < BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D; ++i)
        put_u64(writer, evidence->body_child_masks[i]);
}

static void put_episodes(
    PayloadWriter* writer,
    const BallRigidCollisionContactEpisodeSummary3D* summary) {
    put_u32(writer, (uint32_t)summary->episode_count);
    put_u32(writer, summary->total_contact_frames);
    put_u32(writer, summary->minimum_inter_episode_gap_frames);
    put_u32(writer, summary->terminal_separation_frames);
    put_u8(writer, summary->capacity_pressure);
    for (size_t i = 0; i < summary->episode_count; ++i) {
        const BallRigidCollisionContactEpisode3D* episode =
            &summary->episodes[i];
        put_u64(writer, episode->begin_tick);
        put_u64(writer, episode->last_active_tick);
        put_u64(writer, episode->first_separated_tick);
        put_u32(writer, episode->active_frames);
        put_u32(writer, episode->response_frames);
        put_double(writer, episode->maximum_penetration_m);
        put_double(writer, episode->maximum_normal_impulse_kg_mps);
        put_double(writer, episode->maximum_position_correction_m);
        put_u64(writer, episode->target_children_mask);
    }
}

static bool encode_report(
    const BallRigidGeneratedSceneFailureReport3D* report,
    unsigned char* payload,
    size_t capacity,
    size_t* payload_size) {
    if (!report || !payload || !payload_size)
        return false;
    PayloadWriter writer = {
        .bytes = payload, .capacity = capacity, .count = 0, .ok = true
    };
    put_u32(&writer, report->report_version);
    put_u32(&writer, (uint32_t)report->failure_class);
    put_u32(&writer, (uint32_t)report->worst_metric);
    put_double(&writer, report->worst_metric_value);
    put_u32(&writer, (uint32_t)report->expected_behavior);
    put_u32(&writer, (uint32_t)report->generation_failure);
    put_descriptor(&writer, &report->descriptor);
    put_u64(&writer, report->execution_digest);
    put_u32(&writer, (uint32_t)report->actual_behavior);
    put_u32(&writer, (uint32_t)report->execution_failure);
    put_u8(&writer, report->accepted);
    put_evidence(&writer, &report->evidence);
    put_episodes(&writer, &report->episodes);
    if (!writer.ok)
        return false;
    *payload_size = writer.count;
    return true;
}

static uint64_t payload_digest(const unsigned char* payload, size_t count) {
    uint64_t hash = UINT64_C(1469598103934665603);
    for (size_t i = 0; i < count; ++i) {
        hash ^= payload[i];
        hash *= UINT64_C(1099511628211);
    }
    return hash;
}

static void read_bytes(PayloadReader* reader, void* output, size_t count) {
    if (!reader || !reader->ok || !output ||
        count > reader->count - reader->offset) {
        if (reader)
            reader->ok = false;
        return;
    }
    memcpy(output, reader->bytes + reader->offset, count);
    reader->offset += count;
}

static uint8_t read_u8(PayloadReader* reader) {
    uint8_t value = 0;
    read_bytes(reader, &value, sizeof(value));
    return value;
}

static uint32_t read_u32(PayloadReader* reader) {
    unsigned char bytes[4] = {0};
    read_bytes(reader, bytes, sizeof(bytes));
    uint32_t value = 0;
    for (size_t i = 0; i < sizeof(bytes); ++i)
        value |= (uint32_t)bytes[i] << (i * 8);
    return value;
}

static uint64_t read_u64(PayloadReader* reader) {
    unsigned char bytes[8] = {0};
    read_bytes(reader, bytes, sizeof(bytes));
    uint64_t value = 0;
    for (size_t i = 0; i < sizeof(bytes); ++i)
        value |= (uint64_t)bytes[i] << (i * 8);
    return value;
}

static double read_double(PayloadReader* reader) {
    const uint64_t bits = read_u64(reader);
    double value = 0.0;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void read_string(
    PayloadReader* reader, char* output, size_t output_size) {
    const uint32_t length = read_u32(reader);
    if (!reader->ok || !output || output_size == 0 ||
        length >= output_size || length > reader->count - reader->offset) {
        reader->ok = false;
        return;
    }
    read_bytes(reader, output, length);
    output[length] = '\0';
}

static BallCollisionVec3 read_vec3(PayloadReader* reader) {
    return (BallCollisionVec3){
        read_double(reader), read_double(reader), read_double(reader)
    };
}

static BallCollisionQuat3D read_quat(PayloadReader* reader) {
    return (BallCollisionQuat3D){
        read_double(reader), read_double(reader),
        read_double(reader), read_double(reader)
    };
}

static void read_shape(
    PayloadReader* reader, BallRigidGeneratedSceneShape3D* shape) {
    shape->fixture_id =
        (BallCollisionRepresentationFixtureId3D)read_u32(reader);
    shape->representation_role =
        (BallCollisionRepresentationRole3D)read_u32(reader);
    read_string(reader, shape->calibration_id,
                sizeof(shape->calibration_id));
    read_string(reader, shape->source_asset_id,
                sizeof(shape->source_asset_id));
    read_string(reader, shape->manifest_sha256,
                sizeof(shape->manifest_sha256));
    read_string(reader, shape->source_sha256,
                sizeof(shape->source_sha256));
    shape->geometry_hash = read_u64(reader);
    shape->body_hash = read_u64(reader);
    shape->bounding_radius_m = read_double(reader);
}

static void read_descriptor(
    PayloadReader* reader, BallRigidGeneratedSceneDescriptor3D* descriptor) {
    read_string(reader, descriptor->schema, sizeof(descriptor->schema));
    read_string(reader, descriptor->generator_id,
                sizeof(descriptor->generator_id));
    read_string(reader, descriptor->prng_id, sizeof(descriptor->prng_id));
    descriptor->generator_version = read_u32(reader);
    descriptor->seed = read_u64(reader);
    descriptor->generator_final_state = read_u64(reader);
    descriptor->descriptor_digest = read_u64(reader);
    descriptor->representation_role =
        (BallCollisionRepresentationRole3D)read_u32(reader);
    descriptor->attempts_used = read_u32(reader);
    descriptor->maximum_attempts = read_u32(reader);
    descriptor->fixed_dt_s = read_double(reader);
    descriptor->maximum_ticks = read_u32(reader);
    descriptor->separation_hold_ticks = read_u32(reader);
    descriptor->episode_capacity = read_u32(reader);
    descriptor->initial_gap_m = read_double(reader);
    descriptor->initial_closing_speed_mps = read_double(reader);
    for (size_t i = 0;
         i < BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D; ++i) {
        BallRigidGeneratedSceneBodyDescriptor3D* body =
            &descriptor->bodies[i];
        body->body_id = (int)read_u32(reader);
        read_shape(reader, &body->shape);
        body->position_m = read_vec3(reader);
        body->orientation = read_quat(reader);
        body->linear_velocity_mps = read_vec3(reader);
        body->angular_velocity_radps = read_vec3(reader);
        body->mass_kg = read_double(reader);
        body->restitution = read_double(reader);
        body->friction = read_double(reader);
    }
}

static void read_evidence(
    PayloadReader* reader,
    BallRigidGeneratedSceneExecutionEvidence3D* evidence) {
    evidence->ticks_executed = read_u32(reader);
    evidence->terminal_separation_frames = read_u32(reader);
    evidence->maximum_retained_contacts = (size_t)read_u64(reader);
    evidence->capacity_pressure = read_u8(reader) != 0;
    evidence->finite_state = read_u8(reader) != 0;
    evidence->exact_initial_separation = read_u8(reader) != 0;
    evidence->response_velocity_change = read_u8(reader) != 0;
    evidence->response_angular_change = read_u8(reader) != 0;
    evidence->provenance_complete = read_u8(reader) != 0;
    evidence->maximum_penetration_m = read_double(reader);
    evidence->maximum_position_correction_m = read_double(reader);
    evidence->maximum_normal_impulse_kg_mps = read_double(reader);
    evidence->initial_kinetic_energy_j = read_double(reader);
    evidence->maximum_kinetic_energy_j = read_double(reader);
    evidence->final_kinetic_energy_j = read_double(reader);
    evidence->maximum_momentum_error_kg_mps = read_double(reader);
    evidence->maximum_linear_velocity_change_mps = read_double(reader);
    evidence->maximum_angular_velocity_change_radps = read_double(reader);
    for (size_t i = 0;
         i < BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D; ++i)
        evidence->body_child_masks[i] = read_u64(reader);
}

static void read_episodes(
    PayloadReader* reader,
    BallRigidCollisionContactEpisodeSummary3D* summary) {
    summary->episode_count = (size_t)read_u32(reader);
    summary->total_contact_frames = read_u32(reader);
    summary->minimum_inter_episode_gap_frames = read_u32(reader);
    summary->terminal_separation_frames = read_u32(reader);
    summary->capacity_pressure = read_u8(reader) != 0;
    if (summary->episode_count > BALL_RIGID_COLLISION_CONTACT_EPISODE_MAX_3D) {
        reader->ok = false;
        return;
    }
    for (size_t i = 0; i < summary->episode_count; ++i) {
        BallRigidCollisionContactEpisode3D* episode = &summary->episodes[i];
        episode->begin_tick = read_u64(reader);
        episode->last_active_tick = read_u64(reader);
        episode->first_separated_tick = read_u64(reader);
        episode->active_frames = read_u32(reader);
        episode->response_frames = read_u32(reader);
        episode->maximum_penetration_m = read_double(reader);
        episode->maximum_normal_impulse_kg_mps = read_double(reader);
        episode->maximum_position_correction_m = read_double(reader);
        episode->target_children_mask = read_u64(reader);
    }
}

static bool decode_report(
    const unsigned char* payload,
    size_t payload_size,
    uint64_t digest,
    BallRigidGeneratedSceneFailureReport3D* output) {
    if (!payload || !output)
        return false;
    BallRigidGeneratedSceneFailureReport3D report;
    memset(&report, 0, sizeof(report));
    snprintf(report.schema, sizeof(report.schema), "%s",
             BALL_RIGID_GENERATED_SCENE_FAILURE_REPORT_SCHEMA_3D);
    report.report_digest = digest;
    PayloadReader reader = {
        .bytes = payload, .count = payload_size, .offset = 0, .ok = true
    };
    report.report_version = read_u32(&reader);
    report.failure_class =
        (BallRigidGeneratedSceneReportFailureClass3D)read_u32(&reader);
    report.worst_metric =
        (BallRigidGeneratedSceneReportMetric3D)read_u32(&reader);
    report.worst_metric_value = read_double(&reader);
    report.expected_behavior =
        (BallRigidGeneratedSceneBehaviorClass3D)read_u32(&reader);
    report.generation_failure =
        (BallRigidGeneratedSceneFailure3D)read_u32(&reader);
    read_descriptor(&reader, &report.descriptor);
    report.execution_digest = read_u64(&reader);
    report.actual_behavior =
        (BallRigidGeneratedSceneBehaviorClass3D)read_u32(&reader);
    report.execution_failure =
        (BallRigidGeneratedSceneExecutionFailure3D)read_u32(&reader);
    report.accepted = read_u8(&reader) != 0;
    read_evidence(&reader, &report.evidence);
    read_episodes(&reader, &report.episodes);
    if (!reader.ok || reader.offset != reader.count)
        return false;
    *output = report;
    return true;
}

const char* ball_rigid_generated_scene_report_failure_class_3d_name(
    BallRigidGeneratedSceneReportFailureClass3D failure_class) {
    static const char* names[] = {
        "execution", "behavior_expectation", "exact_repeat",
        "registration_invariance", "acceptance"
    };
    return (unsigned)failure_class < sizeof(names) / sizeof(names[0])
        ? names[failure_class] : NULL;
}

const char* ball_rigid_generated_scene_report_metric_3d_name(
    BallRigidGeneratedSceneReportMetric3D metric) {
    static const char* names[] = {
        "none", "episode_count", "penetration_m", "position_correction_m",
        "energy_gain_ratio", "momentum_error_kg_mps", "capacity_pressure"
    };
    return (unsigned)metric < sizeof(names) / sizeof(names[0])
        ? names[metric] : NULL;
}

static bool report_semantics_valid(
    const BallRigidGeneratedSceneFailureReport3D* report) {
    if ((unsigned)report->failure_class >
            BALL_RIGID_GENERATED_SCENE_REPORT_FAILURE_3D_ACCEPTANCE ||
        (unsigned)report->worst_metric >
            BALL_RIGID_GENERATED_SCENE_REPORT_METRIC_3D_CAPACITY_PRESSURE ||
        (unsigned)report->expected_behavior >
            BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_PHYSICAL_INVARIANT_FAILURE ||
        (unsigned)report->actual_behavior >
            BALL_RIGID_GENERATED_SCENE_BEHAVIOR_3D_PHYSICAL_INVARIANT_FAILURE ||
        (unsigned)report->execution_failure >
            BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_PHYSICAL_INVARIANT ||
        !isfinite(report->worst_metric_value) ||
        report->generation_failure !=
            BALL_RIGID_GENERATED_SCENE_FAILURE_3D_NONE ||
        report->episodes.episode_count >
            BALL_RIGID_COLLISION_CONTACT_EPISODE_MAX_3D ||
        report->episodes.episode_count > report->descriptor.episode_capacity)
        return false;
    if (report->failure_class ==
            BALL_RIGID_GENERATED_SCENE_REPORT_FAILURE_3D_BEHAVIOR_EXPECTATION)
        return report->actual_behavior != report->expected_behavior &&
            report->execution_digest != 0;
    if (report->failure_class ==
            BALL_RIGID_GENERATED_SCENE_REPORT_FAILURE_3D_EXECUTION)
        return !report->accepted ||
            report->execution_failure !=
                BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_NONE;
    if (report->failure_class ==
            BALL_RIGID_GENERATED_SCENE_REPORT_FAILURE_3D_ACCEPTANCE)
        return !report->accepted;
    return report->execution_digest != 0;
}

bool ball_rigid_generated_scene_failure_report_3d_validate(
    const BallRigidGeneratedSceneFailureReport3D* report) {
    if (!report ||
        strcmp(report->schema,
               BALL_RIGID_GENERATED_SCENE_FAILURE_REPORT_SCHEMA_3D) != 0 ||
        report->report_version !=
            BALL_RIGID_GENERATED_SCENE_FAILURE_REPORT_VERSION_3D ||
        !ball_rigid_generated_scene_descriptor_3d_validate(
            &report->descriptor) ||
        !report_semantics_valid(report))
        return false;
    unsigned char payload[P41_S4_PAYLOAD_CAPACITY];
    size_t payload_size = 0;
    return encode_report(report, payload, sizeof(payload), &payload_size) &&
        report->report_digest != 0 &&
        report->report_digest == payload_digest(payload, payload_size);
}

bool ball_rigid_generated_scene_failure_report_3d_capture(
    const BallRigidGeneratedSceneDescriptor3D* descriptor,
    const BallRigidGeneratedSceneExecutionResult3D* execution,
    BallRigidGeneratedSceneReportFailureClass3D failure_class,
    BallRigidGeneratedSceneBehaviorClass3D expected_behavior,
    BallRigidGeneratedSceneReportMetric3D worst_metric,
    double worst_metric_value,
    BallRigidGeneratedSceneFailureReport3D* output) {
    if (!descriptor || !execution || !output ||
        !ball_rigid_generated_scene_descriptor_3d_validate(descriptor) ||
        execution->descriptor_digest != descriptor->descriptor_digest)
        return false;
    BallRigidGeneratedSceneFailureReport3D report;
    memset(&report, 0, sizeof(report));
    snprintf(report.schema, sizeof(report.schema), "%s",
             BALL_RIGID_GENERATED_SCENE_FAILURE_REPORT_SCHEMA_3D);
    report.report_version =
        BALL_RIGID_GENERATED_SCENE_FAILURE_REPORT_VERSION_3D;
    report.failure_class = failure_class;
    report.worst_metric = worst_metric;
    report.worst_metric_value = worst_metric_value;
    report.expected_behavior = expected_behavior;
    report.generation_failure =
        BALL_RIGID_GENERATED_SCENE_FAILURE_3D_NONE;
    report.descriptor = *descriptor;
    report.execution_digest = execution->execution_digest;
    report.actual_behavior = execution->behavior;
    report.execution_failure = execution->failure;
    report.accepted = execution->accepted;
    report.evidence = execution->evidence;
    report.episodes = execution->episodes;
    unsigned char payload[P41_S4_PAYLOAD_CAPACITY];
    size_t payload_size = 0;
    if (!report_semantics_valid(&report) ||
        !encode_report(&report, payload, sizeof(payload), &payload_size))
        return false;
    report.report_digest = payload_digest(payload, payload_size);
    if (!ball_rigid_generated_scene_failure_report_3d_validate(&report))
        return false;
    *output = report;
    return true;
}

static bool append_text(
    char* output, size_t output_size, size_t* offset,
    const char* format, ...) {
    if (!output || !offset || !format || *offset >= output_size)
        return false;
    va_list args;
    va_start(args, format);
    const int written = vsnprintf(
        output + *offset, output_size - *offset, format, args);
    va_end(args);
    if (written < 0 || (size_t)written >= output_size - *offset)
        return false;
    *offset += (size_t)written;
    return true;
}

bool ball_rigid_generated_scene_failure_report_3d_format(
    const BallRigidGeneratedSceneFailureReport3D* report,
    char* output,
    size_t output_size) {
    if (!ball_rigid_generated_scene_failure_report_3d_validate(report) ||
        !output || output_size == 0)
        return false;
    unsigned char payload[P41_S4_PAYLOAD_CAPACITY];
    size_t payload_size = 0;
    if (!encode_report(report, payload, sizeof(payload), &payload_size))
        return false;
    const char* role = ball_rigid_generated_scene_role_3d_name(
        report->descriptor.representation_role);
    const char* failure_class =
        ball_rigid_generated_scene_report_failure_class_3d_name(
            report->failure_class);
    const char* metric = ball_rigid_generated_scene_report_metric_3d_name(
        report->worst_metric);
    size_t offset = 0;
    output[0] = '\0';
    if (!append_text(output, output_size, &offset,
            "%s\nreport_version=%u\nreport_digest=%016llx\n"
            "failure_class=%s\nseed=%016llx\n"
            "generator_id=%s\ngenerator_version=%u\n"
            "descriptor_digest=%016llx\nrepresentation_role=%s\n"
            "manifest_sha256=%s\nsource_a_sha256=%s\nsource_b_sha256=%s\n"
            "actual_behavior=%s\nexpected_behavior=%s\n"
            "generation_failure=%s\nexecution_failure=%s\naccepted=%u\n"
            "worst_metric=%s\nworst_metric_value=%a\n"
            "execution_digest=%016llx\n"
            "ticks=%u\ncontact_frames=%u\nepisode_count=%zu\n"
            "terminal_separation_frames=%u\n"
            "maximum_penetration_m=%a\n"
            "maximum_position_correction_m=%a\n"
            "maximum_energy_j=%a\nmomentum_error_kg_mps=%a\n",
            report->schema, report->report_version,
            (unsigned long long)report->report_digest,
            failure_class,
            (unsigned long long)report->descriptor.seed,
            report->descriptor.generator_id,
            report->descriptor.generator_version,
            (unsigned long long)report->descriptor.descriptor_digest,
            role,
            report->descriptor.bodies[0].shape.manifest_sha256,
            report->descriptor.bodies[0].shape.source_sha256,
            report->descriptor.bodies[1].shape.source_sha256,
            ball_rigid_generated_scene_behavior_class_3d_name(
                report->actual_behavior),
            ball_rigid_generated_scene_behavior_class_3d_name(
                report->expected_behavior),
            ball_rigid_generated_scene_failure_3d_name(
                report->generation_failure),
            ball_rigid_generated_scene_execution_failure_3d_name(
                report->execution_failure),
            report->accepted ? 1u : 0u, metric, report->worst_metric_value,
            (unsigned long long)report->execution_digest,
            report->evidence.ticks_executed,
            report->episodes.total_contact_frames,
            report->episodes.episode_count,
            report->episodes.terminal_separation_frames,
            report->evidence.maximum_penetration_m,
            report->evidence.maximum_position_correction_m,
            report->evidence.maximum_kinetic_energy_j,
            report->evidence.maximum_momentum_error_kg_mps))
        return false;
    for (size_t i = 0; i < BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D; ++i) {
        const BallRigidGeneratedSceneBodyDescriptor3D* body =
            &report->descriptor.bodies[i];
        if (!append_text(output, output_size, &offset,
                "body[%zu]=id:%d fixture:%d geometry:%016llx body:%016llx "
                "position:(%a,%a,%a) orientation:(%a,%a,%a,%a) "
                "velocity:(%a,%a,%a) angular:(%a,%a,%a) "
                "mass:%a restitution:%a friction:%a\n",
                i, body->body_id, (int)body->shape.fixture_id,
                (unsigned long long)body->shape.geometry_hash,
                (unsigned long long)body->shape.body_hash,
                body->position_m.x, body->position_m.y, body->position_m.z,
                body->orientation.w, body->orientation.x,
                body->orientation.y, body->orientation.z,
                body->linear_velocity_mps.x, body->linear_velocity_mps.y,
                body->linear_velocity_mps.z,
                body->angular_velocity_radps.x,
                body->angular_velocity_radps.y,
                body->angular_velocity_radps.z,
                body->mass_kg, body->restitution, body->friction))
            return false;
    }
    for (size_t i = 0; i < report->episodes.episode_count; ++i) {
        const BallRigidCollisionContactEpisode3D* episode =
            &report->episodes.episodes[i];
        if (!append_text(output, output_size, &offset,
                "episode[%zu]=begin:%llu last:%llu separated:%llu "
                "active:%u response:%u penetration:%a impulse:%a "
                "correction:%a children:%016llx\n",
                i, (unsigned long long)episode->begin_tick,
                (unsigned long long)episode->last_active_tick,
                (unsigned long long)episode->first_separated_tick,
                episode->active_frames, episode->response_frames,
                episode->maximum_penetration_m,
                episode->maximum_normal_impulse_kg_mps,
                episode->maximum_position_correction_m,
                (unsigned long long)episode->target_children_mask))
            return false;
    }
    if (!append_text(output, output_size, &offset, "payload_hex="))
        return false;
    static const char hex[] = "0123456789abcdef";
    for (size_t i = 0; i < payload_size; ++i) {
        if (offset + 2 >= output_size)
            return false;
        output[offset++] = hex[payload[i] >> 4];
        output[offset++] = hex[payload[i] & 15];
    }
    if (offset + 2 > output_size)
        return false;
    output[offset++] = '\n';
    output[offset] = '\0';
    return true;
}

static int hex_digit(char value) {
    if (value >= '0' && value <= '9')
        return value - '0';
    if (value >= 'a' && value <= 'f')
        return 10 + value - 'a';
    return -1;
}

bool ball_rigid_generated_scene_failure_report_3d_parse(
    const char* text,
    BallRigidGeneratedSceneFailureReport3D* output) {
    if (!text || !output ||
        strncmp(text, BALL_RIGID_GENERATED_SCENE_FAILURE_REPORT_SCHEMA_3D,
                strlen(BALL_RIGID_GENERATED_SCENE_FAILURE_REPORT_SCHEMA_3D)))
        return false;
    const char* marker = strstr(text, "\npayload_hex=");
    if (!marker)
        return false;
    const char* hex = marker + strlen("\npayload_hex=");
    const char* end = strchr(hex, '\n');
    if (!end || end[1] != '\0' || ((size_t)(end - hex) & 1u))
        return false;
    const size_t payload_size = (size_t)(end - hex) / 2;
    if (payload_size == 0 || payload_size > P41_S4_PAYLOAD_CAPACITY)
        return false;
    unsigned char payload[P41_S4_PAYLOAD_CAPACITY];
    for (size_t i = 0; i < payload_size; ++i) {
        const int high = hex_digit(hex[i * 2]);
        const int low = hex_digit(hex[i * 2 + 1]);
        if (high < 0 || low < 0)
            return false;
        payload[i] = (unsigned char)((high << 4) | low);
    }
    const uint64_t digest = payload_digest(payload, payload_size);
    BallRigidGeneratedSceneFailureReport3D report;
    if (!decode_report(payload, payload_size, digest, &report) ||
        !ball_rigid_generated_scene_failure_report_3d_validate(&report))
        return false;
    char canonical[
        BALL_RIGID_GENERATED_SCENE_FAILURE_REPORT_TEXT_CAPACITY_3D];
    if (!ball_rigid_generated_scene_failure_report_3d_format(
            &report, canonical, sizeof(canonical)) ||
        strcmp(text, canonical) != 0)
        return false;
    *output = report;
    return true;
}

bool ball_rigid_generated_scene_failure_report_3d_write(
    const BallRigidGeneratedSceneFailureReport3D* report,
    const char* path) {
    if (!path || !path[0])
        return false;
    char text[BALL_RIGID_GENERATED_SCENE_FAILURE_REPORT_TEXT_CAPACITY_3D];
    if (!ball_rigid_generated_scene_failure_report_3d_format(
            report, text, sizeof(text)))
        return false;
    FILE* file = fopen(path, "wb");
    if (!file)
        return false;
    const size_t length = strlen(text);
    const bool write_ok = fwrite(text, 1, length, file) == length;
    const bool close_ok = fclose(file) == 0;
    return write_ok && close_ok;
}

bool ball_rigid_generated_scene_failure_report_3d_read(
    const char* path,
    BallRigidGeneratedSceneFailureReport3D* output) {
    if (!path || !path[0] || !output)
        return false;
    FILE* file = fopen(path, "rb");
    if (!file)
        return false;
    char text[BALL_RIGID_GENERATED_SCENE_FAILURE_REPORT_TEXT_CAPACITY_3D];
    const size_t count = fread(text, 1, sizeof(text) - 1, file);
    const bool read_ok = !ferror(file) && feof(file);
    const bool close_ok = fclose(file) == 0;
    const bool ok = read_ok && close_ok;
    if (!ok)
        return false;
    text[count] = '\0';
    return ball_rigid_generated_scene_failure_report_3d_parse(text, output);
}

static bool evidence_equal(
    const BallRigidGeneratedSceneExecutionEvidence3D* a,
    const BallRigidGeneratedSceneExecutionEvidence3D* b) {
    return a->ticks_executed == b->ticks_executed &&
        a->terminal_separation_frames == b->terminal_separation_frames &&
        a->maximum_retained_contacts == b->maximum_retained_contacts &&
        a->capacity_pressure == b->capacity_pressure &&
        a->finite_state == b->finite_state &&
        a->exact_initial_separation == b->exact_initial_separation &&
        a->response_velocity_change == b->response_velocity_change &&
        a->response_angular_change == b->response_angular_change &&
        a->provenance_complete == b->provenance_complete &&
        a->maximum_penetration_m == b->maximum_penetration_m &&
        a->maximum_position_correction_m ==
            b->maximum_position_correction_m &&
        a->maximum_normal_impulse_kg_mps ==
            b->maximum_normal_impulse_kg_mps &&
        a->initial_kinetic_energy_j == b->initial_kinetic_energy_j &&
        a->maximum_kinetic_energy_j == b->maximum_kinetic_energy_j &&
        a->final_kinetic_energy_j == b->final_kinetic_energy_j &&
        a->maximum_momentum_error_kg_mps ==
            b->maximum_momentum_error_kg_mps &&
        a->maximum_linear_velocity_change_mps ==
            b->maximum_linear_velocity_change_mps &&
        a->maximum_angular_velocity_change_radps ==
            b->maximum_angular_velocity_change_radps &&
        a->body_child_masks[0] == b->body_child_masks[0] &&
        a->body_child_masks[1] == b->body_child_masks[1];
}

static bool episodes_equal(
    const BallRigidCollisionContactEpisodeSummary3D* a,
    const BallRigidCollisionContactEpisodeSummary3D* b) {
    if (a->episode_count != b->episode_count ||
        a->total_contact_frames != b->total_contact_frames ||
        a->minimum_inter_episode_gap_frames !=
            b->minimum_inter_episode_gap_frames ||
        a->terminal_separation_frames != b->terminal_separation_frames ||
        a->capacity_pressure != b->capacity_pressure)
        return false;
    for (size_t i = 0; i < a->episode_count; ++i) {
        const BallRigidCollisionContactEpisode3D* x = &a->episodes[i];
        const BallRigidCollisionContactEpisode3D* y = &b->episodes[i];
        if (x->begin_tick != y->begin_tick ||
            x->last_active_tick != y->last_active_tick ||
            x->first_separated_tick != y->first_separated_tick ||
            x->active_frames != y->active_frames ||
            x->response_frames != y->response_frames ||
            x->maximum_penetration_m != y->maximum_penetration_m ||
            x->maximum_normal_impulse_kg_mps !=
                y->maximum_normal_impulse_kg_mps ||
            x->maximum_position_correction_m !=
                y->maximum_position_correction_m ||
            x->target_children_mask != y->target_children_mask)
            return false;
    }
    return true;
}

bool ball_rigid_generated_scene_failure_report_3d_replay(
    const BallRigidGeneratedSceneFailureReport3D* report,
    const BallCollisionRepresentationArtifact3D* const
        artifacts[BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    BallRigidGeneratedSceneReplayResult3D* output) {
    if (!ball_rigid_generated_scene_failure_report_3d_validate(report) ||
        !artifacts || !output)
        return false;
    BallRigidGeneratedSceneReplayResult3D replay;
    memset(&replay, 0, sizeof(replay));
    ball_rigid_generated_scene_execution_result_3d_init(&replay.execution);
    if (!ball_rigid_generated_scene_execute_3d(
            &report->descriptor, artifacts, false, &replay.execution)) {
        ball_rigid_generated_scene_execution_result_3d_free(
            &replay.execution);
        return false;
    }
    replay.exact_match =
        replay.execution.descriptor_digest ==
            report->descriptor.descriptor_digest &&
        replay.execution.execution_digest == report->execution_digest &&
        replay.execution.behavior == report->actual_behavior &&
        replay.execution.failure == report->execution_failure &&
        replay.execution.accepted == report->accepted &&
        evidence_equal(&replay.execution.evidence, &report->evidence) &&
        episodes_equal(&replay.execution.episodes, &report->episodes);
    *output = replay;
    return true;
}

void ball_rigid_generated_scene_replay_result_3d_free(
    BallRigidGeneratedSceneReplayResult3D* result) {
    if (!result)
        return;
    ball_rigid_generated_scene_execution_result_3d_free(&result->execution);
    memset(result, 0, sizeof(*result));
}
