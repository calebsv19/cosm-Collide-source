#include "physics/rigid3d/rigid_generated_scene_batch_3d.h"

#include <string.h>

static const uint64_t P41_S3_SEEDS[
    BALL_RIGID_GENERATED_SCENE_BATCH_SIZE_3D] = {
    UINT64_C(0x2026072700410001), UINT64_C(0x2026072700410002),
    UINT64_C(0x2026072700410003), UINT64_C(0x2026072700410004),
    UINT64_C(0x2026072700410005), UINT64_C(0x2026072700410006),
    UINT64_C(0x2026072700410007), UINT64_C(0x2026072700410008),
    UINT64_C(0x2026072700410009), UINT64_C(0x202607270041000a),
    UINT64_C(0x202607270041000b), UINT64_C(0x202607270041000c),
    UINT64_C(0x202607270041000d), UINT64_C(0x202607270041000e),
    UINT64_C(0x202607270041000f), UINT64_C(0x2026072700410010)
};

static uint64_t hash_bytes(uint64_t hash, const void* bytes, size_t count) {
    const unsigned char* data = bytes;
    for (size_t i = 0; i < count; ++i) {
        hash ^= data[i];
        hash *= UINT64_C(1099511628211);
    }
    return hash;
}

static uint64_t hash_u64(uint64_t hash, uint64_t value) {
    unsigned char bytes[8];
    for (size_t i = 0; i < sizeof(bytes); ++i)
        bytes[i] = (unsigned char)(value >> (i * 8));
    return hash_bytes(hash, bytes, sizeof(bytes));
}

static bool streams_equal(
    const BallRigidCollisionVisualStream3D* a,
    const BallRigidCollisionVisualStream3D* b) {
    return a && b &&
        a->frame_count == b->frame_count &&
        a->fixed_dt_s == b->fixed_dt_s &&
        !strcmp(a->scenario_id, b->scenario_id) &&
        !memcmp(a->frames, b->frames,
                a->frame_count * sizeof(a->frames[0]));
}

static uint64_t aggregate_digest(
    const BallRigidGeneratedSceneBatchSummary3D* summary) {
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_u64(hash, (uint64_t)summary->representation_role);
    hash = hash_u64(hash, (uint64_t)summary->cell_count);
    for (size_t i = 0; i < summary->cell_count; ++i) {
        const BallRigidGeneratedSceneBatchCell3D* cell = &summary->cells[i];
        hash = hash_u64(hash, cell->seed);
        hash = hash_u64(hash, cell->descriptor_digest);
        hash = hash_u64(hash, cell->execution_digest);
        hash = hash_u64(hash, (uint64_t)cell->behavior);
        hash = hash_u64(hash, (uint64_t)cell->generation_failure);
        hash = hash_u64(hash, (uint64_t)cell->execution_failure);
        hash = hash_u64(hash, cell->ticks_executed);
        hash = hash_u64(hash, cell->contact_frames);
        hash = hash_u64(hash, (uint64_t)cell->episode_count);
        hash = hash_u64(hash, cell->accepted ? 1 : 0);
    }
    return hash;
}

uint64_t ball_rigid_generated_scene_batch_seed_3d(size_t index) {
    return index < BALL_RIGID_GENERATED_SCENE_BATCH_SIZE_3D
        ? P41_S3_SEEDS[index] : 0;
}

bool ball_rigid_generated_scene_batch_run_3d(
    const BallRigidGeneratedSceneCatalog3D* catalog,
    const BallCollisionRepresentationArtifact3D* const
        artifacts[BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    BallRigidGeneratedSceneBatchSummary3D* output) {
    if (!catalog || !artifacts || !output ||
        !ball_rigid_generated_scene_catalog_3d_validate(catalog))
        return false;

    BallRigidGeneratedSceneBatchSummary3D summary;
    memset(&summary, 0, sizeof(summary));
    summary.representation_role = catalog->representation_role;
    summary.cell_count = BALL_RIGID_GENERATED_SCENE_BATCH_SIZE_3D;

    for (size_t i = 0; i < summary.cell_count; ++i) {
        BallRigidGeneratedSceneBatchCell3D* cell = &summary.cells[i];
        cell->seed = P41_S3_SEEDS[i];
        const BallRigidGeneratedSceneGeneratorConfig3D config =
            ball_rigid_generated_scene_generator_default_config_3d(
                cell->seed, catalog->representation_role);
        BallRigidGeneratedSceneDescriptor3D descriptor;
        if (!ball_rigid_generated_scene_generate_3d(
                &config, catalog, &descriptor, &cell->generation_failure)) {
            if ((size_t)cell->generation_failure >=
                BALL_RIGID_GENERATED_SCENE_GENERATION_FAILURE_COUNT_3D)
                return false;
            ++summary.generation_failure_counts[cell->generation_failure];
            continue;
        }
        ++summary.generation_failure_counts[
            BALL_RIGID_GENERATED_SCENE_FAILURE_3D_NONE];
        cell->descriptor_digest = descriptor.descriptor_digest;

        BallRigidGeneratedSceneExecutionResult3D first;
        BallRigidGeneratedSceneExecutionResult3D repeat;
        BallRigidGeneratedSceneExecutionResult3D reversed;
        ball_rigid_generated_scene_execution_result_3d_init(&first);
        ball_rigid_generated_scene_execution_result_3d_init(&repeat);
        ball_rigid_generated_scene_execution_result_3d_init(&reversed);
        if (!ball_rigid_generated_scene_execute_3d(
                &descriptor, artifacts, false, &first) ||
            !ball_rigid_generated_scene_execute_3d(
                &descriptor, artifacts, false, &repeat) ||
            !ball_rigid_generated_scene_execute_3d(
                &descriptor, artifacts, true, &reversed)) {
            ball_rigid_generated_scene_execution_result_3d_free(&reversed);
            ball_rigid_generated_scene_execution_result_3d_free(&repeat);
            ball_rigid_generated_scene_execution_result_3d_free(&first);
            return false;
        }

        const bool exact_repeat =
            first.execution_digest == repeat.execution_digest &&
            streams_equal(&first.stream, &repeat.stream);
        const bool registration_invariant =
            first.execution_digest == reversed.execution_digest &&
            streams_equal(&first.stream, &reversed.stream);
        summary.exact_repeat_count += exact_repeat ? 1 : 0;
        summary.registration_invariant_count +=
            registration_invariant ? 1 : 0;
        cell->execution_digest = first.execution_digest;
        cell->behavior = first.behavior;
        cell->execution_failure = first.failure;
        cell->ticks_executed = first.evidence.ticks_executed;
        cell->contact_frames = first.episodes.total_contact_frames;
        cell->episode_count = first.episodes.episode_count;
        cell->accepted =
            first.accepted && exact_repeat && registration_invariant;
        if ((size_t)cell->behavior >=
                BALL_RIGID_GENERATED_SCENE_BEHAVIOR_COUNT_3D ||
            (size_t)cell->execution_failure >=
                BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_COUNT_3D) {
            ball_rigid_generated_scene_execution_result_3d_free(&reversed);
            ball_rigid_generated_scene_execution_result_3d_free(&repeat);
            ball_rigid_generated_scene_execution_result_3d_free(&first);
            return false;
        }
        ++summary.behavior_counts[cell->behavior];
        ++summary.execution_failure_counts[cell->execution_failure];
        summary.accepted_count += cell->accepted ? 1 : 0;

        ball_rigid_generated_scene_execution_result_3d_free(&reversed);
        ball_rigid_generated_scene_execution_result_3d_free(&repeat);
        ball_rigid_generated_scene_execution_result_3d_free(&first);
    }
    summary.aggregate_digest = aggregate_digest(&summary);
    *output = summary;
    return true;
}
