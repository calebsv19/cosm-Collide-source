#include "physics/rigid3d/rigid_compound_scene_corpus_3d.h"
#include "physics/rigid3d/rigid_generated_scene_batch_3d.h"
#include "physics/rigid3d/rigid_generated_scene_generator_3d.h"

#include <stdio.h>
#include <string.h>
#include <time.h>

static uint64_t hash_byte(uint64_t hash, unsigned char value) {
    return (hash ^ value) * UINT64_C(1099511628211);
}

static uint64_t hash_u64(uint64_t hash, uint64_t value) {
    for (size_t i = 0; i < 8; ++i)
        hash = hash_byte(hash, (unsigned char)(value >> (i * 8)));
    return hash;
}

static uint64_t elapsed_cpu_ns(clock_t start) {
    const clock_t elapsed = clock() - start;
    if (elapsed <= 0 || CLOCKS_PER_SEC <= 0)
        return 0;
    return (uint64_t)elapsed * UINT64_C(1000000000) / CLOCKS_PER_SEC;
}

static bool result_equal(const BallRigidCompoundSceneResult3D* a,
                         const BallRigidCompoundSceneResult3D* b) {
    return a && b && a->result_digest == b->result_digest &&
        a->oracle_execution_digest == b->oracle_execution_digest &&
        a->accepted == b->accepted && a->behavior == b->behavior &&
        a->failure == b->failure;
}

static BallRigidCompoundSceneCorpusClassification3D classify(
    bool request_ok, bool execute_ok, const BallRigidCompoundSceneResult3D* first,
    bool repeat_equal, bool reversed_equal) {
    if (!request_ok)
        return BALL_RIGID_COMPOUND_SCENE_CORPUS_REJECTED_INPUT_3D;
    if (!execute_ok || !first ||
        first->failure != BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_NONE)
        return BALL_RIGID_COMPOUND_SCENE_CORPUS_REJECTED_EXECUTION_3D;
    if (!first->accepted)
        return BALL_RIGID_COMPOUND_SCENE_CORPUS_REJECTED_QUALITY_3D;
    if (!repeat_equal || !reversed_equal)
        return BALL_RIGID_COMPOUND_SCENE_CORPUS_REJECTED_DETERMINISM_3D;
    return BALL_RIGID_COMPOUND_SCENE_CORPUS_ACCEPTED_3D;
}

uint64_t ball_rigid_compound_scene_corpus_manifest_3d_digest(
    const BallRigidCompoundSceneCorpusManifest3D* manifest) {
    if (!manifest)
        return 0;
    uint64_t hash = UINT64_C(1469598103934665603);
    hash = hash_u64(hash, manifest->schema_version);
    hash = hash_u64(hash, manifest->cell_count);
    for (size_t i = 0; i < manifest->cell_count; ++i) {
        const BallRigidCompoundSceneCorpusCell3D* cell = &manifest->cells[i];
        hash = hash_u64(hash, cell->seed);
        hash = hash_u64(hash, (uint64_t)cell->representation_role);
        hash = hash_u64(hash, (uint64_t)cell->classification);
        hash = hash_u64(hash, cell->request_digest);
        hash = hash_u64(hash, cell->baseline_result_digest);
        hash = hash_u64(hash, cell->repeat_result_digest);
        hash = hash_u64(hash, cell->reversed_result_digest);
        hash = hash_u64(hash, (uint64_t)cell->execution_failure);
        hash = hash_u64(hash, cell->ticks_executed);
        hash = hash_u64(hash, cell->contact_frames);
        hash = hash_u64(hash, cell->maximum_retained_contacts);
        hash = hash_u64(hash, cell->work_ticks);
    }
    return hash;
}

bool ball_rigid_compound_scene_corpus_manifest_3d_validate(
    const BallRigidCompoundSceneCorpusManifest3D* manifest) {
    if (!manifest || strcmp(manifest->schema,
            BALL_RIGID_COMPOUND_SCENE_CORPUS_SCHEMA_3D) ||
        manifest->schema_version != 1 || strcmp(manifest->corpus_id,
            BALL_RIGID_COMPOUND_SCENE_CORPUS_ID_3D) ||
        manifest->cell_count != BALL_RIGID_COMPOUND_SCENE_CORPUS_CELL_COUNT_3D)
        return false;
    size_t counts[BALL_RIGID_COMPOUND_SCENE_CORPUS_CLASS_COUNT_3D] = {0};
    uint64_t work = 0;
    size_t maximum_contacts = 0;
    for (size_t i = 0; i < manifest->cell_count; ++i) {
        const BallRigidCompoundSceneCorpusCell3D* cell = &manifest->cells[i];
        const size_t role_index = i / BALL_RIGID_COMPOUND_SCENE_CORPUS_SEED_COUNT_3D;
        const size_t seed_index = i % BALL_RIGID_COMPOUND_SCENE_CORPUS_SEED_COUNT_3D;
        if (role_index >= BALL_RIGID_COMPOUND_SCENE_CORPUS_ROLE_COUNT_3D ||
            cell->representation_role != (BallCollisionRepresentationRole3D)role_index ||
            cell->seed != ball_rigid_generated_scene_batch_seed_3d(seed_index) ||
            (size_t)cell->classification >=
                BALL_RIGID_COMPOUND_SCENE_CORPUS_CLASS_COUNT_3D ||
            (size_t)cell->execution_failure >
                BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_PHYSICAL_INVARIANT)
            return false;
        ++counts[cell->classification];
        work += cell->work_ticks;
        if (cell->maximum_retained_contacts > maximum_contacts)
            maximum_contacts = cell->maximum_retained_contacts;
    }
    return !memcmp(counts, manifest->classification_counts, sizeof(counts)) &&
        work == manifest->total_work_ticks &&
        maximum_contacts == manifest->maximum_retained_contacts &&
        manifest->manifest_digest ==
            ball_rigid_compound_scene_corpus_manifest_3d_digest(manifest);
}

bool ball_rigid_compound_scene_corpus_run_3d(
    const BallRigidCompoundSceneCorpusRoleInput3D
        roles[BALL_RIGID_COMPOUND_SCENE_CORPUS_ROLE_COUNT_3D],
    BallRigidCompoundSceneCorpusManifest3D* output) {
    if (!roles || !output)
        return false;
    BallRigidCompoundSceneCorpusManifest3D manifest;
    memset(&manifest, 0, sizeof(manifest));
    snprintf(manifest.schema, sizeof(manifest.schema), "%s",
        BALL_RIGID_COMPOUND_SCENE_CORPUS_SCHEMA_3D);
    manifest.schema_version = 1;
    snprintf(manifest.corpus_id, sizeof(manifest.corpus_id), "%s",
        BALL_RIGID_COMPOUND_SCENE_CORPUS_ID_3D);
    manifest.cell_count = BALL_RIGID_COMPOUND_SCENE_CORPUS_CELL_COUNT_3D;
    for (size_t role_index = 0;
         role_index < BALL_RIGID_COMPOUND_SCENE_CORPUS_ROLE_COUNT_3D;
         ++role_index) {
        const BallRigidCompoundSceneCorpusRoleInput3D* role = &roles[role_index];
        if (!role->catalog || !role->artifacts ||
            !ball_rigid_generated_scene_catalog_3d_validate(role->catalog) ||
            role->catalog->representation_role !=
                (BallCollisionRepresentationRole3D)role_index)
            return false;
        for (size_t seed_index = 0;
             seed_index < BALL_RIGID_COMPOUND_SCENE_CORPUS_SEED_COUNT_3D;
             ++seed_index) {
            BallRigidCompoundSceneCorpusCell3D* cell = &manifest.cells[
                role_index * BALL_RIGID_COMPOUND_SCENE_CORPUS_SEED_COUNT_3D + seed_index];
            cell->seed = ball_rigid_generated_scene_batch_seed_3d(seed_index);
            cell->representation_role = (BallCollisionRepresentationRole3D)role_index;
            const BallRigidGeneratedSceneGeneratorConfig3D config =
                ball_rigid_generated_scene_generator_default_config_3d(
                    cell->seed, cell->representation_role);
            BallRigidGeneratedSceneDescriptor3D descriptor;
            BallRigidGeneratedSceneFailure3D generation_failure;
            BallRigidCompoundSceneRequest3D request;
            const bool request_ok = ball_rigid_generated_scene_generate_3d(
                &config, role->catalog, &descriptor, &generation_failure) &&
                ball_rigid_compound_scene_request_3d_from_generated(&descriptor, &request) &&
                ball_rigid_compound_scene_request_3d_validate(&request, NULL);
            BallRigidCompoundSceneResult3D first, repeat, reversed;
            ball_rigid_compound_scene_result_3d_init(&first);
            ball_rigid_compound_scene_result_3d_init(&repeat);
            ball_rigid_compound_scene_result_3d_init(&reversed);
            const clock_t start = clock();
            const bool execute_ok = request_ok &&
                ball_rigid_compound_scene_execute_3d(&request, role->artifacts, false, &first) &&
                ball_rigid_compound_scene_execute_3d(&request, role->artifacts, false, &repeat) &&
                ball_rigid_compound_scene_execute_3d(&request, role->artifacts, true, &reversed);
            cell->profile_cpu_ns = elapsed_cpu_ns(start);
            if (request_ok)
                cell->request_digest = request.request_digest;
            if (execute_ok) {
                cell->baseline_result_digest = first.result_digest;
                cell->repeat_result_digest = repeat.result_digest;
                cell->reversed_result_digest = reversed.result_digest;
                cell->execution_failure = first.failure;
                cell->ticks_executed = first.evidence.ticks_executed;
                cell->contact_frames = first.episodes.total_contact_frames;
                cell->maximum_retained_contacts =
                    first.evidence.maximum_retained_contacts;
                cell->work_ticks = (uint64_t)first.evidence.ticks_executed +
                    repeat.evidence.ticks_executed + reversed.evidence.ticks_executed;
            }
            cell->classification = classify(request_ok, execute_ok, &first,
                result_equal(&first, &repeat), result_equal(&first, &reversed));
            ++manifest.classification_counts[cell->classification];
            manifest.total_work_ticks += cell->work_ticks;
            if (cell->maximum_retained_contacts > manifest.maximum_retained_contacts)
                manifest.maximum_retained_contacts = cell->maximum_retained_contacts;
            ball_rigid_compound_scene_result_3d_free(&reversed);
            ball_rigid_compound_scene_result_3d_free(&repeat);
            ball_rigid_compound_scene_result_3d_free(&first);
        }
    }
    manifest.manifest_digest =
        ball_rigid_compound_scene_corpus_manifest_3d_digest(&manifest);
    if (!ball_rigid_compound_scene_corpus_manifest_3d_validate(&manifest))
        return false;
    *output = manifest;
    return true;
}

bool ball_rigid_compound_scene_corpus_manifest_3d_write(
    const BallRigidCompoundSceneCorpusManifest3D* manifest, const char* path) {
    if (!ball_rigid_compound_scene_corpus_manifest_3d_validate(manifest) ||
        !path || !path[0])
        return false;
    FILE* file = fopen(path, "wb");
    if (!file)
        return false;
    bool ok = fprintf(file,
        "schema=%s\nversion=%u\ncorpus_id=%s\ncells=%zu\nmanifest_digest=%016llx\n"
        "accepted=%zu\nrejected_input=%zu\nrejected_execution=%zu\n"
        "rejected_quality=%zu\nrejected_determinism=%zu\ntotal_work_ticks=%llu\n"
        "maximum_retained_contacts=%zu\n",
        manifest->schema, manifest->schema_version, manifest->corpus_id,
        manifest->cell_count, (unsigned long long)manifest->manifest_digest,
        manifest->classification_counts[BALL_RIGID_COMPOUND_SCENE_CORPUS_ACCEPTED_3D],
        manifest->classification_counts[BALL_RIGID_COMPOUND_SCENE_CORPUS_REJECTED_INPUT_3D],
        manifest->classification_counts[BALL_RIGID_COMPOUND_SCENE_CORPUS_REJECTED_EXECUTION_3D],
        manifest->classification_counts[BALL_RIGID_COMPOUND_SCENE_CORPUS_REJECTED_QUALITY_3D],
        manifest->classification_counts[BALL_RIGID_COMPOUND_SCENE_CORPUS_REJECTED_DETERMINISM_3D],
        (unsigned long long)manifest->total_work_ticks,
        manifest->maximum_retained_contacts) > 0;
    for (size_t i = 0; ok && i < manifest->cell_count; ++i) {
        const BallRigidCompoundSceneCorpusCell3D* cell = &manifest->cells[i];
        ok = fprintf(file,
            "cell=%zu seed=%016llx role=%s class=%s request=%016llx baseline=%016llx "
            "repeat=%016llx reversed=%016llx failure=%s ticks=%u contacts=%u "
            "cache=%zu work_ticks=%llu profile_cpu_ns=%llu\n",
            i, (unsigned long long)cell->seed,
            ball_rigid_generated_scene_role_3d_name(cell->representation_role),
            ball_rigid_compound_scene_corpus_classification_3d_name(cell->classification),
            (unsigned long long)cell->request_digest,
            (unsigned long long)cell->baseline_result_digest,
            (unsigned long long)cell->repeat_result_digest,
            (unsigned long long)cell->reversed_result_digest,
            ball_rigid_generated_scene_execution_failure_3d_name(cell->execution_failure),
            cell->ticks_executed, cell->contact_frames,
            cell->maximum_retained_contacts,
            (unsigned long long)cell->work_ticks,
            (unsigned long long)cell->profile_cpu_ns) > 0;
    }
    const bool closed = fclose(file) == 0;
    return ok && closed;
}

bool ball_rigid_compound_scene_corpus_retain_failure_3d(
    BallRigidCompoundSceneCorpusClassification3D classification,
    const BallRigidCompoundSceneRequest3D* request,
    const BallRigidCompoundSceneResult3D* result,
    const char* request_path, const char* result_path) {
    return classification != BALL_RIGID_COMPOUND_SCENE_CORPUS_ACCEPTED_3D &&
        request && result && request->request_digest == result->request_digest &&
        ball_rigid_compound_scene_request_3d_validate(request, NULL) &&
        ball_rigid_compound_scene_result_3d_validate(result) &&
        ball_rigid_compound_scene_request_3d_write(request, request_path) &&
        ball_rigid_compound_scene_result_3d_write(result, result_path);
}

const char* ball_rigid_compound_scene_corpus_classification_3d_name(
    BallRigidCompoundSceneCorpusClassification3D classification) {
    static const char* const names[] = {"accepted", "rejected_input",
        "rejected_execution", "rejected_quality", "rejected_determinism"};
    return (size_t)classification < sizeof(names) / sizeof(names[0])
        ? names[classification] : "unknown";
}
