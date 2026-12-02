#ifndef BALL_RIGID_COMPOUND_SCENE_CORPUS_3D_H
#define BALL_RIGID_COMPOUND_SCENE_CORPUS_3D_H

#include "physics/rigid3d/rigid_compound_scene_codec_3d.h"
#include "physics/rigid3d/rigid_compound_scene_execution_3d.h"

#define BALL_RIGID_COMPOUND_SCENE_CORPUS_SCHEMA_3D \
    "ball_rigid_compound_scene_corpus_v1"
#define BALL_RIGID_COMPOUND_SCENE_CORPUS_ID_3D \
    "phase43_free_flight_pair_16x2_v1"

enum {
    BALL_RIGID_COMPOUND_SCENE_CORPUS_SEED_COUNT_3D = 16,
    BALL_RIGID_COMPOUND_SCENE_CORPUS_ROLE_COUNT_3D = 2,
    BALL_RIGID_COMPOUND_SCENE_CORPUS_CELL_COUNT_3D = 32,
    BALL_RIGID_COMPOUND_SCENE_CORPUS_CLASS_COUNT_3D = 5
};

typedef enum BallRigidCompoundSceneCorpusClassification3D {
    BALL_RIGID_COMPOUND_SCENE_CORPUS_ACCEPTED_3D = 0,
    BALL_RIGID_COMPOUND_SCENE_CORPUS_REJECTED_INPUT_3D,
    BALL_RIGID_COMPOUND_SCENE_CORPUS_REJECTED_EXECUTION_3D,
    BALL_RIGID_COMPOUND_SCENE_CORPUS_REJECTED_QUALITY_3D,
    BALL_RIGID_COMPOUND_SCENE_CORPUS_REJECTED_DETERMINISM_3D
} BallRigidCompoundSceneCorpusClassification3D;

typedef struct BallRigidCompoundSceneCorpusRoleInput3D {
    const BallRigidGeneratedSceneCatalog3D* catalog;
    const BallCollisionRepresentationArtifact3D* const* artifacts;
} BallRigidCompoundSceneCorpusRoleInput3D;

typedef struct BallRigidCompoundSceneCorpusCell3D {
    uint64_t seed;
    BallCollisionRepresentationRole3D representation_role;
    BallRigidCompoundSceneCorpusClassification3D classification;
    uint64_t request_digest;
    uint64_t baseline_result_digest;
    uint64_t repeat_result_digest;
    uint64_t reversed_result_digest;
    BallRigidGeneratedSceneExecutionFailure3D execution_failure;
    uint32_t ticks_executed;
    uint32_t contact_frames;
    size_t maximum_retained_contacts;
    uint64_t work_ticks;
    uint64_t profile_cpu_ns;
} BallRigidCompoundSceneCorpusCell3D;

typedef struct BallRigidCompoundSceneCorpusManifest3D {
    char schema[64];
    uint32_t schema_version;
    char corpus_id[64];
    size_t cell_count;
    size_t classification_counts[BALL_RIGID_COMPOUND_SCENE_CORPUS_CLASS_COUNT_3D];
    uint64_t total_work_ticks;
    size_t maximum_retained_contacts;
    uint64_t manifest_digest;
    BallRigidCompoundSceneCorpusCell3D
        cells[BALL_RIGID_COMPOUND_SCENE_CORPUS_CELL_COUNT_3D];
} BallRigidCompoundSceneCorpusManifest3D;

bool ball_rigid_compound_scene_corpus_run_3d(
    const BallRigidCompoundSceneCorpusRoleInput3D
        roles[BALL_RIGID_COMPOUND_SCENE_CORPUS_ROLE_COUNT_3D],
    BallRigidCompoundSceneCorpusManifest3D* output);
bool ball_rigid_compound_scene_corpus_manifest_3d_validate(
    const BallRigidCompoundSceneCorpusManifest3D* manifest);
uint64_t ball_rigid_compound_scene_corpus_manifest_3d_digest(
    const BallRigidCompoundSceneCorpusManifest3D* manifest);
bool ball_rigid_compound_scene_corpus_manifest_3d_write(
    const BallRigidCompoundSceneCorpusManifest3D* manifest, const char* path);
bool ball_rigid_compound_scene_corpus_retain_failure_3d(
    BallRigidCompoundSceneCorpusClassification3D classification,
    const BallRigidCompoundSceneRequest3D* request,
    const BallRigidCompoundSceneResult3D* result,
    const char* request_path, const char* result_path);
const char* ball_rigid_compound_scene_corpus_classification_3d_name(
    BallRigidCompoundSceneCorpusClassification3D classification);

#endif
