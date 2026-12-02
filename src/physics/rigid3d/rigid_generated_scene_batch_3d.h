#ifndef BALL_RIGID_GENERATED_SCENE_BATCH_3D_H
#define BALL_RIGID_GENERATED_SCENE_BATCH_3D_H

#include "physics/rigid3d/rigid_generated_scene_execution_3d.h"
#include "physics/rigid3d/rigid_generated_scene_generator_3d.h"

enum {
    BALL_RIGID_GENERATED_SCENE_BATCH_SIZE_3D = 16,
    BALL_RIGID_GENERATED_SCENE_BEHAVIOR_COUNT_3D = 7,
    BALL_RIGID_GENERATED_SCENE_GENERATION_FAILURE_COUNT_3D = 6,
    BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_COUNT_3D = 12
};

typedef struct BallRigidGeneratedSceneBatchCell3D {
    uint64_t seed;
    uint64_t descriptor_digest;
    uint64_t execution_digest;
    BallRigidGeneratedSceneBehaviorClass3D behavior;
    BallRigidGeneratedSceneFailure3D generation_failure;
    BallRigidGeneratedSceneExecutionFailure3D execution_failure;
    uint32_t ticks_executed;
    uint32_t contact_frames;
    size_t episode_count;
    bool accepted;
} BallRigidGeneratedSceneBatchCell3D;

typedef struct BallRigidGeneratedSceneBatchSummary3D {
    BallCollisionRepresentationRole3D representation_role;
    size_t cell_count;
    size_t accepted_count;
    size_t exact_repeat_count;
    size_t registration_invariant_count;
    size_t behavior_counts[BALL_RIGID_GENERATED_SCENE_BEHAVIOR_COUNT_3D];
    size_t generation_failure_counts[
        BALL_RIGID_GENERATED_SCENE_GENERATION_FAILURE_COUNT_3D];
    size_t execution_failure_counts[
        BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_COUNT_3D];
    uint64_t aggregate_digest;
    BallRigidGeneratedSceneBatchCell3D
        cells[BALL_RIGID_GENERATED_SCENE_BATCH_SIZE_3D];
} BallRigidGeneratedSceneBatchSummary3D;

uint64_t ball_rigid_generated_scene_batch_seed_3d(size_t index);
bool ball_rigid_generated_scene_batch_run_3d(
    const BallRigidGeneratedSceneCatalog3D* catalog,
    const BallCollisionRepresentationArtifact3D* const
        artifacts[BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    BallRigidGeneratedSceneBatchSummary3D* output);

#endif
