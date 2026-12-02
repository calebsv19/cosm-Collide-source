#ifndef BALL_RIGID_GENERATED_SCENE_EXECUTION_3D_H
#define BALL_RIGID_GENERATED_SCENE_EXECUTION_3D_H

#include "physics/rigid3d/rigid_collision_contact_episode_3d.h"
#include "physics/rigid3d/rigid_generated_scene_descriptor_3d.h"

typedef enum BallRigidGeneratedSceneExecutionFailure3D {
    BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_NONE = 0,
    BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_INPUT,
    BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_DESCRIPTOR,
    BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_ARTIFACT,
    BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_INITIAL_STATE,
    BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_BODY,
    BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_WORLD,
    BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_RECORDER,
    BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_NONFINITE_STATE,
    BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_CAPACITY,
    BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_EPISODE,
    BALL_RIGID_GENERATED_SCENE_EXECUTION_FAILURE_3D_PHYSICAL_INVARIANT
} BallRigidGeneratedSceneExecutionFailure3D;

typedef struct BallRigidGeneratedSceneExecutionEvidence3D {
    uint32_t ticks_executed;
    uint32_t terminal_separation_frames;
    size_t maximum_retained_contacts;
    bool capacity_pressure;
    bool finite_state;
    bool exact_initial_separation;
    bool response_velocity_change;
    bool response_angular_change;
    bool provenance_complete;
    double maximum_penetration_m;
    double maximum_position_correction_m;
    double maximum_normal_impulse_kg_mps;
    double initial_kinetic_energy_j;
    double maximum_kinetic_energy_j;
    double final_kinetic_energy_j;
    double maximum_momentum_error_kg_mps;
    double maximum_linear_velocity_change_mps;
    double maximum_angular_velocity_change_radps;
    uint64_t body_child_masks[BALL_RIGID_GENERATED_SCENE_BODY_COUNT_3D];
} BallRigidGeneratedSceneExecutionEvidence3D;

typedef struct BallRigidGeneratedSceneExecutionResult3D {
    uint64_t descriptor_digest;
    uint64_t execution_digest;
    BallRigidGeneratedSceneBehaviorClass3D behavior;
    BallRigidGeneratedSceneExecutionFailure3D failure;
    bool accepted;
    BallRigidGeneratedSceneExecutionEvidence3D evidence;
    BallRigidCollisionContactEpisodeSummary3D episodes;
    BallRigidCollisionVisualStream3D stream;
} BallRigidGeneratedSceneExecutionResult3D;

void ball_rigid_generated_scene_execution_result_3d_init(
    BallRigidGeneratedSceneExecutionResult3D* result);
void ball_rigid_generated_scene_execution_result_3d_free(
    BallRigidGeneratedSceneExecutionResult3D* result);
bool ball_rigid_generated_scene_execute_3d(
    const BallRigidGeneratedSceneDescriptor3D* descriptor,
    const BallCollisionRepresentationArtifact3D* const
        artifacts[BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    bool reverse_registration,
    BallRigidGeneratedSceneExecutionResult3D* output);
const char* ball_rigid_generated_scene_execution_failure_3d_name(
    BallRigidGeneratedSceneExecutionFailure3D failure);

#endif
