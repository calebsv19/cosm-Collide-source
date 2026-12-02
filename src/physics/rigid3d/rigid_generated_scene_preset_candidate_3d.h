#ifndef BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_3D_H
#define BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_3D_H

#include "physics/rigid3d/rigid_generated_scene_execution_3d.h"

#define BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_SCHEMA_3D \
    "ball_rigid_generated_scene_preset_candidate_3d_v1"
#define BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_SET_DIGEST_3D \
    UINT64_C(0x081d9ccb292b3a07)

enum {
    BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_VERSION_3D = 1,
    BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_COUNT_3D = 3,
    BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_ROLE_COUNT_3D = 2
};

typedef enum BallRigidGeneratedScenePresetCandidatePurpose3D {
    BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_3D_MAXIMUM_DEFLECTION = 0,
    BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_3D_MAXIMUM_ROTATION,
    BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_3D_RECONTACT
} BallRigidGeneratedScenePresetCandidatePurpose3D;

typedef struct BallRigidGeneratedScenePresetCandidateExpected3D {
    uint64_t descriptor_digest;
    uint64_t execution_digest;
    BallRigidGeneratedSceneBehaviorClass3D behavior;
    uint32_t ticks_executed;
    uint32_t contact_frames;
    size_t episode_count;
    double maximum_linear_velocity_change_mps;
    double maximum_angular_velocity_change_radps;
} BallRigidGeneratedScenePresetCandidateExpected3D;

typedef struct BallRigidGeneratedScenePresetCandidate3D {
    const char* profile_id;
    const char* title;
    const char* purpose_note;
    BallRigidGeneratedScenePresetCandidatePurpose3D purpose;
    uint64_t seed;
    BallRigidGeneratedScenePresetCandidateExpected3D
        expected[BALL_RIGID_GENERATED_SCENE_PRESET_CANDIDATE_ROLE_COUNT_3D];
} BallRigidGeneratedScenePresetCandidate3D;

size_t ball_rigid_generated_scene_preset_candidate_3d_count(void);
const BallRigidGeneratedScenePresetCandidate3D*
ball_rigid_generated_scene_preset_candidate_3d_get(size_t index);
const BallRigidGeneratedScenePresetCandidate3D*
ball_rigid_generated_scene_preset_candidate_3d_find(const char* profile_id);
bool ball_rigid_generated_scene_preset_candidate_3d_resolve(
    const BallRigidGeneratedScenePresetCandidate3D* candidate,
    const BallRigidGeneratedSceneCatalog3D* catalog,
    BallRigidGeneratedSceneDescriptor3D* output);
uint64_t ball_rigid_generated_scene_preset_candidate_set_3d_digest(void);

#endif
