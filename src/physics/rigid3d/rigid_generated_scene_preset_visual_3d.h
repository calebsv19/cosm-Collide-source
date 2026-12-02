#ifndef BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_H
#define BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_H

#include "physics/rigid3d/rigid_generated_scene_preset_candidate_3d.h"

#define BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_SCHEMA_3D \
    "ball_rigid_generated_scene_preset_visual_3d_v1"

enum {
    BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_VERSION_3D = 1,
    BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_MAX_CHECKPOINTS_3D = 6
};

typedef enum BallRigidGeneratedScenePresetVisualCheckpoint3D {
    BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_INITIAL = 0,
    BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_FIRST_CONTACT,
    BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_PEAK_RESPONSE,
    BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_CONTACT_CLEAR,
    BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_RECONTACT_COMPARISON,
    BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_3D_FINAL
} BallRigidGeneratedScenePresetVisualCheckpoint3D;

typedef struct BallRigidGeneratedScenePresetVisualRole3D {
    BallCollisionRepresentationArtifact3D
        artifacts[BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D];
    const BallCollisionRepresentationArtifact3D*
        artifact_pointers[BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D];
    BallRigidGeneratedSceneCatalog3D catalog;
    BallRigidGeneratedSceneDescriptor3D descriptor;
    BallRigidGeneratedSceneExecutionResult3D execution;
    uint64_t
        checkpoint_ticks[BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_MAX_CHECKPOINTS_3D];
} BallRigidGeneratedScenePresetVisualRole3D;

typedef struct BallRigidGeneratedScenePresetVisualState3D {
    const BallRigidGeneratedScenePresetCandidate3D* candidate;
    BallRigidGeneratedScenePresetVisualRole3D roles[2];
    BallRigidGeneratedScenePresetVisualCheckpoint3D
        checkpoints[BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_MAX_CHECKPOINTS_3D];
    const char*
        checkpoint_labels[BALL_RIGID_GENERATED_SCENE_PRESET_VISUAL_MAX_CHECKPOINTS_3D];
    size_t checkpoint_count;
    size_t checkpoint_index;
    double playback_tick;
    double role_playback_ticks[2];
    uint64_t last_tick;
} BallRigidGeneratedScenePresetVisualState3D;

bool ball_rigid_generated_scene_preset_visual_3d_profile(
    const char* profile_id);
bool ball_rigid_generated_scene_preset_visual_3d_init(
    const char* profile_id, const char* asset_root,
    BallRigidGeneratedScenePresetVisualState3D* state);
void ball_rigid_generated_scene_preset_visual_3d_free(
    BallRigidGeneratedScenePresetVisualState3D* state);
bool ball_rigid_generated_scene_preset_visual_3d_set_checkpoint(
    BallRigidGeneratedScenePresetVisualState3D* state, size_t index);
bool ball_rigid_generated_scene_preset_visual_3d_set_playback_tick(
    BallRigidGeneratedScenePresetVisualState3D* state, double tick);
const BallRigidCollisionVisualFrame3D*
ball_rigid_generated_scene_preset_visual_3d_frame(
    const BallRigidGeneratedScenePresetVisualState3D* state,
    BallCollisionRepresentationRole3D role);
const BallCollisionRepresentationArtifact3D*
ball_rigid_generated_scene_preset_visual_3d_body_artifact(
    const BallRigidGeneratedScenePresetVisualState3D* state,
    BallCollisionRepresentationRole3D role, size_t body_index);
const char* ball_rigid_generated_scene_preset_visual_3d_checkpoint_label(
    const BallRigidGeneratedScenePresetVisualState3D* state);
BallRigidCollisionScenarioEventKind3D
ball_rigid_generated_scene_preset_visual_3d_checkpoint_event_kind(
    const BallRigidGeneratedScenePresetVisualState3D* state);

#endif
