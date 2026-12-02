#ifndef BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_H
#define BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_H

#include "physics/collision3d/collision_representation_installed_3d.h"
#include "physics/collision3d/collision_representation_fixture_3d.h"
#include "physics/collision3d/collision_representation_set_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_acceptance_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_visual_evidence_3d.h"

typedef enum BallRigidCollisionScenarioVisualCase3D {
    BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S1_FACE = 0,
    BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S2_EDGE,
    BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S2_CORNER,
    BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S3_PROJECTILE,
    BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S4_SEAM,
    BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S5_PASSAGE,
    BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S5_WALL,
    BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_C4_PASSAGE,
    BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_C4_FACET_HIT,
    BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S6_PAIR,
    BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_S7_SETTLE,
    BALL_RIGID_COLLISION_SCENARIO_VISUAL_3D_P40_C2_C4_RESPONSE
} BallRigidCollisionScenarioVisualCase3D;

typedef struct BallRigidCollisionScenarioVisualRole3D {
    BallCollisionRepresentationArtifact3D artifact;
    BallCollisionRepresentationArtifact3D secondary_artifact;
    BallRigidCollisionScenarioTrace3D trace;
    BallRigidCollisionVisualStream3D stream;
    BallRigidCollisionScenarioAcceptance3D acceptance;
} BallRigidCollisionScenarioVisualRole3D;

typedef struct BallRigidCollisionScenarioVisualState3D {
    const char* profile_name;
    const char* title;
    const char* headless_control_note;
    BallRigidCollisionScenarioVisualCase3D visual_case;
    BallCollisionRepresentationFixtureId3D fixture_id;
    bool native_z_up;
    BallRigidCollisionScenarioVisualRole3D roles[2];
    BallCollisionRepresentationSet3D scenario_set;
    size_t milestone_count;
    size_t milestone_index;
    double playback_tick;
    double role_playback_ticks[2];
    uint64_t first_tick;
    uint64_t last_tick;
} BallRigidCollisionScenarioVisualState3D;

bool ball_rigid_collision_scenario_visual_3d_profile(const char* profile_name);
bool ball_rigid_collision_scenario_visual_3d_init(
    const char* profile_name, const char* asset_root,
    BallRigidCollisionScenarioVisualState3D* state);
void ball_rigid_collision_scenario_visual_3d_free(
    BallRigidCollisionScenarioVisualState3D* state);
bool ball_rigid_collision_scenario_visual_3d_set_milestone(
    BallRigidCollisionScenarioVisualState3D* state, size_t milestone_index);
bool ball_rigid_collision_scenario_visual_3d_set_playback_tick(
    BallRigidCollisionScenarioVisualState3D* state, double playback_tick);
const BallRigidCollisionVisualFrame3D*
ball_rigid_collision_scenario_visual_3d_frame(
    const BallRigidCollisionScenarioVisualState3D* state,
    BallCollisionRepresentationRole3D role);
const BallRigidCollisionScenarioEvent3D*
ball_rigid_collision_scenario_visual_3d_event(
    const BallRigidCollisionScenarioVisualState3D* state,
    BallCollisionRepresentationRole3D role);
const char* ball_rigid_collision_scenario_visual_3d_milestone_name(
    BallRigidCollisionScenarioEventKind3D kind);
const char* ball_rigid_collision_scenario_visual_3d_semantic_name(
    BallRigidCollisionVisualSemanticPhase3D phase);

#endif
