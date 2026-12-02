#ifndef BALL_RIGID_COLLISION_SCENARIO_VISUAL_RECORDER_3D_H
#define BALL_RIGID_COLLISION_SCENARIO_VISUAL_RECORDER_3D_H

#include "physics/rigid3d/rigid_collision_scenario_visual_evidence_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_descriptor_3d.h"
#include "physics/rigid3d/rigid_compound_body_3d.h"

typedef struct BallRigidCollisionVisualRecorder3D {
    BallRigidCollisionVisualStream3D* stream;
    BallRigidCollisionVisualBodyKind3D primary_kind;
    BallRigidCollisionVisualMotion3D primary_motion;
    size_t primary_representation_slot;
    BallCollisionVec3 primary_half_extent_m;
    BallCollisionVec3 primary_scripted_velocity_mps;
    BallRigidCollisionVisualBodyKind3D secondary_kind;
    BallRigidCollisionVisualMotion3D secondary_motion;
    size_t secondary_representation_slot;
    BallCollisionVec3 secondary_half_extent_m;
    bool floor_visible;
    bool query_only;
} BallRigidCollisionVisualRecorder3D;

void ball_rigid_collision_visual_recorder_3d_set_active(
    BallRigidCollisionVisualRecorder3D* recorder);
BallRigidCollisionVisualRecorder3D*
ball_rigid_collision_visual_recorder_3d_active(void);

bool ball_rigid_collision_visual_recorder_3d_begin(
    BallRigidCollisionVisualRecorder3D* recorder,
    BallRigidCollisionVisualStream3D* stream,
    const BallRigidCollisionScenarioDescriptor3D* descriptor,
    double fixed_dt_s,
    size_t frame_capacity);
bool ball_rigid_collision_visual_recorder_3d_capture(
    BallRigidCollisionVisualRecorder3D* recorder,
    uint64_t tick,
    const BallRigid3DCompoundBody* primary,
    const BallRigid3DCompoundBody* secondary,
    BallConvexPenetrationKind3D query_kind,
    double penetration_depth_m,
    double normal_impulse_kg_mps,
    double position_correction_m,
    uint64_t target_children_mask,
    size_t primary_target_child,
    BallRigidCollisionVisualSemanticPhase3D semantic_phase);
bool ball_rigid_collision_visual_recorder_3d_set_latest_state(
    BallRigidCollisionVisualRecorder3D* recorder, bool primary_supported,
    bool secondary_supported, bool primary_sleeping, bool secondary_sleeping);

#endif
