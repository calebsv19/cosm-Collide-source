#ifndef BALL_RIGID_COLLISION_SCENARIO_VISUAL_EVIDENCE_3D_H
#define BALL_RIGID_COLLISION_SCENARIO_VISUAL_EVIDENCE_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "physics/rigid3d/rigid_collision_scenario_trace_3d.h"

enum {
    BALL_RIGID_COLLISION_VISUAL_STREAM_3D_SCHEMA_V1 = 1,
    BALL_RIGID_COLLISION_VISUAL_STREAM_3D_MAX_BODIES = 2
};

typedef enum BallRigidCollisionVisualBodyKind3D {
    BALL_RIGID_COLLISION_VISUAL_BODY_3D_COMPOUND = 0,
    BALL_RIGID_COLLISION_VISUAL_BODY_3D_BOX
} BallRigidCollisionVisualBodyKind3D;

typedef enum BallRigidCollisionVisualMotion3D {
    BALL_RIGID_COLLISION_VISUAL_MOTION_3D_STATIC = 0,
    BALL_RIGID_COLLISION_VISUAL_MOTION_3D_DYNAMIC,
    BALL_RIGID_COLLISION_VISUAL_MOTION_3D_SCRIPTED
} BallRigidCollisionVisualMotion3D;

typedef enum BallRigidCollisionVisualSemanticPhase3D {
    BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_NONE = 0,
    BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_BEFORE_REGION,
    BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_SEAM_REGION,
    BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_AFTER_REGION,
    BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_CAVITY_CLEAR,
    BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_WALL_CONTACT,
    BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_C4_FACET_04
} BallRigidCollisionVisualSemanticPhase3D;

typedef struct BallRigidCollisionVisualBody3D {
    int body_id;
    BallRigidCollisionVisualBodyKind3D kind;
    BallRigidCollisionVisualMotion3D motion;
    size_t representation_slot;
    BallCollisionVec3 half_extent_m;
    BallCollisionVec3 position_m;
    BallCollisionQuat3D orientation;
    BallCollisionVec3 linear_velocity_mps;
    BallCollisionVec3 angular_velocity_radps;
    bool sleeping;
    bool supported;
} BallRigidCollisionVisualBody3D;

typedef struct BallRigidCollisionVisualFrame3D {
    uint64_t tick;
    size_t body_count;
    BallRigidCollisionVisualBody3D bodies[BALL_RIGID_COLLISION_VISUAL_STREAM_3D_MAX_BODIES];
    BallConvexPenetrationKind3D query_kind;
    bool contact_active;
    bool floor_visible;
    bool query_only;
    double penetration_depth_m;
    double normal_impulse_kg_mps;
    double position_correction_m;
    uint64_t target_children_mask;
    size_t primary_target_child;
    BallRigidCollisionVisualSemanticPhase3D semantic_phase;
} BallRigidCollisionVisualFrame3D;

typedef struct BallRigidCollisionVisualStream3D {
    uint32_t schema_version;
    uint32_t scenario_version;
    char scenario_id[96];
    double fixed_dt_s;
    size_t frame_count;
    size_t frame_capacity;
    BallRigidCollisionVisualFrame3D* frames;
} BallRigidCollisionVisualStream3D;

void ball_rigid_collision_visual_stream_3d_init(
    BallRigidCollisionVisualStream3D* stream);
void ball_rigid_collision_visual_stream_3d_free(
    BallRigidCollisionVisualStream3D* stream);
bool ball_rigid_collision_visual_stream_3d_begin(
    BallRigidCollisionVisualStream3D* stream,
    const char* scenario_id,
    uint32_t scenario_version,
    double fixed_dt_s,
    size_t frame_capacity);
bool ball_rigid_collision_visual_stream_3d_append(
    BallRigidCollisionVisualStream3D* stream,
    const BallRigidCollisionVisualFrame3D* frame);
bool ball_rigid_collision_visual_stream_3d_validate(
    const BallRigidCollisionVisualStream3D* stream);
const BallRigidCollisionVisualFrame3D*
ball_rigid_collision_visual_stream_3d_frame(
    const BallRigidCollisionVisualStream3D* stream,
    uint64_t tick);
bool ball_rigid_collision_visual_stream_3d_check_trace(
    const BallRigidCollisionVisualStream3D* stream,
    const BallRigidCollisionScenarioTrace3D* trace,
    bool trace_has_orientation);

#endif
