#ifndef BALL_RIGID_COLLISION_CONTACT_EPISODE_3D_H
#define BALL_RIGID_COLLISION_CONTACT_EPISODE_3D_H

#include "physics/rigid3d/rigid_collision_scenario_visual_evidence_3d.h"

enum {
    BALL_RIGID_COLLISION_CONTACT_EPISODE_MAX_3D = 8
};

typedef struct BallRigidCollisionContactEpisode3D {
    uint64_t begin_tick;
    uint64_t last_active_tick;
    uint64_t first_separated_tick;
    uint32_t active_frames;
    uint32_t response_frames;
    double maximum_penetration_m;
    double maximum_normal_impulse_kg_mps;
    double maximum_position_correction_m;
    uint64_t target_children_mask;
} BallRigidCollisionContactEpisode3D;

typedef struct BallRigidCollisionContactEpisodeSummary3D {
    size_t episode_count;
    uint32_t total_contact_frames;
    uint32_t minimum_inter_episode_gap_frames;
    uint32_t terminal_separation_frames;
    bool capacity_pressure;
    BallRigidCollisionContactEpisode3D
        episodes[BALL_RIGID_COLLISION_CONTACT_EPISODE_MAX_3D];
} BallRigidCollisionContactEpisodeSummary3D;

bool ball_rigid_collision_contact_episode_summary_3d(
    const BallRigidCollisionVisualStream3D* stream,
    BallRigidCollisionContactEpisodeSummary3D* output);

#endif
