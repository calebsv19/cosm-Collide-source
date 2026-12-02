#ifndef BALL_BOUNCE_RIGID_COLLISION_TIMELINE_2D_H
#define BALL_BOUNCE_RIGID_COLLISION_TIMELINE_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision2d/collision_manifold_2d.h"
#include "physics/rigid2d/rigid_body_2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"

enum {
    BALL_RIGID_COLLISION_TIMELINE_MAX_SAMPLES = 16,
    BALL_RIGID_COLLISION_TIMELINE_MAX_FRAMES = 128
};

typedef struct BallRigidCollisionTimelineSample2D {
    int frame_index;
    double time_s;
    BallRigidBody2D body_a;
    BallRigidBody2D body_b;
    int contact_count;
} BallRigidCollisionTimelineSample2D;

typedef struct BallRigidCollisionTimelineFrame2D {
    int frame_index;
    double time_s;
    BallRigidBody2D body_a;
    BallRigidBody2D body_b;
    BallContactManifold2D contact;
    int contact_count;
} BallRigidCollisionTimelineFrame2D;

typedef struct BallRigidCollisionTimelineSummary2D {
    const char* profile_name;
    const char* scene_name;
    const char* fixture_name;
    int frame_count;
    int fixed_tick_hz;
    double dt_s;
    int sample_stride;
    int sample_count;
    BallRigidCollisionTimelineSample2D samples[BALL_RIGID_COLLISION_TIMELINE_MAX_SAMPLES];
    int frame_record_count;
    BallRigidCollisionTimelineFrame2D frames[BALL_RIGID_COLLISION_TIMELINE_MAX_FRAMES];
    int first_contact_frame;
    double first_contact_time_s;
    BallContactManifold2D first_contact;
    BallRigidSolverResult2D first_solver_result;
    BallRigidBody2D initial_body_a;
    BallRigidBody2D initial_body_b;
    BallRigidBody2D final_body_a;
    BallRigidBody2D final_body_b;
    BallCollisionVec2 linear_momentum_initial_kg_mps;
    BallCollisionVec2 linear_momentum_final_kg_mps;
    double linear_momentum_drift_kg_mps;
    double angular_momentum_initial_kg_m2ps;
    double angular_momentum_final_kg_m2ps;
    double angular_momentum_drift_kg_m2ps;
    double kinetic_energy_initial_j;
    double kinetic_energy_final_j;
    double kinetic_energy_ratio;
    double final_separation_m;
    bool had_contact;
    bool final_separated;
    bool runtime_behavior_summary_only;
} BallRigidCollisionTimelineSummary2D;

bool ball_rigid_collision_timeline_summary_init(
    const char* profile_name,
    BallRigidCollisionTimelineSummary2D* out_summary);
bool ball_rigid_collision_timeline_write_text_summary(
    const BallRigidCollisionTimelineSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_collision_timeline_write_json_summary(
    const BallRigidCollisionTimelineSummary2D* summary,
    const char* output_path);
bool ball_rigid_collision_timeline_write_output(
    const BallRigidCollisionTimelineSummary2D* summary,
    const char* output_dir);

#endif
