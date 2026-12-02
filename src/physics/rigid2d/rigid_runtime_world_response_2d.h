#ifndef BALL_BOUNCE_RIGID_RUNTIME_WORLD_RESPONSE_2D_H
#define BALL_BOUNCE_RIGID_RUNTIME_WORLD_RESPONSE_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid2d/rigid_multi_scene_2d.h"
#include "physics/rigid2d/rigid_world_2d.h"

typedef struct BallRigidRuntimeWorldBodySet2D {
    const char* set_name;
    const char* scene_name;
    const char* body_set_profile;
    const char* mutation_owner;
    BallRigidMultiSceneDescriptorSummary2D descriptor;
    BallRigidWorld2D world;
    BallRigidSolverConfig2D solver_config;
    int compound_descriptor_count;
    int control_body_count;
    int proxy_shape_count;
} BallRigidRuntimeWorldBodySet2D;

typedef struct BallRigidRuntimeWorldResponseSummary2D {
    BallRigidRuntimeWorldBodySet2D body_set;
    BallRigidMultiSceneFilteredContactCensus2D filtered_census;
    int response_count;
    BallRigidMultiSceneResponseRecord2D responses[BALL_RIGID_MULTI_SCENE_MAX_CONTACTS];
    BallCollisionVec2 linear_momentum_pre_kg_mps;
    BallCollisionVec2 linear_momentum_post_kg_mps;
    double linear_momentum_drift_kg_mps;
    double angular_momentum_pre_kg_m2ps;
    double angular_momentum_post_kg_m2ps;
    double angular_momentum_drift_kg_m2ps;
    double kinetic_energy_pre_j;
    double kinetic_energy_post_j;
    double kinetic_energy_ratio;
    double total_normal_impulse_kg_mps;
    double total_correction_depth_m;
    bool linear_momentum_within_tolerance;
    bool angular_momentum_within_tolerance;
    bool kinetic_energy_within_tolerance;
} BallRigidRuntimeWorldResponseSummary2D;

bool ball_rigid_runtime_world_body_set_init(
    const char* set_name,
    BallRigidRuntimeWorldBodySet2D* out_body_set);
bool ball_rigid_runtime_world_body_set_write_summary(
    const BallRigidRuntimeWorldBodySet2D* body_set,
    char* buffer,
    size_t buffer_size);

bool ball_rigid_runtime_world_response_summary_init(
    const char* set_name,
    BallRigidRuntimeWorldResponseSummary2D* out_summary);
bool ball_rigid_runtime_world_response_write_summary(
    const BallRigidRuntimeWorldResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);

#endif
