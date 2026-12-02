#ifndef BALL_BOUNCE_RIGID_PAIR_RESPONSE_2D_H
#define BALL_BOUNCE_RIGID_PAIR_RESPONSE_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision2d/collision_manifold_2d.h"
#include "physics/rigid2d/rigid_body_2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"

typedef struct BallRigidPairResponseTolerances2D {
    double linear_momentum_tolerance_kg_mps;
    double angular_momentum_tolerance_kg_m2ps;
    double energy_ratio_min;
    double energy_ratio_max;
    double separation_slop_m;
} BallRigidPairResponseTolerances2D;

typedef struct BallRigidPairResponseSummary2D {
    const char* fixture_name;
    BallRigidPairResponseTolerances2D tolerances;
    BallRigidSolverConfig2D solver_config;
    bool has_compound_context;
    int compound_body_id;
    int compound_part_count;
    int selected_part_index;
    BallCollisionShapeKind2D selected_part_shape_kind;
    BallCollisionVec2 compound_center_of_mass_local_m;
    double compound_area_m2;
    double compound_mass_kg;
    double compound_inertia_kg_m2;
    BallRigidBody2D body_a_pre;
    BallRigidBody2D body_b_pre;
    BallRigidBody2D body_a_post;
    BallRigidBody2D body_b_post;
    BallContactManifold2D contact;
    BallRigidSolverResult2D solver_result;
    BallCollisionVec2 linear_momentum_pre_kg_mps;
    BallCollisionVec2 linear_momentum_post_kg_mps;
    double linear_momentum_drift_kg_mps;
    double angular_momentum_pre_kg_m2ps;
    double angular_momentum_post_kg_m2ps;
    double angular_momentum_drift_kg_m2ps;
    double kinetic_energy_pre_j;
    double kinetic_energy_post_j;
    double kinetic_energy_ratio;
    double normal_speed_after_mps;
    double restitution_measured;
    double post_separation_m;
    bool penetration_reduced;
    bool separating_velocity;
    bool linear_momentum_within_tolerance;
    bool angular_momentum_within_tolerance;
    bool kinetic_energy_within_tolerance;
} BallRigidPairResponseSummary2D;

typedef BallRigidPairResponseSummary2D BallRigidPairCircleResponseSummary2D;
typedef BallRigidPairResponseSummary2D BallRigidPairSquareResponseSummary2D;
typedef BallRigidPairResponseSummary2D BallRigidPairHexResponseSummary2D;
typedef BallRigidPairResponseSummary2D BallRigidPairCompoundResponseSummary2D;

BallRigidPairResponseTolerances2D ball_rigid_pair_response_tolerances_default(void);

bool ball_rigid_pair_circle_response_summary_init(BallRigidPairCircleResponseSummary2D* out_summary);
bool ball_rigid_pair_square_response_summary_init(BallRigidPairSquareResponseSummary2D* out_summary);
bool ball_rigid_pair_hex_response_summary_init(BallRigidPairHexResponseSummary2D* out_summary);
bool ball_rigid_pair_compound_response_summary_init(BallRigidPairCompoundResponseSummary2D* out_summary);

bool ball_rigid_pair_circle_response_write_summary(
    const BallRigidPairCircleResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_pair_square_response_write_summary(
    const BallRigidPairSquareResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_pair_hex_response_write_summary(
    const BallRigidPairHexResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);
bool ball_rigid_pair_compound_response_write_summary(
    const BallRigidPairCompoundResponseSummary2D* summary,
    char* buffer,
    size_t buffer_size);

#endif
