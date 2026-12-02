#ifndef BALL_BOUNCE_RIGID_CONTACT_SOLVER_2D_H
#define BALL_BOUNCE_RIGID_CONTACT_SOLVER_2D_H

#include <stdbool.h>

#include "physics/collision2d/collision_manifold_2d.h"
#include "physics/rigid2d/rigid_body_2d.h"

enum {
    BALL_RIGID_CONTACT_SOLVER_MAX_CONTACTS_2D = 32,
    BALL_RIGID_CONTACT_SOLVER_MAX_POINTS_2D = 64
};

typedef struct BallRigidContactSolverConfig2D {
    int velocity_iterations;
    int position_iterations;
    double position_slop_m;
    double restitution_threshold_mps;
} BallRigidContactSolverConfig2D;

typedef struct BallRigidContactVelocityPointSummary2D {
    int body_a_id;
    int body_b_id;
    int point_index;
    BallCollisionVec2 contact_point_m;
    BallCollisionVec2 r_a_m;
    BallCollisionVec2 r_b_m;
    double normal_mass;
    double tangent_mass;
    double velocity_bias;
    int restitution_suppressed;
    double cached_normal_impulse;
    double cached_tangent_impulse;
    double applied_normal_impulse;
    double applied_tangent_impulse;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double tangent_speed_before_mps;
    double tangent_speed_after_mps;
} BallRigidContactVelocityPointSummary2D;

typedef struct BallRigidContactVelocitySolveSummary2D {
    int contact_count;
    int point_count;
    int velocity_iterations;
    int prepared_constraints;
    int warm_started_points;
    int normal_impulse_points;
    int tangent_impulse_points;
    int friction_clamp_count;
    int angular_velocity_changed_bodies;
    int manual_angular_edits;
    int position_corrections;
    int restitution_bias_points;
    int restitution_suppressed_points;
    double restitution_coefficient;
    double restitution_threshold_mps;
    double friction_coefficient;
    double total_normal_impulse_kg_mps;
    double total_abs_tangent_impulse_kg_mps;
    BallRigidContactVelocityPointSummary2D points[BALL_RIGID_CONTACT_SOLVER_MAX_POINTS_2D];
} BallRigidContactVelocitySolveSummary2D;

typedef struct BallRigidContactPositionCorrectionSummary2D {
    int contact_count;
    int point_count;
    int position_iterations;
    int prepared_constraints;
    int corrected_contacts;
    int correction_events;
    int manual_velocity_edits;
    int angular_position_edits;
    double position_slop_m;
    double max_depth_before_m;
    double max_depth_after_m;
    double total_linear_correction_m;
} BallRigidContactPositionCorrectionSummary2D;

BallRigidContactSolverConfig2D ball_rigid_contact_solver_config_default(void);

bool ball_rigid_contact_solver_solve_velocity(
    BallRigidBody2D* bodies,
    int body_count,
    const BallContactManifold2D* contacts,
    int contact_count,
    BallRigidContactSolverConfig2D config,
    double restitution_coefficient,
    double friction_coefficient,
    BallRigidContactVelocitySolveSummary2D* out_summary);

bool ball_rigid_contact_solver_solve_position(
    BallRigidBody2D* bodies,
    int body_count,
    const BallContactManifold2D* contacts,
    int contact_count,
    BallRigidContactSolverConfig2D config,
    BallRigidContactPositionCorrectionSummary2D* out_summary);

#endif
