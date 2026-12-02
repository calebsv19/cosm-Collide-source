#ifndef BALL_BOUNCE_RIGID_CONTACT_BEHAVIOR_DIAGNOSTICS_2D_H
#define BALL_BOUNCE_RIGID_CONTACT_BEHAVIOR_DIAGNOSTICS_2D_H

#include <stdbool.h>

#include "physics/rigid2d/rigid_contact_solver_2d.h"

struct BallRigidContactWorldCollectionSummary2D;
struct BallRigidContactSleepClassificationSummary2D;

enum {
    BALL_RIGID_CONTACT_BEHAVIOR_DIAGNOSTIC_MAX_CASES_2D = 8
};

typedef struct BallRigidContactBehaviorDiagnosticCase2D {
    const char* name;
    const char* issue;
    const char* next_action;
    int body_a_id;
    int body_b_id;
    int contact_points;
    int proxy_contact;
    int restitution_bias_missing;
    int restitution_suppressed;
    int friction_clamped;
    int linear_only_correction;
    int sleep_eligible;
    double normal_speed_before_mps;
    double normal_speed_after_mps;
    double restitution_bias_mps;
    double applied_normal_impulse_kg_mps;
    double tangent_speed_before_mps;
    double tangent_speed_after_mps;
    double applied_tangent_impulse_kg_mps;
    double coulomb_limit_kg_mps;
} BallRigidContactBehaviorDiagnosticCase2D;

typedef struct BallRigidContactBehaviorDiagnostics2D {
    int case_count;
    int floor_impact_no_bounce;
    int restitution_bias_missing_points;
    int low_speed_restitution_suppressed_points;
    int friction_clamp_cases;
    int proxy_contact_cases;
    int two_point_support_cases;
    int one_point_awake_cases;
    int linear_only_position_correction;
    int angular_position_correction_missing;
    int sleep_hides_solver_errors;
    BallRigidContactBehaviorDiagnosticCase2D cases[BALL_RIGID_CONTACT_BEHAVIOR_DIAGNOSTIC_MAX_CASES_2D];
} BallRigidContactBehaviorDiagnostics2D;

bool ball_rigid_contact_behavior_diagnostics_init(
    const struct BallRigidContactWorldCollectionSummary2D* collection,
    const BallRigidContactVelocitySolveSummary2D* velocity_summary,
    const BallRigidContactPositionCorrectionSummary2D* position_summary,
    const struct BallRigidContactSleepClassificationSummary2D* sleep_summary,
    BallRigidContactBehaviorDiagnostics2D* out_diagnostics);

#endif
