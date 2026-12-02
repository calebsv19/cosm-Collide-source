#ifndef BALL_BOUNCE_RIGID_RANDOM_SCENE_RESTING_AUDIT_2D_H
#define BALL_BOUNCE_RIGID_RANDOM_SCENE_RESTING_AUDIT_2D_H

#include <stdbool.h>
#include <stddef.h>

enum {
    BALL_RIGID_RANDOM_SCENE_RESTING_AUDIT_MAX_FIXTURES = 6
};

typedef struct BallRigidRandomSceneRestingFixtureAudit2D {
    const char* fixture_name;
    int ready;
    int expected_two_point;
    int exact_manifold;
    int exact_contact_points;
    int two_point_manifold;
    int runtime_proxy;
    int runtime_contact_points;
    int response_points_used;
    int bounded;
    double penetration_m;
    double post_overlap_m;
    double angular_drift_rad;
    const char* classification;
} BallRigidRandomSceneRestingFixtureAudit2D;

typedef struct BallRigidRandomSceneRestingAuditSummary2D {
    int fixture_count;
    int ready_count;
    int exact_manifold_count;
    int proxy_manifold_count;
    int two_point_expected_count;
    int two_point_manifold_count;
    int bounded_count;
    int response_reduced_count;
    double max_post_overlap_m;
    double max_angular_drift_rad;
    const char* dominant_issue;
    BallRigidRandomSceneRestingFixtureAudit2D fixtures[BALL_RIGID_RANDOM_SCENE_RESTING_AUDIT_MAX_FIXTURES];
} BallRigidRandomSceneRestingAuditSummary2D;

typedef struct BallRigidRandomSceneRestingSolverFixture2D {
    const char* fixture_name;
    int ready;
    int exact_contact_points;
    int solver_contact_points;
    int two_point_consumed;
    int cache_recorded;
    int warm_started;
    int restitution_suppressed;
    int split_position_correction;
    int static_tangent_hold;
    int sleep_eligible;
    double baseline_post_overlap_m;
    double solver_post_overlap_m;
    double baseline_angular_drift_rad;
    double solver_angular_drift_rad;
    double normal_impulse_kg_mps;
    double tangent_hold_impulse_kg_mps;
    int overlap_improved;
    int angular_drift_reduced;
} BallRigidRandomSceneRestingSolverFixture2D;

typedef struct BallRigidRandomSceneRestingSolverSummary2D {
    int fixture_count;
    int ready_count;
    int cache_pair_count;
    int warm_started_count;
    int two_point_available_count;
    int two_point_consumed_count;
    int restitution_suppressed_count;
    int split_position_correction_count;
    int static_tangent_hold_count;
    int sleep_eligible_count;
    int overlap_improved_count;
    int angular_drift_reduced_count;
    double max_solver_post_overlap_m;
    double max_solver_angular_drift_rad;
    double max_tangent_hold_impulse_kg_mps;
    const char* runtime_scope;
    BallRigidRandomSceneRestingSolverFixture2D fixtures[BALL_RIGID_RANDOM_SCENE_RESTING_AUDIT_MAX_FIXTURES];
} BallRigidRandomSceneRestingSolverSummary2D;

bool ball_rigid_random_scene_resting_audit_summary_init(
    BallRigidRandomSceneRestingAuditSummary2D* out_summary);

bool ball_rigid_random_scene_resting_solver_summary_init(
    BallRigidRandomSceneRestingSolverSummary2D* out_summary);

bool ball_rigid_random_scene_resting_audit_fixture_write(
    const BallRigidRandomSceneRestingFixtureAudit2D* fixture,
    char* buffer,
    size_t buffer_size);

bool ball_rigid_random_scene_resting_audit_summary_write(
    const BallRigidRandomSceneRestingAuditSummary2D* summary,
    char* buffer,
    size_t buffer_size);

bool ball_rigid_random_scene_resting_solver_fixture_write(
    const BallRigidRandomSceneRestingSolverFixture2D* fixture,
    char* buffer,
    size_t buffer_size);

bool ball_rigid_random_scene_resting_solver_summary_write(
    const BallRigidRandomSceneRestingSolverSummary2D* summary,
    char* buffer,
    size_t buffer_size);

#endif
