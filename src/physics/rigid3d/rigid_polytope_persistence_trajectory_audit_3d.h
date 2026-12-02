#ifndef BALL_BOUNCE_RIGID_POLYTOPE_PERSISTENCE_TRAJECTORY_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_POLYTOPE_PERSISTENCE_TRAJECTORY_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum BallRigid3DPolytopeTrajectoryFailureStage {
    BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_NONE = 0,
    BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_PROFILE,
    BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_FIXTURE,
    BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_GENERATION,
    BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_CACHE,
    BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_OWNERSHIP,
    BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_PAIR_SCALE,
    BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_WARM_START,
    BALL_RIGID3D_POLYTOPE_TRAJECTORY_FAILURE_RESPONSE
} BallRigid3DPolytopeTrajectoryFailureStage;

typedef struct BallRigid3DPolytopeTrajectoryAuditSummary {
    const char* profile_name;
    uint64_t master_seed;
    int pair_families;
    int scales;
    int order_variants;
    int frames_per_trajectory;
    int trajectories;
    int generated_manifolds;
    int face_manifolds;
    int edge_manifolds;
    int feature_transitions;
    int exact_matches;
    int anchor_matches;
    int new_points;
    int warm_started_points;
    int ownership_transitions;
    int ownership_isolations;
    int anchor_retention_checks;
    int finite_response_checks;
    int deterministic_replays;
    int mixed_scale_pairs;
    int small_overmatch_rejections;
    int unit_scale_retentions;
    int large_scale_retentions;
    int scale_change_resets;
    int stale_scale_binding_rejections;
    double minimum_retention_ratio;
    double maximum_normalized_anchor_motion;
    double maximum_linear_response_error_mps;
    double maximum_angular_speed_radps;
    int failures;
    BallRigid3DPolytopeTrajectoryFailureStage first_failure_stage;
    uint64_t first_failure_seed;
    int first_failure_pair;
    int first_failure_scale;
    int first_failure_order;
    int first_failure_frame;
} BallRigid3DPolytopeTrajectoryAuditSummary;

const char* ball_rigid3d_polytope_trajectory_failure_stage_name(
    BallRigid3DPolytopeTrajectoryFailureStage stage);
bool ball_rigid3d_polytope_trajectory_audit_run(
    const char* profile_name,
    BallRigid3DPolytopeTrajectoryAuditSummary* out_summary);
bool ball_rigid3d_polytope_trajectory_audit_summary_validate(
    const BallRigid3DPolytopeTrajectoryAuditSummary* summary);
bool ball_rigid3d_polytope_trajectory_audit_summary_write(
    const BallRigid3DPolytopeTrajectoryAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
