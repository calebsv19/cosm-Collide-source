#ifndef BALL_BOUNCE_RIGID_POLYTOPE_MANIFOLD_PERSISTENCE_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_POLYTOPE_MANIFOLD_PERSISTENCE_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>

typedef enum BallRigid3DPolytopePersistenceFailureStage {
    BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_NONE = 0,
    BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_PROFILE,
    BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_FIXTURE,
    BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_GENERATION,
    BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_CACHE,
    BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_OWNERSHIP,
    BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_WARM_START,
    BALL_RIGID3D_POLYTOPE_PERSISTENCE_FAILURE_RESPONSE
} BallRigid3DPolytopePersistenceFailureStage;

typedef struct BallRigid3DPolytopePersistenceAuditSummary {
    const char* profile_name;
    int synthetic_frames;
    int temporal_frames;
    int generated_manifolds;
    int face_manifolds;
    int edge_manifolds;
    int feature_transitions;
    int exact_matches;
    int anchor_matches;
    int new_points;
    int warm_started_points;
    int swapped_frames;
    int face_family_transfers;
    int ownership_isolations;
    int reduction_transitions;
    int reduction_retained_points;
    int stale_binding_rejections;
    int deterministic_replays;
    double maximum_linear_response_error_mps;
    double maximum_angular_speed_radps;
    int failures;
    BallRigid3DPolytopePersistenceFailureStage first_failure_stage;
    int first_failure_frame;
} BallRigid3DPolytopePersistenceAuditSummary;

const char* ball_rigid3d_polytope_persistence_failure_stage_name(
    BallRigid3DPolytopePersistenceFailureStage stage);
bool ball_rigid3d_polytope_persistence_audit_run(
    const char* profile_name,
    BallRigid3DPolytopePersistenceAuditSummary* out_summary);
bool ball_rigid3d_polytope_persistence_audit_summary_validate(
    const BallRigid3DPolytopePersistenceAuditSummary* summary);
bool ball_rigid3d_polytope_persistence_audit_summary_write(
    const BallRigid3DPolytopePersistenceAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
