#ifndef BALL_BOUNCE_RIGID_MIXED_CONVEX_PERSISTENCE_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_MIXED_CONVEX_PERSISTENCE_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum BallRigid3DMixedConvexPersistenceFailureStage {
    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_NONE = 0,
    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_PROFILE,
    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_FIXTURE,
    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_WORLD_PREPARE,
    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_CONSTRAINT_SET,
    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_WORLD_SOLVE,
    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_OWNERSHIP,
    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_WARM_START,
    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_EXPIRY_ISOLATION,
    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_SCALE_ISOLATION,
    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_STALE_BINDING,
    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_REGISTRATION_ORDER,
    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_RESPONSE,
    BALL_RIGID3D_MIXED_PERSISTENCE_FAILURE_CHURN
} BallRigid3DMixedConvexPersistenceFailureStage;

typedef struct BallRigid3DMixedConvexPersistenceAuditSummary {
    const char* profile_name;
    uint64_t fixture_seed;
    int frames_per_order;
    int order_variants;
    int bodies_per_world;
    int simultaneous_pairs;
    int world_steps;
    int constraints_solved;
    int manifold_points;
    int sphere_pair_frames;
    int box_wedge_frames;
    int wedge_beveled_frames;
    int beveled_box_frames;
    int face_manifolds;
    int edge_manifolds;
    int fallback_manifolds;
    int feature_transitions;
    int family_transitions;
    int ownership_isolations;
    int ownership_leaks;
    int eligible_warm_pair_frames;
    int warm_pair_frames;
    int exact_cache_matches;
    int anchor_cache_matches;
    int new_cache_points;
    int expiry_events;
    int reentry_events;
    int scale_reset_events;
    int lifecycle_isolation_checks;
    int stale_expiry_binding_rejections;
    int stale_scale_binding_rejections;
    int registration_order_checks;
    int finite_response_checks;
    double warm_pair_retention_ratio;
    double anchor_churn_ratio;
    double minimum_contact_anchor_scale;
    double maximum_contact_anchor_scale;
    double maximum_normalized_penetration;
    double maximum_linear_speed_mps;
    double maximum_angular_speed_radps;
    double maximum_registration_state_delta;
    int failures;
    BallRigid3DMixedConvexPersistenceFailureStage first_failure_stage;
    int first_failure_order;
    int first_failure_pair;
    int first_failure_frame;
} BallRigid3DMixedConvexPersistenceAuditSummary;

const char* ball_rigid3d_mixed_convex_persistence_failure_stage_name(
    BallRigid3DMixedConvexPersistenceFailureStage stage);
bool ball_rigid3d_mixed_convex_persistence_audit_run(
    const char* profile_name,
    BallRigid3DMixedConvexPersistenceAuditSummary* out_summary);
bool ball_rigid3d_mixed_convex_persistence_audit_summary_validate(
    const BallRigid3DMixedConvexPersistenceAuditSummary* summary);
bool ball_rigid3d_mixed_convex_persistence_audit_summary_write(
    const BallRigid3DMixedConvexPersistenceAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
