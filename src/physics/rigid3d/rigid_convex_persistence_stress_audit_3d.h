#ifndef BALL_BOUNCE_RIGID_CONVEX_PERSISTENCE_STRESS_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_PERSISTENCE_STRESS_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>

typedef enum BallRigid3DConvexPersistenceStressFailureStage {
    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_PROFILE,
    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_FIXTURE,
    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_WORLD_STEP,
    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_CONSTRAINT_SET,
    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_WARM_START,
    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_EXPIRY_ISOLATION,
    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_SCALE_ISOLATION,
    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_STALE_BINDING,
    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_REGISTRATION_ORDER,
    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_RESPONSE,
    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_CHURN
} BallRigid3DConvexPersistenceStressFailureStage;

typedef struct BallRigid3DConvexPersistenceStressAuditSummary {
    const char* profile_name;
    const char* coordinate_system;
    int frames_per_order;
    int order_variants;
    int bodies_per_world;
    int simultaneous_pairs;
    int world_steps;
    int constraints_solved;
    int manifold_points;
    int eligible_warm_pair_frames;
    int warm_pair_frames;
    int exact_cache_matches;
    int anchor_cache_matches;
    int new_cache_points;
    int expiry_events;
    int reentry_events;
    int scale_reset_events;
    int expiry_isolation_checks;
    int scale_isolation_checks;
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
    BallRigid3DConvexPersistenceStressFailureStage first_failure_stage;
    int first_failure_order;
    int first_failure_pair;
    int first_failure_frame;
} BallRigid3DConvexPersistenceStressAuditSummary;

const char* ball_rigid3d_convex_persistence_stress_failure_stage_name(
    BallRigid3DConvexPersistenceStressFailureStage stage);
bool ball_rigid3d_convex_persistence_stress_audit_run(
    const char* profile_name,
    BallRigid3DConvexPersistenceStressAuditSummary* out_summary);
bool ball_rigid3d_convex_persistence_stress_audit_summary_validate(
    const BallRigid3DConvexPersistenceStressAuditSummary* summary);
bool ball_rigid3d_convex_persistence_stress_audit_summary_write(
    const BallRigid3DConvexPersistenceStressAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
