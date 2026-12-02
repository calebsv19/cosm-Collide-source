#ifndef BALL_BOUNCE_RIGID_CONVEX_MULTIBODY_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_MULTIBODY_AUDIT_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_convex_constraint_world_3d.h"

typedef enum BallRigid3DConvexMultibodyAuditFailureStage {
    BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_PROFILE,
    BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_FIXTURE,
    BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_INTEGRATION,
    BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_WORLD,
    BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_BODY_STATE,
    BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_CONTACT_GRAPH,
    BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_RESIDUAL_PENETRATION,
    BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_ENERGY,
    BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_CONTAINMENT,
    BALL_RIGID3D_CONVEX_MULTIBODY_AUDIT_FAILURE_ORDER_PARITY
} BallRigid3DConvexMultibodyAuditFailureStage;

typedef struct BallRigid3DConvexMultibodyAuditSummary {
    const char* profile_name;
    const char* coordinate_system;
    int scenario_families;
    int scale_variants;
    int order_variants;
    int runs;
    int frames;
    int world_steps;
    int finite_state_checks;
    int energy_checks;
    int containment_checks;
    int residual_penetration_checks;
    int order_parity_checks;
    int contact_frames;
    int simultaneous_contact_frames;
    int anchored_contact_frames;
    int dynamic_pair_contact_frames;
    int warm_started_frames;
    int high_degree_frames;
    int stack_runs_exercised;
    int corner_runs_exercised;
    int cascade_runs_exercised;
    int maximum_constraints;
    int maximum_constraints_per_body;
    int maximum_constraint_islands;
    double maximum_penetration_depth_m;
    double maximum_residual_penetration_m;
    double maximum_linear_speed_mps;
    double maximum_angular_speed_radps;
    double maximum_cascade_terminal_speed_mps;
    double maximum_energy_ratio;
    double minimum_floor_margin_m;
    double minimum_wall_margin_m;
    double maximum_order_state_error;
    int failures;
    BallRigid3DConvexMultibodyAuditFailureStage first_failure_stage;
    BallRigid3DConvexWorldFailureKind first_world_failure;
    int first_failure_scenario;
    int first_failure_scale;
    int first_failure_order;
    int first_failure_frame;
} BallRigid3DConvexMultibodyAuditSummary;

const char* ball_rigid3d_convex_multibody_audit_failure_stage_name(
    BallRigid3DConvexMultibodyAuditFailureStage stage);
bool ball_rigid3d_convex_multibody_audit_summary_validate(
    const BallRigid3DConvexMultibodyAuditSummary* summary);
bool ball_rigid3d_convex_multibody_audit_run(
    const char* profile_name,
    BallRigid3DConvexMultibodyAuditSummary* out_summary);
bool ball_rigid3d_convex_multibody_audit_summary_write(
    const BallRigid3DConvexMultibodyAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
