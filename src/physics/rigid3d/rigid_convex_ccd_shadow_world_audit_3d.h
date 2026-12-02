#ifndef BALL_BOUNCE_RIGID_CONVEX_CCD_SHADOW_WORLD_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CCD_SHADOW_WORLD_AUDIT_3D_H

#include <stdbool.h>

typedef struct BallRigid3DConvexCcdShadowWorldAuditSummary {
    int world_runs;
    int body_count;
    int unordered_pairs;
    int static_pair_skips;
    int evaluated_pairs;
    int ccd_required;
    int cast_attempts;
    int discrete_only;
    int no_hits;
    int initial_contacts;
    int toi_contacts;
    int fallbacks;
    int endpoint_contacts;
    int endpoint_misses_recovered;
    int manifold_events;
    int direct_pair_matches;
    int reordered_pair_matches;
    int stable_order_checks;
    int earliest_contact_checks;
    int earliest_manifold_checks;
    int capacity_runs;
    int capacity_body_count;
    int capacity_pairs;
    int capacity_order_checks;
    int immutability_checks;
    int momentum_checks;
    int kinetic_energy_checks;
    int invalid_injections;
    int atomic_diagnostics;
    double maximum_state_mutation;
    double maximum_momentum_mutation_kg_mps;
    double maximum_kinetic_energy_mutation_j;
    int failures;
} BallRigid3DConvexCcdShadowWorldAuditSummary;

bool ball_rigid3d_convex_ccd_shadow_world_audit_run(
    BallRigid3DConvexCcdShadowWorldAuditSummary* out_summary);
bool ball_rigid3d_convex_ccd_shadow_world_audit_summary_validate(
    const BallRigid3DConvexCcdShadowWorldAuditSummary* summary);

#endif
