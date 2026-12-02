#ifndef BALL_BOUNCE_RIGID_CONVEX_CCD_SHADOW_AUDIT_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CCD_SHADOW_AUDIT_3D_H

#include "physics/rigid3d/rigid_convex_ccd_shadow_world_audit_3d.h"

#include <stdbool.h>
#include <stddef.h>

typedef enum BallRigid3DConvexCcdShadowAuditFailureStage {
    BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_PROFILE,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_FIXTURE,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_QUERY,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_KIND,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_ORACLE,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_MANIFOLD,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_IMMUTABILITY,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_DIAGNOSTIC,
    BALL_RIGID3D_CONVEX_CCD_SHADOW_AUDIT_FAILURE_WORLD
} BallRigid3DConvexCcdShadowAuditFailureStage;

typedef struct BallRigid3DConvexCcdShadowAuditSummary {
    const char* profile_name;
    int fixture_count;
    int shadow_queries;
    int ccd_required;
    int cast_attempts;
    int toi_contacts;
    int endpoint_misses_recovered;
    int endpoint_contacts;
    int endpoint_manifolds;
    int toi_manifolds;
    int toi_manifold_points;
    int discrete_only;
    int no_hits;
    int initial_contacts;
    int fallbacks;
    int rotation_fallbacks;
    int rotational_casts;
    int oracle_comparisons;
    int oracle_matches;
    int normal_checks;
    int witness_checks;
    int immutability_checks;
    int momentum_checks;
    int kinetic_energy_checks;
    int invalid_injections;
    int atomic_diagnostics;
    int forced_cast_iteration_fallbacks;
    int forced_distance_iteration_fallbacks;
    int forced_probe_exhausted_fallbacks;
    int maximum_probe_iterations;
    double maximum_probe_advance_fraction;
    double maximum_toi_error;
    double minimum_normal_alignment;
    double maximum_normal_witness_offset_m;
    double maximum_state_mutation;
    double maximum_momentum_mutation_kg_mps;
    double maximum_kinetic_energy_mutation_j;
    BallRigid3DConvexCcdShadowWorldAuditSummary world;
    int failures;
    BallRigid3DConvexCcdShadowAuditFailureStage first_failure_stage;
    int first_failure_fixture;
} BallRigid3DConvexCcdShadowAuditSummary;

const char* ball_rigid3d_convex_ccd_shadow_audit_failure_stage_name(
    BallRigid3DConvexCcdShadowAuditFailureStage stage);
bool ball_rigid3d_convex_ccd_shadow_audit_run(
    const char* profile_name,
    BallRigid3DConvexCcdShadowAuditSummary* out_summary);
bool ball_rigid3d_convex_ccd_shadow_audit_summary_validate(
    const BallRigid3DConvexCcdShadowAuditSummary* summary);
bool ball_rigid3d_convex_ccd_shadow_audit_summary_write(
    const BallRigid3DConvexCcdShadowAuditSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
