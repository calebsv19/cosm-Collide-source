#ifndef BALL_BOUNCE_RIGID_CONVEX_MANIFOLD_SOLVER_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_MANIFOLD_SOLVER_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid3d/rigid_convex_contact_cache_3d.h"

typedef struct BallRigid3DConvexManifoldSolverConfig {
    int velocity_iterations;
    double restitution;
    double restitution_velocity_threshold_mps;
    double warm_start_factor;
    /* Pair-local multiplier for persistent anchor matching; 1.0 preserves the
     * canonical one-meter behavior for direct/legacy solver callers. */
    double contact_anchor_scale;
    bool enable_friction;
    double friction_coefficient;
    double tangent_speed_epsilon_mps;
    double position_slop_m;
    double position_correction_fraction;
    double max_position_correction_m;
    bool enable_angular_position_correction;
    double max_angular_position_correction_rad;
} BallRigid3DConvexManifoldSolverConfig;

typedef struct BallRigid3DContactNormalRelease {
    unsigned samples;
    /* Positive means separation along the manifold normal. */
    double before_mps;
    double after_mps;
} BallRigid3DContactNormalRelease;

/* Keep the least separating loaded point and its pre-impulse velocity. */
static inline void ball_rigid3d_merge_contact_normal_release(
    BallRigid3DContactNormalRelease *total, BallRigid3DContactNormalRelease sample) {
    if (!sample.samples) return;
    if (!total->samples || sample.after_mps < total->after_mps) {
        total->before_mps = sample.before_mps;
        total->after_mps = sample.after_mps;
    }
    total->samples += sample.samples;
}

typedef struct BallRigid3DConvexManifoldSolverResult {
    bool response_applied;
    bool friction_applied;
    bool correction_applied;
    bool angular_correction_applied;
    bool cache_scale_reset;
    int point_count;
    int velocity_iterations;
    int exact_cache_matches;
    int anchor_cache_matches;
    int new_cache_points;
    int warm_started_points;
    int warm_started_tangent_points;
    int tangent_constraint_points;
    int sticking_points;
    int sliding_points;
    int friction_clamped_points;
    double warm_started_impulse_kg_mps;
    double solved_impulse_kg_mps;
    double warm_started_tangent_impulse_kg_mps;
    double solved_tangent_impulse_kg_mps;
    double accumulated_tangent_impulse_kg_mps;
    double max_closing_speed_before_mps;
    double max_closing_speed_after_mps;
    BallRigid3DContactNormalRelease normal_release;
    double max_tangent_speed_before_mps;
    double max_tangent_speed_after_mps;
    double max_friction_limit_kg_mps;
    double max_friction_cone_utilization;
    double max_penetration_depth_m;
    double position_correction_m;
    double contact_anchor_scale;
} BallRigid3DConvexManifoldSolverResult;

typedef struct BallRigid3DConvexPreparedPoint {
    BallCollisionVec3 point_m;
    BallCollisionVec3 r_a;
    BallCollisionVec3 r_b;
    double effective_mass;
    double target_closing_speed;
    double initial_closing_speed;
    double accumulated_impulse;
    BallCollisionVec3 tangent_1;
    BallCollisionVec3 tangent_2;
    double tangent_k11;
    double tangent_k12;
    double tangent_k22;
    BallCollisionVec3 accumulated_tangent_impulse;
    bool warm_start_pending;
    bool friction_clamped;
} BallRigid3DConvexPreparedPoint;

/* Prepared solver state keeps restitution targets and accumulated impulses
 * stable while a world owner interleaves multiple manifold constraints. */
typedef struct BallRigid3DConvexPreparedManifold {
    bool prepared;
    bool warm_start_applied;
    bool finished;
    BallRigidBody3D* body_a;
    BallRigidBody3D* body_b;
    BallRigid3DContactCache* cache;
    unsigned long frame;
    BallCollisionVec3 normal_from_a_to_b;
    BallRigid3DContactCacheBinding binding;
    BallRigid3DConvexManifoldSolverConfig config;
    BallRigid3DConvexManifoldSolverResult result;
    BallRigid3DConvexPreparedPoint points[BALL_CONVEX_MANIFOLD_3D_MAX_POINTS];
} BallRigid3DConvexPreparedManifold;

typedef enum BallRigid3DConvexSolverPrepareFailure {
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_INVALID_ARGUMENT,
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_BODY_IDENTITY,
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_BODY_A,
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_BODY_B,
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_STATIC_PAIR,
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_MANIFOLD,
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_CONFIG,
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_NORMAL,
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_CACHE_BIND,
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_NORMAL_MASS,
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_TANGENT_BASIS,
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_TANGENT_MASS,
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_CACHE_CLAIM,
    BALL_RIGID3D_CONVEX_SOLVER_PREPARE_FAILURE_FINAL_STATE
} BallRigid3DConvexSolverPrepareFailure;

BallRigid3DConvexManifoldSolverConfig ball_rigid3d_convex_manifold_solver_default_config(void);
bool ball_rigid3d_convex_manifold_solver_config_validate(
    const BallRigid3DConvexManifoldSolverConfig* config);
bool ball_rigid3d_convex_manifold_solver_prepare(
    BallRigidBody3D* body_a,
    BallRigidBody3D* body_b,
    const BallConvexSupportManifold3D* manifold,
    BallRigid3DContactCache* cache,
    unsigned long frame,
    const BallRigid3DConvexManifoldSolverConfig* config,
    BallRigid3DConvexPreparedManifold* out_prepared);
bool ball_rigid3d_convex_manifold_solver_prepare_diagnostic(
    BallRigidBody3D* body_a,
    BallRigidBody3D* body_b,
    const BallConvexSupportManifold3D* manifold,
    BallRigid3DContactCache* cache,
    unsigned long frame,
    const BallRigid3DConvexManifoldSolverConfig* config,
    BallRigid3DConvexPreparedManifold* out_prepared,
    BallRigid3DConvexSolverPrepareFailure* out_failure);
const char* ball_rigid3d_convex_solver_prepare_failure_name(
    BallRigid3DConvexSolverPrepareFailure failure);
bool ball_rigid3d_convex_manifold_solver_apply_warm_start(
    BallRigid3DConvexPreparedManifold* prepared);
bool ball_rigid3d_convex_manifold_solver_iterate(
    BallRigid3DConvexPreparedManifold* prepared);
/* Opt-in world solve for cold-started coupled single-point contacts. Multipoint manifolds
 * are unsupported and refused before mutation. All manifolds must
 * be freshly prepared, warm-start-applied with warm_start_factor=0, distinct,
 * and have the same positive
 * iteration budget. Consumes exactly that budget; caller then checks world
 * residuals/geometry/energy before finish/commit. No convergence guarantee or
 * extra sweeps. Uses depth-one safeguarded projected Anderson acceleration and
 * applies every nonzero impulse update. Legacy iterate/solve behavior is unchanged.
 * Allocates O(total points + manifolds) temporary storage. Invalid arguments or
 * allocation failure preserve state. A numerical failure may leave partial work;
 * the world owner must solve transactionally and discard it on refusal. */
bool ball_rigid3d_convex_manifold_solver_solve_coupled_points(
    BallRigid3DConvexPreparedManifold* const* manifolds, size_t count);
bool ball_rigid3d_convex_manifold_solver_finish(
    BallRigid3DConvexPreparedManifold* prepared,
    BallRigid3DConvexManifoldSolverResult* out_result);
bool ball_rigid3d_solve_convex_manifold(
    BallRigidBody3D* body_a,
    BallRigidBody3D* body_b,
    const BallConvexSupportManifold3D* manifold,
    BallRigid3DContactCache* cache,
    unsigned long frame,
    const BallRigid3DConvexManifoldSolverConfig* config,
    BallRigid3DConvexManifoldSolverResult* out_result);
bool ball_rigid3d_convex_manifold_solver_result_write(
    const BallRigid3DConvexManifoldSolverResult* result, char* buffer, size_t buffer_size);

/* Declines unsupported patches without changing bodies or prepared state. */
bool ball_rigid3d_convex_manifold_solver_elastic_patch_pair(
    BallRigid3DConvexPreparedManifold *a, BallRigid3DConvexPreparedManifold *b);

#endif
