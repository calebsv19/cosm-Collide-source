#ifndef BALL_BOUNCE_RIGID_CONVEX_CONSTRAINT_WORLD_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CONSTRAINT_WORLD_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision3d/collision_convex_broadphase_3d.h"
#include "physics/rigid3d/rigid_convex_manifold_solver_3d.h"

enum {
    BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES =
        BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PROXIES,
    BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS =
        BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PAIRS
};

_Static_assert(
    BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS >= BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS,
    "contact cache must cover every supported convex-world pair");

typedef struct BallRigid3DConvexWorldBodyRef {
    BallRigidBody3D* body;
    /* Optional exact hull geometry; NULL selects the body's sphere/box shape. */
    const BallCollisionConvexHull3D* hull;
} BallRigid3DConvexWorldBodyRef;

typedef struct BallRigid3DConvexWorldConfig {
    int solve_passes;
    int penetration_direction_limit;
    double minimum_penetration_depth_m;
    double broadphase_aabb_padding_m;
    int broadphase_pair_capacity;
    bool combine_body_materials;
    BallRigid3DConvexManifoldSolverConfig pair_solver;
} BallRigid3DConvexWorldConfig;

typedef enum BallRigid3DConvexWorldFailureKind {
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE = 0,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_INVALID_STATE,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_INVALID_CONFIG,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_INVALID_WORLD,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_FRAME_ORDER,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_SHAPE_BUILD,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_BROADPHASE_BUILD,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_BROADPHASE_CAPACITY,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_PENETRATION_QUERY,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_PENETRATION_ITERATION_LIMIT,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_PENETRATION_KIND,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_MANIFOLD_BUILD,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_CONSTRAINT_CAPACITY,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_PAIR_CONFIG,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_CACHE_ADVANCE,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_PREPARE,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_WARM_START,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_ITERATE,
    BALL_RIGID3D_CONVEX_WORLD_FAILURE_SOLVER_FINISH
} BallRigid3DConvexWorldFailureKind;

typedef struct BallRigid3DConvexWorldResult {
    unsigned long frame;
    int body_count;
    BallRigid3DConvexWorldFailureKind failure_kind;
    BallRigid3DConvexSolverPrepareFailure solver_prepare_failure;
    BallRigidBody3DValidationFailure solver_body_validation_failure;
    int failure_body_a_id;
    int failure_body_b_id;
    int candidate_pairs;
    int static_static_skips;
    int broadphase_aabb_tests;
    int broadphase_rejected_pairs;
    int broadphase_candidates;
    int broadphase_high_water_mark;
    int broadphase_pair_capacity;
    int separated_pairs;
    int touching_pairs;
    int shallow_overlap_skips;
    int iteration_limit_pairs;
    int overlap_pairs;
    int constraints_prepared;
    int constraints_solved;
    int constrained_bodies;
    int unconstrained_dynamic_bodies;
    int constraint_islands;
    int anchored_constraint_islands;
    int unanchored_constraint_islands;
    int static_anchor_bodies;
    int max_constraints_per_body;
    int constraint_iterations;
    int solve_passes_completed;
    int manifold_points;
    int face_manifolds;
    int edge_manifolds;
    int fallback_manifolds;
    int response_constraints;
    int friction_constraints;
    int warm_started_points;
    int warm_started_tangent_points;
    int exact_cache_matches;
    int anchor_cache_matches;
    int new_cache_points;
    int cache_scale_resets;
    int sticking_points;
    int sliding_points;
    int friction_clamped_points;
    bool capacity_exceeded;
    double solved_impulse_kg_mps;
    double solved_tangent_impulse_kg_mps;
    double max_penetration_depth_m;
    double max_closing_speed_after_mps;
    double max_tangent_speed_after_mps;
    double max_friction_cone_utilization;
    double total_position_correction_m;
    double minimum_contact_anchor_scale;
    double maximum_contact_anchor_scale;
} BallRigid3DConvexWorldResult;

typedef struct BallRigid3DConvexWorldConstraint {
    int body_a_index;
    int body_b_index;
    BallConvexPenetrationResult3D penetration;
    BallConvexSupportManifold3D manifold;
    BallRigid3DConvexPreparedManifold prepared_solver;
} BallRigid3DConvexWorldConstraint;

typedef struct BallRigid3DConvexConstraintWorld {
    bool topology_locked;
    bool prepared;
    int body_count;
    int constraint_count;
    BallRigid3DConvexWorldBodyRef bodies[BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES];
    BallRigid3DConvexWorldConstraint constraints[BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS];
    BallRigid3DContactCache contact_cache;
    BallRigid3DConvexWorldConfig prepared_config;
    BallRigid3DConvexWorldResult last_result;
} BallRigid3DConvexConstraintWorld;

BallRigid3DConvexWorldConfig ball_rigid3d_convex_constraint_world_default_config(void);
bool ball_rigid3d_convex_constraint_world_config_validate(
    const BallRigid3DConvexWorldConfig* config);
void ball_rigid3d_convex_constraint_world_init(
    BallRigid3DConvexConstraintWorld* world);
bool ball_rigid3d_convex_constraint_world_add_body(
    BallRigid3DConvexConstraintWorld* world,
    BallRigidBody3D* body,
    const BallCollisionConvexHull3D* optional_hull);
bool ball_rigid3d_convex_constraint_world_validate(
    const BallRigid3DConvexConstraintWorld* world);
bool ball_rigid3d_convex_constraint_world_prepare(
    BallRigid3DConvexConstraintWorld* world,
    unsigned long frame,
    const BallRigid3DConvexWorldConfig* config);
bool ball_rigid3d_convex_constraint_world_solve_prepared(
    BallRigid3DConvexConstraintWorld* world,
    BallRigid3DConvexWorldResult* out_result);
bool ball_rigid3d_convex_constraint_world_step(
    BallRigid3DConvexConstraintWorld* world,
    unsigned long frame,
    const BallRigid3DConvexWorldConfig* config,
    BallRigid3DConvexWorldResult* out_result);
bool ball_rigid3d_convex_constraint_world_result_validate(
    const BallRigid3DConvexWorldResult* result);
const char* ball_rigid3d_convex_constraint_world_failure_name(
    BallRigid3DConvexWorldFailureKind failure_kind);
bool ball_rigid3d_convex_constraint_world_result_write(
    const BallRigid3DConvexWorldResult* result,
    char* buffer,
    size_t buffer_size);

#endif
