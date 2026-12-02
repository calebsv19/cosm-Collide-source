#ifndef BALL_BOUNCE_RIGID_COMPOUND_CONSTRAINT_WORLD_3D_H
#define BALL_BOUNCE_RIGID_COMPOUND_CONSTRAINT_WORLD_3D_H

#include "physics/rigid3d/rigid_compound_manifold_adapter_3d.h"
#include "physics/rigid3d/rigid_capacity_3d.h"
#include "physics/rigid3d/rigid_compound_split_correction_3d.h"
#include "physics/rigid3d/rigid_convex_manifold_solver_3d.h"

enum {
    BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES = BALL_RIGID3D_CAPACITY_BODIES,
    BALL_RIGID3D_COMPOUND_WORLD_MAX_PAIRS = BALL_RIGID3D_CAPACITY_PAIRS,
    BALL_RIGID3D_COMPOUND_WORLD_MAX_CONSTRAINTS =
        BALL_RIGID3D_CAPACITY_CONSTRAINTS
};

typedef struct BallRigid3DCompoundWorldConfig {
    BallCollisionVec3 support_up;
    int solve_passes;
    /* Zero retains legacy admission; native scenes bind their existing 496 limit. */
    size_t candidate_pair_limit;
    double child_aabb_padding_m;
    double minimum_normal_alignment;
    double contact_anchor_scale;
    bool orient_static_support_normal;
    /* Opt-in physical contacts retain the measured child-pair manifold.
     * Position slop is only an overlap budget, never extra support height.
     * False retains the legacy gravity-room 25mm presentation support band. */
    bool bound_static_support_to_contact_depth;
    /* The velocity-only geometric solver keeps measured normals on dynamic
     * pairs. A cache slot may previously have held a different child feature. */
    bool preserve_dynamic_contact_normals;
    bool enable_elastic_patch_pair; /* Native elastic source-decomposition opt-in. */
    bool combine_body_materials;
    bool finalize_static_overlap_velocity;
    double max_static_overlap_angular_delta_radps;
    double deep_overlap_threshold_m;
    double deep_overlap_correction_fraction;
    int split_refresh_passes;
    double split_correction_fraction;
    double split_max_correction_m;
    BallRigid3DConvexManifoldSolverConfig pair_solver;
} BallRigid3DCompoundWorldConfig;

typedef enum BallRigid3DCompoundWorldFailure {
    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_NONE = 0,
    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_INVALID_STATE,
    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_FRAME_ORDER,
    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_PAIR_CAPACITY,
    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_CANDIDATES,
    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_CONTACTS,
    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_CONTACT_CAPACITY,
    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_MANIFOLD,
    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_CACHE,
    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_SOLVER_PREPARE,
    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_SOLVER_WARM_START,
    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_SOLVER_ITERATE,
    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_SOLVER_FINISH,
    BALL_RIGID3D_COMPOUND_WORLD_FAILURE_ALLOCATION
} BallRigid3DCompoundWorldFailure;

typedef struct BallRigid3DCompoundWorldConstraintResult {
    int body_a_id, body_b_id;
    size_t manifold_cluster_index;
    BallRigidCompoundCandidateSet3D candidates;
    BallRigidCompoundContactSet3D contacts;
    BallConvexSupportManifold3D manifold;
    BallRigid3DCompoundManifoldAdapterResult adapter;
    BallRigid3DConvexManifoldSolverResult solver;
    /* Actual accumulated normal impulse, including warm start, once per tick. */
    double normal_load_impulse_kg_mps;
} BallRigid3DCompoundWorldConstraintResult;

typedef struct BallRigid3DCompoundWorldStepResult {
    unsigned long frame;
    BallRigid3DCompoundWorldFailure failure;
    BallRigid3DConvexSolverPrepareFailure prepare_failure;
    int failure_body_a_id, failure_body_b_id;
    size_t tested_body_pairs;
    size_t static_static_skips;
    size_t separated_body_pairs;
    size_t constraints_prepared;
    size_t constraints_solved;
    size_t possible_child_pairs;
    size_t tested_child_pairs;
    size_t aabb_rejected_child_pairs;
    size_t raw_contacts;
    size_t merged_contacts;
    size_t retained_contacts;
    size_t dropped_contacts;
    size_t manifold_points;
    size_t support_face_manifold_refreshes;
    size_t support_boundary_manifold_refreshes;
    size_t support_point_manifold_refreshes;
    size_t support_edge_manifold_refreshes;
    size_t stabilized_normal_flips;
    size_t static_overlap_velocity_finalizers;
    size_t split_refresh_passes;
    size_t split_corrections;
    bool capacity_pressure;
    double solved_impulse_kg_mps;
    double solved_tangent_impulse_kg_mps;
    double maximum_penetration_m;
    double static_overlap_closing_speed_removed_mps;
    double maximum_split_correction_m;
    BallRigid3DCompoundWorldConstraintResult
        constraints[BALL_RIGID3D_COMPOUND_WORLD_MAX_CONSTRAINTS];
} BallRigid3DCompoundWorldStepResult;

typedef struct BallRigid3DCompoundConstraintWorld {
    size_t body_count;
    BallRigid3DCompoundBody* bodies[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
    BallRigid3DContactCache
        manifold_caches[BALL_RIGID3D_COMPOUND_MAX_MANIFOLDS_PER_PAIR];
    bool frame_initialized;
    unsigned long current_frame;
    BallRigid3DCompoundWorldStepResult last_result;
} BallRigid3DCompoundConstraintWorld;

BallRigid3DCompoundWorldConfig ball_rigid3d_compound_world_default_config(void);
BallRigid3DCompoundWorldConfig
ball_rigid3d_compound_world_legacy_y_up_config(void);
void ball_rigid3d_compound_constraint_world_init(
    BallRigid3DCompoundConstraintWorld* world);
bool ball_rigid3d_compound_constraint_world_add_body(
    BallRigid3DCompoundConstraintWorld* world, BallRigid3DCompoundBody* body);
bool ball_rigid3d_compound_constraint_world_validate(
    const BallRigid3DCompoundConstraintWorld* world);
bool ball_rigid3d_compound_constraint_world_step(
    BallRigid3DCompoundConstraintWorld* world, unsigned long frame,
    const BallRigid3DCompoundWorldConfig* config,
    BallRigid3DCompoundWorldStepResult* out_result);
const char* ball_rigid3d_compound_world_failure_name(
    BallRigid3DCompoundWorldFailure failure);

#endif
