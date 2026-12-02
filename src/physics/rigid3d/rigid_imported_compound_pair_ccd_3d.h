#ifndef BALL_RIGID_IMPORTED_COMPOUND_PAIR_CCD_3D_H
#define BALL_RIGID_IMPORTED_COMPOUND_PAIR_CCD_3D_H

#include "physics/rigid3d/rigid_compound_ccd_3d.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"

typedef struct BallRigid3DImportedCompoundPairCcdResult {
    bool limited;
    double motion_fraction;
    size_t body_pairs_tested;
    size_t compound_casts;
    size_t child_casts;
    size_t pruned_child_pairs;
    size_t persistent_body_skips;
    size_t stationary_body_skips;
    size_t body_cast_failures;
    size_t persistent_floor_skips;
    int body_a_id;
    int body_b_id;
    size_t child_a;
    size_t child_b;
    size_t failed_child_a;
    size_t failed_child_b;
    BallCollisionConvexCastFailure3D failure_kind;
} BallRigid3DImportedCompoundPairCcdResult;

bool ball_rigid3d_imported_compound_pair_ccd_limit(
    const BallRigid3DCompoundBody current[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES],
    const BallRigid3DCompoundBody proposed[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES],
    size_t active_wrench_count,
    BallRigid3DImportedCompoundPairCcdResult* out_result);

bool ball_rigid3d_imported_compound_pair_ccd_limit_with_support(
    const BallRigid3DCompoundBody current[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES],
    const BallRigid3DCompoundBody proposed[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES],
    size_t active_wrench_count,
    BallCollisionVec3 support_up,
    BallRigid3DImportedCompoundPairCcdResult* out_result);

#endif
