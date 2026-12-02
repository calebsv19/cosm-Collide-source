#ifndef BALL_RIGID_COMPOUND_SPLIT_CORRECTION_3D_H
#define BALL_RIGID_COMPOUND_SPLIT_CORRECTION_3D_H

#include "physics/rigid3d/rigid_compound_manifold_adapter_3d.h"

typedef struct BallRigid3DCompoundSplitCorrectionConfig {
    int refresh_passes;
    double child_aabb_padding_m;
    double minimum_normal_alignment;
    double position_slop_m;
    double correction_fraction;
    double maximum_correction_m;
} BallRigid3DCompoundSplitCorrectionConfig;

typedef struct BallRigid3DCompoundSplitCorrectionResult {
    size_t refresh_passes;
    size_t corrections;
    size_t manifold_clusters;
    double maximum_input_penetration_m;
    double maximum_correction_m;
    bool capacity_pressure;
} BallRigid3DCompoundSplitCorrectionResult;

bool ball_rigid3d_compound_split_correct(
    BallRigid3DCompoundBody* body_a,
    BallRigid3DCompoundBody* body_b,
    const BallRigid3DCompoundSplitCorrectionConfig* config,
    BallRigid3DCompoundSplitCorrectionResult* out_result);

#endif
