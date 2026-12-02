#ifndef BALL_RIGID_IMPORTED_COMPOUND_PAIR_EVIDENCE_3D_H
#define BALL_RIGID_IMPORTED_COMPOUND_PAIR_EVIDENCE_3D_H

#include "physics/rigid3d/rigid_compound_body_3d.h"

typedef struct BallRigid3DImportedCompoundPairFrameEvidence {
    BallCollisionAabb3D world_aabb[2];
    double floor_clearance_m[2];
    double aabb_axis_gap_m[3];
    double maximum_floor_penetration_m;
    size_t exact_child_pairs_tested;
    size_t exact_touching_child_pairs;
    size_t exact_overlapping_child_pairs;
    size_t deepest_overlapping_child_a;
    size_t deepest_overlapping_child_b;
    double maximum_body_penetration_m;
    BallCollisionVec3 deepest_body_normal_from_a_to_b;
    bool exact_pair_separated;
    bool floor_clear[2];
} BallRigid3DImportedCompoundPairFrameEvidence;

bool ball_rigid3d_imported_compound_pair_frame_evidence(
    const BallRigid3DCompoundBody* body_a,
    const BallRigid3DCompoundBody* body_b,
    double floor_top_m,
    double clearance_tolerance_m,
    BallRigid3DImportedCompoundPairFrameEvidence* out_evidence);

bool ball_rigid3d_imported_compound_pair_frame_evidence_with_support(
    const BallRigid3DCompoundBody* body_a,
    const BallRigid3DCompoundBody* body_b,
    BallCollisionVec3 support_up,
    double support_plane_offset_m,
    double clearance_tolerance_m,
    BallRigid3DImportedCompoundPairFrameEvidence* out_evidence);

bool ball_rigid3d_imported_compound_body_floor_clearance(
    const BallRigid3DCompoundBody* body,
    double floor_top_m,
    double* out_clearance_m);

bool ball_rigid3d_imported_compound_body_support_clearance(
    const BallRigid3DCompoundBody* body,
    BallCollisionVec3 support_up,
    double support_plane_offset_m,
    double* out_clearance_m);

#endif
