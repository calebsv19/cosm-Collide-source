#ifndef BALL_RIGID_COMPLEX_COMPOUND_PAIR_SPEED_AUDIT_3D_H
#define BALL_RIGID_COMPLEX_COMPOUND_PAIR_SPEED_AUDIT_3D_H

#include "physics/rigid3d/rigid_complex_compound_pair_scenario_3d.h"

enum {
    BALL_RIGID_COMPLEX_COMPOUND_PAIR_SPEED_AUDIT_CASE_COUNT_3D = 3,
    BALL_RIGID_COMPLEX_COMPOUND_PAIR_SPEED_AUDIT_BASELINE_INDEX_3D = 1,
    BALL_RIGID_COMPLEX_COMPOUND_PAIR_Z_UP_SPEED_AUDIT_CASE_COUNT_3D = 3,
    BALL_RIGID_COMPLEX_COMPOUND_PAIR_Z_UP_SPEED_AUDIT_BASELINE_INDEX_3D = 1
};

typedef struct BallRigidComplexCompoundPairSpeedAuditCase3D {
    const char* case_id;
    double c4_speed_mps;
} BallRigidComplexCompoundPairSpeedAuditCase3D;

typedef struct BallRigidComplexCompoundPairSpeedAuditCell3D {
    BallRigidComplexCompoundPairSpeedAuditCase3D audit_case;
    BallRigidComplexCompoundPairResult3D result;
    bool repeated_execution_exact;
    bool reversed_registration_exact;
    bool accepted_baseline_descriptor;
} BallRigidComplexCompoundPairSpeedAuditCell3D;

size_t ball_rigid_complex_compound_pair_speed_audit_case_count_3d(void);
bool ball_rigid_complex_compound_pair_speed_audit_case_3d(
    size_t case_index,
    BallRigidComplexCompoundPairSpeedAuditCase3D* output);
bool ball_rigid_complex_compound_pair_speed_audit_descriptor_3d(
    size_t case_index,
    BallCollisionRepresentationRole3D role,
    BallRigidComplexCompoundPairDescriptor3D* output);
bool ball_rigid_complex_compound_pair_speed_audit_run_cell_3d(
    size_t case_index,
    BallCollisionRepresentationRole3D role,
    const BallCollisionRepresentationArtifact3D* c2,
    const BallCollisionRepresentationArtifact3D* c4,
    BallRigidComplexCompoundPairSpeedAuditCell3D* output);
bool ball_rigid_complex_compound_pair_speed_audit_boundary_case_3d(
    BallRigidComplexCompoundPairSpeedAuditCase3D* output);
bool ball_rigid_complex_compound_pair_speed_audit_run_boundary_cell_3d(
    BallCollisionRepresentationRole3D role,
    const BallCollisionRepresentationArtifact3D* c2,
    const BallCollisionRepresentationArtifact3D* c4,
    BallRigidComplexCompoundPairSpeedAuditCell3D* output);
size_t ball_rigid_complex_compound_pair_z_up_speed_audit_case_count_3d(void);
bool ball_rigid_complex_compound_pair_z_up_speed_audit_case_3d(
    size_t case_index,
    BallRigidComplexCompoundPairSpeedAuditCase3D* output);
bool ball_rigid_complex_compound_pair_z_up_speed_audit_descriptor_3d(
    size_t case_index,
    BallCollisionRepresentationRole3D role,
    BallRigidComplexCompoundPairDescriptor3D* output);
bool ball_rigid_complex_compound_pair_z_up_speed_audit_run_cell_3d(
    size_t case_index,
    BallCollisionRepresentationRole3D role,
    const BallCollisionRepresentationSet3D* c2,
    const BallCollisionRepresentationSet3D* c4,
    BallRigidComplexCompoundPairSpeedAuditCell3D* output);

#endif
