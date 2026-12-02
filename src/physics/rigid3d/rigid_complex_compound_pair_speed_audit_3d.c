#include "physics/rigid3d/rigid_complex_compound_pair_speed_audit_3d.h"

#include <stdio.h>
#include <string.h>

static const BallRigidComplexCompoundPairSpeedAuditCase3D k_speed_cases[] = {
    {"controlled_low", 0.625},
    {"accepted_baseline", 0.750},
    {"controlled_high", 0.8125}
};

static const BallRigidComplexCompoundPairSpeedAuditCase3D k_boundary_case = {
    "trace_order_boundary", 0.875
};

static const BallRigidComplexCompoundPairSpeedAuditCase3D k_z_up_speed_cases[] = {
    {"controlled_low", 0.750},
    {"accepted_baseline", 0.875},
    {"controlled_high", 1.000}
};

size_t ball_rigid_complex_compound_pair_speed_audit_case_count_3d(void) {
    return sizeof(k_speed_cases)/sizeof(k_speed_cases[0]);
}

bool ball_rigid_complex_compound_pair_speed_audit_case_3d(
    size_t case_index,
    BallRigidComplexCompoundPairSpeedAuditCase3D* output) {
    if (!output ||
        case_index >= ball_rigid_complex_compound_pair_speed_audit_case_count_3d())
        return false;
    *output = k_speed_cases[case_index];
    return true;
}

bool ball_rigid_complex_compound_pair_speed_audit_descriptor_3d(
    size_t case_index,
    BallCollisionRepresentationRole3D role,
    BallRigidComplexCompoundPairDescriptor3D* output) {
    BallRigidComplexCompoundPairSpeedAuditCase3D audit_case;
    if (!output ||
        !ball_rigid_complex_compound_pair_speed_audit_case_3d(
            case_index, &audit_case) ||
        !ball_rigid_complex_compound_pair_descriptor_3d(role, output))
        return false;
    output->c4_speed_mps = audit_case.c4_speed_mps;
    if (case_index !=
        BALL_RIGID_COMPLEX_COMPOUND_PAIR_SPEED_AUDIT_BASELINE_INDEX_3D) {
        snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
                 "p40_speed_%s_C2_C4_%s",
                 audit_case.case_id,
                 role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                     ? "authored_reference" : "compiler_output");
    }
    return ball_rigid_complex_compound_pair_descriptor_validate_3d(output);
}

static bool run_descriptor(
    BallRigidComplexCompoundPairSpeedAuditCase3D audit_case,
    const BallRigidComplexCompoundPairDescriptor3D* descriptor,
    const BallCollisionRepresentationArtifact3D* c2,
    const BallCollisionRepresentationArtifact3D* c4,
    BallRigidComplexCompoundPairSpeedAuditCell3D* output) {
    if (!descriptor || !c2 || !c4 || !output)
        return false;
    BallRigidComplexCompoundPairSpeedAuditCell3D cell = {0};
    BallRigidComplexCompoundPairResult3D repeated, reversed;
    cell.audit_case = audit_case;
    if (!ball_rigid_complex_compound_pair_run_3d(
            descriptor, c2, c4, false, &cell.result) ||
        !ball_rigid_complex_compound_pair_run_3d(
            descriptor, c2, c4, false, &repeated) ||
        !ball_rigid_complex_compound_pair_run_3d(
            descriptor, c2, c4, true, &reversed))
        return false;
    cell.repeated_execution_exact =
        memcmp(&cell.result, &repeated, sizeof(cell.result)) == 0;
    cell.reversed_registration_exact =
        memcmp(&cell.result, &reversed, sizeof(cell.result)) == 0;
    cell.accepted_baseline_descriptor = true;
    if (audit_case.c4_speed_mps == .75) {
        char expected_id[64];
        snprintf(expected_id, sizeof(expected_id),
                 "p40_v1_C2_C4_%s_dynamic_response",
                 descriptor->base.representation_role ==
                         BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                     ? "authored_reference" : "compiler_output");
        cell.accepted_baseline_descriptor =
            strcmp(descriptor->base.scenario_id, expected_id) == 0;
    }
    *output = cell;
    return true;
}

bool ball_rigid_complex_compound_pair_speed_audit_run_cell_3d(
    size_t case_index,
    BallCollisionRepresentationRole3D role,
    const BallCollisionRepresentationArtifact3D* c2,
    const BallCollisionRepresentationArtifact3D* c4,
    BallRigidComplexCompoundPairSpeedAuditCell3D* output) {
    BallRigidComplexCompoundPairSpeedAuditCase3D audit_case;
    BallRigidComplexCompoundPairDescriptor3D descriptor;
    if (!ball_rigid_complex_compound_pair_speed_audit_case_3d(
            case_index, &audit_case) ||
        !ball_rigid_complex_compound_pair_speed_audit_descriptor_3d(
            case_index, role, &descriptor))
        return false;
    return run_descriptor(audit_case, &descriptor, c2, c4, output);
}

bool ball_rigid_complex_compound_pair_speed_audit_boundary_case_3d(
    BallRigidComplexCompoundPairSpeedAuditCase3D* output) {
    if (!output)
        return false;
    *output = k_boundary_case;
    return true;
}

bool ball_rigid_complex_compound_pair_speed_audit_run_boundary_cell_3d(
    BallCollisionRepresentationRole3D role,
    const BallCollisionRepresentationArtifact3D* c2,
    const BallCollisionRepresentationArtifact3D* c4,
    BallRigidComplexCompoundPairSpeedAuditCell3D* output) {
    BallRigidComplexCompoundPairDescriptor3D descriptor;
    if (!ball_rigid_complex_compound_pair_descriptor_3d(role, &descriptor))
        return false;
    descriptor.c4_speed_mps = k_boundary_case.c4_speed_mps;
    snprintf(descriptor.base.scenario_id, sizeof(descriptor.base.scenario_id),
             "p40_speed_%s_C2_C4_%s", k_boundary_case.case_id,
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                 ? "authored_reference" : "compiler_output");
    if (!ball_rigid_complex_compound_pair_descriptor_validate_3d(&descriptor))
        return false;
    return run_descriptor(k_boundary_case, &descriptor, c2, c4, output);
}

size_t ball_rigid_complex_compound_pair_z_up_speed_audit_case_count_3d(void) {
    return sizeof(k_z_up_speed_cases)/sizeof(k_z_up_speed_cases[0]);
}

bool ball_rigid_complex_compound_pair_z_up_speed_audit_case_3d(
    size_t case_index,
    BallRigidComplexCompoundPairSpeedAuditCase3D* output) {
    if (!output || case_index >=
            ball_rigid_complex_compound_pair_z_up_speed_audit_case_count_3d())
        return false;
    *output = k_z_up_speed_cases[case_index];
    return true;
}

bool ball_rigid_complex_compound_pair_z_up_speed_audit_descriptor_3d(
    size_t case_index,
    BallCollisionRepresentationRole3D role,
    BallRigidComplexCompoundPairDescriptor3D* output) {
    BallRigidComplexCompoundPairSpeedAuditCase3D audit_case;
    if (!output ||
        !ball_rigid_complex_compound_pair_z_up_speed_audit_case_3d(
            case_index, &audit_case) ||
        !ball_rigid_complex_compound_pair_z_up_descriptor_3d(role, output))
        return false;
    output->c4_speed_mps = audit_case.c4_speed_mps;
    if (case_index !=
        BALL_RIGID_COMPLEX_COMPOUND_PAIR_Z_UP_SPEED_AUDIT_BASELINE_INDEX_3D) {
        snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
                 "p40_z_up_speed_%s_C2_C4_%s",
                 audit_case.case_id,
                 role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                     ? "authored_reference" : "compiler_output");
    }
    return ball_rigid_complex_compound_pair_descriptor_validate_3d(output);
}

bool ball_rigid_complex_compound_pair_z_up_speed_audit_run_cell_3d(
    size_t case_index,
    BallCollisionRepresentationRole3D role,
    const BallCollisionRepresentationSet3D* c2,
    const BallCollisionRepresentationSet3D* c4,
    BallRigidComplexCompoundPairSpeedAuditCell3D* output) {
    BallRigidComplexCompoundPairSpeedAuditCase3D audit_case;
    BallRigidComplexCompoundPairDescriptor3D descriptor;
    if (!output ||
        !ball_rigid_complex_compound_pair_z_up_speed_audit_case_3d(
            case_index, &audit_case) ||
        !ball_rigid_complex_compound_pair_z_up_speed_audit_descriptor_3d(
            case_index, role, &descriptor))
        return false;
    BallRigidComplexCompoundPairSpeedAuditCell3D cell = {0};
    BallRigidComplexCompoundPairResult3D repeated, reversed;
    cell.audit_case = audit_case;
    if (!ball_rigid_complex_compound_pair_run_z_up_3d(
            &descriptor, c2, c4, false, &cell.result) ||
        !ball_rigid_complex_compound_pair_run_z_up_3d(
            &descriptor, c2, c4, false, &repeated) ||
        !ball_rigid_complex_compound_pair_run_z_up_3d(
            &descriptor, c2, c4, true, &reversed))
        return false;
    cell.repeated_execution_exact =
        memcmp(&cell.result, &repeated, sizeof(cell.result)) == 0;
    cell.reversed_registration_exact =
        memcmp(&cell.result, &reversed, sizeof(cell.result)) == 0;
    cell.accepted_baseline_descriptor = true;
    if (case_index ==
        BALL_RIGID_COMPLEX_COMPOUND_PAIR_Z_UP_SPEED_AUDIT_BASELINE_INDEX_3D) {
        char expected_id[64];
        snprintf(expected_id, sizeof(expected_id),
                 "p40_z_up_v2_C2_C4_%s_dynamic_response",
                 role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                     ? "authored_reference" : "compiler_output");
        cell.accepted_baseline_descriptor =
            strcmp(descriptor.base.scenario_id, expected_id) == 0;
    }
    *output = cell;
    return true;
}
