#ifndef BALL_RIGID_IMPORTED_COMPOUND_SEMANTICS_3D_H
#define BALL_RIGID_IMPORTED_COMPOUND_SEMANTICS_3D_H

#include "physics/rigid3d/rigid_compound_contact_3d.h"
#include "physics/rigid3d/rigid_imported_compound_profiles_3d.h"

#include <stdint.h>

enum { BALL_RIGID3D_IMPORTED_COMPOUND_MAX_ROCKING_PEAKS = 8 };

typedef struct BallRigid3DImportedCompoundSemantics {
    BallCollisionVec3 initial_position_m;
    BallCollisionVec3 previous_position_m;
    int first_contact_frame;
    size_t first_dynamic_child;
    size_t first_static_child;
    double first_contact_off_com_m;
    double first_contact_angular_component_radps;
    bool first_contact_expected_child;
    bool first_contact_expected_angular_sign;
    uint64_t dynamic_child_contact_mask;
    uint64_t static_child_contact_mask;
    size_t distinct_dynamic_children_contacted;
    size_t distinct_static_children_contacted;
    int angular_direction_changes;
    int last_angular_sign;
    double current_rocking_peak_radps;
    size_t rocking_peak_count;
    double rocking_peak_radps[BALL_RIGID3D_IMPORTED_COMPOUND_MAX_ROCKING_PEAKS];
    double peak_intended_angular_radps;
    double peak_out_of_plane_angular_radps;
    double cumulative_out_of_plane_rotation_rad;
    double maximum_forward_z_progress_m;
    double maximum_backward_z_step_m;
    double net_z_progress_m;
    size_t sleeping_hold_steps;
} BallRigid3DImportedCompoundSemantics;

void ball_rigid3d_imported_compound_semantics_reset(
    BallRigid3DImportedCompoundSemantics* semantics,
    const BallRigid3DImportedCompoundProfile* profile,
    const BallRigidBody3D* body);
void ball_rigid3d_imported_compound_semantics_sample(
    BallRigid3DImportedCompoundSemantics* semantics,
    const BallRigid3DImportedCompoundProfile* profile,
    const BallRigidBody3D* body,
    const BallRigidCompoundContactSet3D* contacts,
    int frame,
    double dt_s,
    bool native_z_up);
void ball_rigid3d_imported_compound_semantics_hold(
    BallRigid3DImportedCompoundSemantics* semantics);

#endif
