#include "physics/rigid3d/rigid_imported_compound_semantics_3d.h"

#include <math.h>
#include <string.h>

static double component(BallCollisionVec3 value, int axis) {
    if (axis == 0) return value.x;
    if (axis == 1) return value.y;
    return value.z;
}

static double out_of_plane(BallCollisionVec3 value, int intended_axis) {
    if (intended_axis == 0) return hypot(value.y, value.z);
    if (intended_axis == 1) return hypot(value.x, value.z);
    return hypot(value.x, value.y);
}

static size_t popcount64(uint64_t value) {
    size_t count = 0u;
    while (value != 0u) {
        count += (size_t)(value & UINT64_C(1));
        value >>= 1u;
    }
    return count;
}

void ball_rigid3d_imported_compound_semantics_reset(
    BallRigid3DImportedCompoundSemantics* semantics,
    const BallRigid3DImportedCompoundProfile* profile,
    const BallRigidBody3D* body) {
    if (semantics == NULL || profile == NULL || body == NULL) return;
    memset(semantics, 0, sizeof(*semantics));
    semantics->initial_position_m = body->position_m;
    semantics->previous_position_m = body->position_m;
    semantics->first_contact_frame = -1;
    semantics->first_dynamic_child = SIZE_MAX;
    semantics->first_static_child = SIZE_MAX;
}

void ball_rigid3d_imported_compound_semantics_sample(
    BallRigid3DImportedCompoundSemantics* semantics,
    const BallRigid3DImportedCompoundProfile* profile,
    const BallRigidBody3D* body,
    const BallRigidCompoundContactSet3D* contacts,
    int frame,
    double dt_s,
    bool native_z_up) {
    if (semantics == NULL || profile == NULL || body == NULL) return;
    const double intended = component(
        body->angular_velocity_radps, profile->intended_angular_axis);
    const double lateral = out_of_plane(
        body->angular_velocity_radps, profile->intended_angular_axis);
    semantics->peak_intended_angular_radps = fmax(
        semantics->peak_intended_angular_radps, fabs(intended));
    semantics->peak_out_of_plane_angular_radps = fmax(
        semantics->peak_out_of_plane_angular_radps, lateral);
    semantics->cumulative_out_of_plane_rotation_rad += lateral * dt_s;

    const int sign = intended > 0.005 ? 1 : (intended < -0.005 ? -1 : 0);
    semantics->current_rocking_peak_radps = fmax(
        semantics->current_rocking_peak_radps, fabs(intended));
    if (sign != 0 && semantics->last_angular_sign != 0 &&
        sign != semantics->last_angular_sign) {
        if (semantics->rocking_peak_count <
            BALL_RIGID3D_IMPORTED_COMPOUND_MAX_ROCKING_PEAKS) {
            semantics->rocking_peak_radps[semantics->rocking_peak_count++] =
                semantics->current_rocking_peak_radps;
        }
        semantics->current_rocking_peak_radps = fabs(intended);
        ++semantics->angular_direction_changes;
    }
    if (sign != 0) semantics->last_angular_sign = sign;

    const double forward_z = native_z_up
        ? body->position_m.y - semantics->initial_position_m.y
        : semantics->initial_position_m.z - body->position_m.z;
    const double backward_z = native_z_up
        ? semantics->previous_position_m.y - body->position_m.y
        : body->position_m.z - semantics->previous_position_m.z;
    semantics->maximum_forward_z_progress_m = fmax(
        semantics->maximum_forward_z_progress_m, forward_z);
    semantics->maximum_backward_z_step_m = fmax(
        semantics->maximum_backward_z_step_m, backward_z);
    semantics->net_z_progress_m = forward_z;
    semantics->previous_position_m = body->position_m;

    if (contacts == NULL || contacts->contact_count == 0u) return;
    for (size_t index = 0u; index < contacts->contact_count; ++index) {
        const BallRigidCompoundContactPoint3D* contact = &contacts->contacts[index];
        if (contact->child_a < 64u)
            semantics->dynamic_child_contact_mask |= UINT64_C(1) << contact->child_a;
        if (contact->child_b < 64u)
            semantics->static_child_contact_mask |= UINT64_C(1) << contact->child_b;
    }
    semantics->distinct_dynamic_children_contacted = popcount64(
        semantics->dynamic_child_contact_mask);
    semantics->distinct_static_children_contacted = popcount64(
        semantics->static_child_contact_mask);
    if (semantics->first_contact_frame >= 0) return;
    const BallRigidCompoundContactPoint3D* first = &contacts->contacts[0];
    semantics->first_contact_frame = frame;
    semantics->first_dynamic_child = first->child_a;
    semantics->first_static_child = first->child_b;
    semantics->first_contact_off_com_m = ball_collision_geometry_vec3_length(
        ball_collision_geometry_vec3_sub(first->point_m, body->position_m));
    semantics->first_contact_angular_component_radps = intended;
    semantics->first_contact_expected_child =
        first->child_a == profile->expected_first_dynamic_child;
    semantics->first_contact_expected_angular_sign =
        profile->expected_first_angular_sign == 0 ||
        (profile->expected_first_angular_sign < 0 && intended < -0.005) ||
        (profile->expected_first_angular_sign > 0 && intended > 0.005);
}

void ball_rigid3d_imported_compound_semantics_hold(
    BallRigid3DImportedCompoundSemantics* semantics) {
    if (semantics != NULL) ++semantics->sleeping_hold_steps;
}
