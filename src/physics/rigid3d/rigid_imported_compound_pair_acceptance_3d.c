#include "physics/rigid3d/rigid_imported_compound_pair_acceptance_3d.h"

#include <stdio.h>

static bool support_valid(const BallRigid3DSupportPatch* patch) {
    return patch->non_collinear && patch->center_inside &&
        patch->projected_area_m2 >= 1.0e-4;
}

bool ball_rigid3d_imported_compound_pair_acceptance(
    const BallRigid3DImportedCompoundPairLabState* state,
    BallRigid3DImportedCompoundPairAcceptance* out_acceptance) {
    if (state == NULL || out_acceptance == NULL ||
        !state->spawn_evidence_valid) return false;
    const bool single = state->experiment ==
        BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_SINGLE_FLOOR_DROP;
    const bool settling = state->experiment ==
        BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_TWIN_SETTLEMENT;
    const bool stress = state->experiment ==
        BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_ROOM_STRESS;
    const bool floor_experiment = single || settling;
    const int readable_frame = single ? state->first_floor_contact_frame
        : state->first_wrench_contact_frame;
    const int minimum_readable_frame = single ? 60
        : (settling || stress ? 120 :
            (state->experiment ==
                BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_OBLIQUE ? 90 : 60));
    BallRigid3DImportedCompoundPairAcceptance acceptance = {
        .spawn_exactly_separated = state->spawn_evidence.exact_pair_separated &&
            state->spawn_evidence.exact_touching_child_pairs == 0u &&
            state->spawn_evidence.exact_overlapping_child_pairs == 0u &&
            state->spawn_evidence.floor_clearance_m[0] > 0.25 &&
            (single || state->spawn_evidence.floor_clearance_m[1] > 0.25),
        .meaningful_approach = readable_frame >= minimum_readable_frame,
        .collision_before_floor = single || state->first_contact_before_floor,
        .exact_body_penetration_bounded = single ||
            state->maximum_exact_body_penetration_m <= 0.01,
        .no_floor_coincident_injection = single ||
            state->maximum_floor_coincident_body_penetration_m <= 0.01,
        .bounded_response = state->contact_capacity_pressure_frames == 0u &&
            state->room_contained &&
            state->unexpected_exact_overlap_frames == 0u &&
            state->maximum_geometric_floor_penetration_m <= 0.005001 &&
            state->maximum_mechanical_energy_j <=
                state->initial_mechanical_energy_j + 1.0e-8,
        .postcondition_simulated = single
            ? state->first_floor_contact_frame >= 0
            : (settling || stress
                ? state->collision_complete &&
                    state->postcondition_challenge_frames >= 360u
                : state->first_wrench_contact_frame >= 0 &&
                    state->wrench_separation_frames >= 240u),
        .contained = state->room_contained,
    };
    acceptance.bounded_response = acceptance.bounded_response &&
        acceptance.exact_body_penetration_bounded &&
        acceptance.no_floor_coincident_injection;
    for (size_t body = 0; body < state->active_wrench_count; ++body) {
        acceptance.valid_support[body] = support_valid(&state->support_patch[body]);
        acceptance.sustained_low_motion[body] =
            state->support_candidate_frames[body] >= 240u;
    }
    acceptance.honest_sleep = state->both_sleeping &&
        state->stability_challenge_passed && state->sleeping_hold_frames >= 600u;
    acceptance.accepted = acceptance.spawn_exactly_separated &&
        acceptance.meaningful_approach && acceptance.collision_before_floor &&
        acceptance.bounded_response && acceptance.postcondition_simulated &&
        acceptance.contained;
    if (floor_experiment) {
        for (size_t body = 0; body < state->active_wrench_count; ++body)
            acceptance.accepted = acceptance.accepted &&
                acceptance.valid_support[body] &&
                acceptance.sustained_low_motion[body];
        acceptance.accepted = acceptance.accepted && acceptance.honest_sleep;
    }
    *out_acceptance = acceptance;
    return true;
}

bool ball_rigid3d_imported_compound_pair_acceptance_write(
    const BallRigid3DImportedCompoundPairAcceptance* acceptance,
    char* buffer, size_t buffer_size) {
    if (acceptance == NULL || buffer == NULL || buffer_size == 0u) return false;
    const int written = snprintf(buffer, buffer_size,
        "accepted=%d spawn=%d approach=%d before_floor=%d body_depth=%d "
        "floor_injection=%d bounded=%d "
        "postcondition=%d support=%d/%d low_motion=%d/%d sleep=%d contained=%d",
        acceptance->accepted ? 1 : 0,
        acceptance->spawn_exactly_separated ? 1 : 0,
        acceptance->meaningful_approach ? 1 : 0,
        acceptance->collision_before_floor ? 1 : 0,
        acceptance->exact_body_penetration_bounded ? 1 : 0,
        acceptance->no_floor_coincident_injection ? 1 : 0,
        acceptance->bounded_response ? 1 : 0,
        acceptance->postcondition_simulated ? 1 : 0,
        acceptance->valid_support[0] ? 1 : 0,
        acceptance->valid_support[1] ? 1 : 0,
        acceptance->sustained_low_motion[0] ? 1 : 0,
        acceptance->sustained_low_motion[1] ? 1 : 0,
        acceptance->honest_sleep ? 1 : 0,
        acceptance->contained ? 1 : 0);
    return written >= 0 && (size_t)written < buffer_size;
}
