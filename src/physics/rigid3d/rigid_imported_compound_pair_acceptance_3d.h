#ifndef BALL_RIGID_IMPORTED_COMPOUND_PAIR_ACCEPTANCE_3D_H
#define BALL_RIGID_IMPORTED_COMPOUND_PAIR_ACCEPTANCE_3D_H

#include "physics/rigid3d/rigid_imported_compound_pair_lab_3d.h"

#include <stdbool.h>
#include <stddef.h>

typedef struct BallRigid3DImportedCompoundPairAcceptance {
    bool spawn_exactly_separated;
    bool meaningful_approach;
    bool collision_before_floor;
    bool exact_body_penetration_bounded;
    bool no_floor_coincident_injection;
    bool bounded_response;
    bool postcondition_simulated;
    bool valid_support[2];
    bool sustained_low_motion[2];
    bool honest_sleep;
    bool contained;
    bool accepted;
} BallRigid3DImportedCompoundPairAcceptance;

bool ball_rigid3d_imported_compound_pair_acceptance(
    const BallRigid3DImportedCompoundPairLabState* state,
    BallRigid3DImportedCompoundPairAcceptance* out_acceptance);

bool ball_rigid3d_imported_compound_pair_acceptance_write(
    const BallRigid3DImportedCompoundPairAcceptance* acceptance,
    char* buffer, size_t buffer_size);

#endif
