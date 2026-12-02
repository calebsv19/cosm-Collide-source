#ifndef BALL_COLLISION_COMPOUND_SOURCE_MASS_3D_H
#define BALL_COLLISION_COMPOUND_SOURCE_MASS_3D_H

#include "physics/collision3d/collision_compound_asset_3d.h"

bool ball_collision_compound_source_mass_3d_build(
    const char* asset_id,
    const BallCollisionCompoundChild3D* children,
    size_t child_count,
    const BallCollisionPolyhedronMass3D* source_unit_mass,
    BallCollisionCompoundAsset3D* out_asset,
    BallCollisionCompoundAsset3DFailure* out_failure);

#endif
