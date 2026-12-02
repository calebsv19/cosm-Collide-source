#include "physics/collision3d/collision_compound_source_mass_3d.h"

bool ball_collision_compound_source_mass_3d_build(
    const char* asset_id,
    const BallCollisionCompoundChild3D* children,
    size_t child_count,
    const BallCollisionPolyhedronMass3D* source_unit_mass,
    BallCollisionCompoundAsset3D* out_asset,
    BallCollisionCompoundAsset3DFailure* out_failure) {
    if (!ball_collision_polyhedron_mass_3d_validate(source_unit_mass) ||
        out_asset == NULL) {
        if (out_failure != NULL)
            *out_failure = BALL_COLLISION_COMPOUND_ASSET_3D_FAILURE_MASS;
        return false;
    }
    BallCollisionCompoundAsset3D local;
    ball_collision_compound_asset_3d_init(&local);
    if (!ball_collision_compound_asset_3d_build(
            asset_id, children, child_count, true, &local, out_failure))
        return false;
    local.volumes_non_overlapping = false;
    local.mass_properties_from_source_solid = true;
    local.total_volume_m3 = source_unit_mass->volume_m3;
    local.local_center_of_mass_m = source_unit_mass->center_of_mass_m;
    local.unit_mass_inertia_center_m2 = source_unit_mass->inertia_center_kg_m2;
    if (!ball_collision_compound_asset_3d_validate(&local)) {
        ball_collision_compound_asset_3d_free(&local);
        if (out_failure != NULL)
            *out_failure = BALL_COLLISION_COMPOUND_ASSET_3D_FAILURE_MASS;
        return false;
    }
    *out_asset = local;
    if (out_failure != NULL)
        *out_failure = BALL_COLLISION_COMPOUND_ASSET_3D_FAILURE_NONE;
    return true;
}
