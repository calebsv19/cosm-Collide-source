#ifndef BALL_COLLISION_REPRESENTATION_SET_3D_H
#define BALL_COLLISION_REPRESENTATION_SET_3D_H

#include "physics/collision3d/collision_representation_fixture_3d.h"
#include "physics/collision3d/collision_vhacd_asset_3d.h"

typedef enum BallCollisionRepresentationRole3D {
    BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE = 0,
    BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT,
    BALL_COLLISION_REPRESENTATION_ROLE_3D_SINGLE_HULL_CONTROL
} BallCollisionRepresentationRole3D;

typedef struct BallCollisionRepresentationOwnedCompound3D {
    size_t part_count;
    BallCollisionConvexAsset3D parts[BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN];
    BallCollisionCompoundAsset3D compound;
    BallCollisionPrincipalFrame3D principal_frame;
} BallCollisionRepresentationOwnedCompound3D;

typedef struct BallCollisionRepresentationView3D {
    BallCollisionRepresentationRole3D role;
    const char* role_id;
    const BallCollisionCompoundAsset3D* compound;
    size_t child_count;
    uint64_t output_hash;
} BallCollisionRepresentationView3D;

typedef struct BallCollisionRepresentationSet3D {
    const BallCollisionRepresentationFixture3D* fixture;
    BallCollisionRepresentationSourceDocument3D source_document;
    BallCollisionMeshSource3D source;
    BallCollisionPolyhedronMass3D source_unit_mass;
    BallCollisionPrincipalFrame3D source_principal_frame;
    BallCollisionRepresentationOwnedCompound3D reference;
    BallCollisionVhacdAsset3D compiler_vhacd;
    BallCollisionRepresentationOwnedCompound3D compiler_exact;
    bool compiler_uses_vhacd;
    uint64_t compiler_source_hash;
    uint64_t compiler_settings_hash;
    uint64_t compiler_output_hash;
    BallCollisionRepresentationOwnedCompound3D control;
    BallCollisionRepresentationView3D views[3];
} BallCollisionRepresentationSet3D;

void ball_collision_representation_set_3d_init(
    BallCollisionRepresentationSet3D* set);
void ball_collision_representation_set_3d_free(
    BallCollisionRepresentationSet3D* set);
bool ball_collision_representation_set_3d_build(
    BallCollisionRepresentationFixtureId3D fixture_id,
    BallCollisionRepresentationSet3D* output);
bool ball_collision_representation_set_3d_build_z_up(
    BallCollisionRepresentationFixtureId3D fixture_id,
    BallCollisionRepresentationSet3D* output);
bool ball_collision_representation_set_3d_validate_common_source_body(
    const BallCollisionRepresentationSet3D* set,
    double relative_tolerance);
bool ball_collision_representation_set_3d_verify_permutation(
    BallCollisionRepresentationFixtureId3D fixture_id);
const BallCollisionRepresentationView3D*
ball_collision_representation_set_3d_view(
    const BallCollisionRepresentationSet3D* set,
    BallCollisionRepresentationRole3D role);

#endif
