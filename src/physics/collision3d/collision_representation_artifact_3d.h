#ifndef BALL_COLLISION_REPRESENTATION_ARTIFACT_3D_H
#define BALL_COLLISION_REPRESENTATION_ARTIFACT_3D_H

#include "physics/collision3d/collision_compound_asset_3d.h"
#include "physics/collision3d/collision_convex_asset_principal_3d.h"

#define BALL_COLLISION_REPRESENTATION_ARTIFACT_3D_SCHEMA "ball_collision_representation_artifact_v1"

typedef struct BallCollisionRepresentationArtifactMetadata3D {
    char manifest_sha256[65];
    char calibration_id[32];
    char source_asset_id[64];
    char source_sha256[65];
    char role_id[32];
    char status[16];
    unsigned capabilities;
    uint64_t compiler_source_hash;
    uint64_t compiler_settings_hash;
    uint64_t compiler_output_hash;
    uint64_t geometry_hash;
    uint64_t body_hash;
} BallCollisionRepresentationArtifactMetadata3D;

typedef struct BallCollisionRepresentationArtifactOwnedCompound3D {
    size_t part_count;
    BallCollisionConvexAsset3D parts[BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN];
    BallCollisionCompoundAsset3D compound;
    BallCollisionPrincipalFrame3D principal_frame;
} BallCollisionRepresentationArtifactOwnedCompound3D;

typedef struct BallCollisionRepresentationArtifact3D {
    BallCollisionRepresentationArtifactMetadata3D metadata;
    BallCollisionPolyhedronMass3D source_unit_mass;
    BallCollisionPrincipalFrame3D source_frame;
    BallCollisionRepresentationArtifactOwnedCompound3D owned;
} BallCollisionRepresentationArtifact3D;

void ball_collision_representation_artifact_3d_init(
    BallCollisionRepresentationArtifact3D* artifact);
void ball_collision_representation_artifact_3d_free(
    BallCollisionRepresentationArtifact3D* artifact);
uint64_t ball_collision_representation_geometry_hash_3d(
    const BallCollisionCompoundAsset3D* compound);
uint64_t ball_collision_representation_body_hash_3d(
    const BallCollisionPolyhedronMass3D* mass,
    const BallCollisionPrincipalFrame3D* frame);
bool ball_collision_representation_artifact_3d_write(
    const char* path,
    const BallCollisionRepresentationArtifactMetadata3D* metadata,
    const BallCollisionPolyhedronMass3D* source_unit_mass,
    const BallCollisionPrincipalFrame3D* source_frame,
    const BallCollisionCompoundAsset3D* compound);
bool ball_collision_representation_artifact_3d_read(
    const char* path,
    BallCollisionRepresentationArtifact3D* output);

#endif
