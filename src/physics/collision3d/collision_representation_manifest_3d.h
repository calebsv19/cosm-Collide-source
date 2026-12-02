#ifndef BALL_COLLISION_REPRESENTATION_MANIFEST_3D_H
#define BALL_COLLISION_REPRESENTATION_MANIFEST_3D_H

#include "physics/collision3d/collision_representation_metrics_3d.h"

#define BALL_COLLISION_REPRESENTATION_MANIFEST_3D_SCHEMA "ball_collision_representation_manifest_v1"

typedef enum BallCollisionRepresentationCapability3D {
    BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY = 1u << 0,
    BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_SEMANTIC_REGIONS = 1u << 1,
    BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_CAVITY_PROBES = 1u << 2,
    BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_SILHOUETTES = 1u << 3,
    BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND = 1u << 4
} BallCollisionRepresentationCapability3D;

typedef struct BallCollisionRepresentationManifestRecord3D {
    BallCollisionRepresentationFixtureId3D fixture_id;
    const char* calibration_id;
    const char* source_asset_id;
    const char* status;
    unsigned capabilities;
    size_t reference_child_count;
    size_t compiler_child_count;
    size_t control_child_count;
    uint64_t compiler_output_hash;
    uint64_t reference_geometry_hash;
    uint64_t control_geometry_hash;
    uint64_t compiler_source_hash;
    uint64_t compiler_settings_hash;
    double source_volume_m3;
    BallCollisionPrincipalFrame3D source_frame;
    BallCollisionRepresentationMetrics3D metrics;
} BallCollisionRepresentationManifestRecord3D;

typedef struct BallCollisionRepresentationManifest3D {
    const char* schema;
    size_t record_count;
    BallCollisionRepresentationManifestRecord3D records[BALL_COLLISION_REPRESENTATION_FIXTURE_3D_COUNT];
} BallCollisionRepresentationManifest3D;

bool ball_collision_representation_manifest_3d_build(
    BallCollisionRepresentationManifest3D* output);
const BallCollisionRepresentationManifestRecord3D*
ball_collision_representation_manifest_3d_find(
    const BallCollisionRepresentationManifest3D* manifest,
    const char* calibration_id);
bool ball_collision_representation_manifest_3d_write_json(
    const BallCollisionRepresentationManifest3D* manifest,
    const char* path);
bool ball_collision_representation_manifest_3d_write_report(
    const BallCollisionRepresentationManifest3D* manifest,
    const char* path);

#endif
