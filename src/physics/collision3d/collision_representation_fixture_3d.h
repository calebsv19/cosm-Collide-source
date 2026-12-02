#ifndef BALL_COLLISION_REPRESENTATION_FIXTURE_3D_H
#define BALL_COLLISION_REPRESENTATION_FIXTURE_3D_H

#include "physics/collision3d/collision_mesh_source_3d.h"

enum {
    BALL_COLLISION_REPRESENTATION_FIXTURE_3D_COUNT = 6,
    BALL_COLLISION_REPRESENTATION_FIXTURE_3D_MAX_OUTLINE_POINTS = 20,
    BALL_COLLISION_REPRESENTATION_FIXTURE_3D_MAX_SOURCE_VERTICES = 40,
    BALL_COLLISION_REPRESENTATION_FIXTURE_3D_MAX_SOURCE_TRIANGLES = 76
};

typedef enum BallCollisionRepresentationFixtureId3D {
    BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX = 0,
    BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET,
    BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C2_U_CHANNEL,
    BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C3_STEPPED_CROSS,
    BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT,
    BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C5_OPEN_END_WRENCH
} BallCollisionRepresentationFixtureId3D;

typedef struct BallCollisionRepresentationPoint2D {
    double x;
    double y;
} BallCollisionRepresentationPoint2D;

typedef struct BallCollisionRepresentationFixture3D {
    BallCollisionRepresentationFixtureId3D id;
    const char* calibration_id;
    const char* asset_id;
    const char* source_stl_path;
    const char* source_sha256;
    size_t outline_count;
    const BallCollisionRepresentationPoint2D* outline;
    double thickness_m;
    size_t reference_child_count;
    size_t expected_compiler_child_min;
    size_t expected_compiler_child_max;
    double compiler_gap_ratio_max;
    double compiler_fill_ratio_max;
    double compiler_overlap_ratio_max;
    double compiler_silhouette_mismatch_max;
    double compiler_surface_tolerance_relative;
    double compiler_triangle_coverage_min;
    double compiler_triangle_ambiguous_max;
    bool cavity_required;
    BallCollisionRepresentationPoint2D cavity_probe;
} BallCollisionRepresentationFixture3D;

typedef struct BallCollisionRepresentationSourceDocument3D {
    CoreMeshAssetRuntimeDocument document;
    CoreMeshAssetRuntimeVertex vertices[BALL_COLLISION_REPRESENTATION_FIXTURE_3D_MAX_SOURCE_VERTICES];
    CoreMeshAssetRuntimeTriangle triangles[BALL_COLLISION_REPRESENTATION_FIXTURE_3D_MAX_SOURCE_TRIANGLES];
} BallCollisionRepresentationSourceDocument3D;

const BallCollisionRepresentationFixture3D*
ball_collision_representation_fixture_3d_get(
    BallCollisionRepresentationFixtureId3D id);
bool ball_collision_representation_fixture_3d_build_source_document(
    const BallCollisionRepresentationFixture3D* fixture,
    BallCollisionRepresentationSourceDocument3D* output);
/* Canonical right-handed Z-up source. The legacy builder above remains the
 * frozen Y-up v1 artifact path. */
bool ball_collision_representation_fixture_3d_build_source_document_z_up(
    const BallCollisionRepresentationFixture3D* fixture,
    BallCollisionRepresentationSourceDocument3D* output);
bool ball_collision_representation_fixture_3d_reference_polygon(
    const BallCollisionRepresentationFixture3D* fixture,
    size_t child_index,
    BallCollisionRepresentationPoint2D* output_points,
    size_t output_capacity,
    size_t* output_count);
bool ball_collision_representation_fixture_3d_point_inside_source(
    const BallCollisionRepresentationFixture3D* fixture,
    BallCollisionRepresentationPoint2D point);

#endif
