#ifndef BALL_COLLISION_REPRESENTATION_METRICS_3D_H
#define BALL_COLLISION_REPRESENTATION_METRICS_3D_H

#include "physics/collision3d/collision_representation_set_3d.h"

enum { BALL_COLLISION_REPRESENTATION_METRICS_3D_GRID = 96 };

typedef struct BallCollisionRepresentationRoleMetrics3D {
    size_t child_count;
    size_t source_samples;
    size_t exterior_samples;
    size_t gap_samples;
    size_t fill_samples;
    size_t multiply_covered_samples;
    double gap_ratio;
    double fill_ratio;
    double overlap_ratio;
    double aggregate_child_volume_bias;
    double silhouette_mismatch_ratio;
    bool cavity_probe_clear;
    uint64_t silhouette_hash;
} BallCollisionRepresentationRoleMetrics3D;

typedef struct BallCollisionRepresentationMetrics3D {
    BallCollisionRepresentationRoleMetrics3D roles[3];
    double compiler_surface_plane_error_m;
    double compiler_triangle_coverage_ratio;
    double compiler_triangle_ambiguous_ratio;
    bool reference_exact;
    bool compiler_within_fixture_thresholds;
    bool common_source_body;
    bool capacity_within_runtime_limit;
} BallCollisionRepresentationMetrics3D;

bool ball_collision_representation_metrics_3d_measure(
    const BallCollisionRepresentationSet3D* set,
    BallCollisionRepresentationMetrics3D* output);
bool ball_collision_representation_metrics_3d_write_silhouette_pgm(
    const BallCollisionRepresentationSet3D* set,
    BallCollisionRepresentationRole3D role,
    const char* path);
bool ball_collision_representation_metrics_3d_write_source_silhouette_pgm(
    const BallCollisionRepresentationSet3D* set,
    const char* path);

#endif
