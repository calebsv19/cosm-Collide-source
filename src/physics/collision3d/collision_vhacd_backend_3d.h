#ifndef BALL_COLLISION_VHACD_BACKEND_3D_H
#define BALL_COLLISION_VHACD_BACKEND_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BALL_COLLISION_VHACD_BACKEND_VERSION "vhacd-4.1.0+22ec20a"
#define BALL_COLLISION_VHACD_THIN_FEATURE_VERSION "vhacd-4.1.0+22ec20a-thin1"
#define BALL_COLLISION_SOURCE_PARTITION_VERSION "vhacd-4.1.0+22ec20a-sourcepart2"
#define BALL_COLLISION_SOURCE_BOUNDARY_VERSION "vhacd-4.1.0+22ec20a-sourceboundary1"
#define BALL_COLLISION_SOURCE_FEATURE_LEGACY_VERSION "vhacd-4.1.0+22ec20a-sourcefeature1"
#define BALL_COLLISION_SOURCE_PATCH_VERSION "sourcepatch-1"
#define BALL_COLLISION_SOURCE_OUTLINE_JOINT_VERSION "vhacd-4.1.0+22ec20a-sourceoutlinejoint1"
#define BALL_COLLISION_SOURCE_OUTLINE_VERSION "vhacd-4.1.0+22ec20a-sourceoutline1"
#define BALL_COLLISION_SOURCE_CONNECTED_VERSION "vhacd-4.1.0+22ec20a-sourceconnected1"
#define BALL_COLLISION_SOURCE_LAYER_VERSION "vhacd-4.1.0+22ec20a-sourcelayer1"
#define BALL_COLLISION_SOURCE_FEATURE_VERSION "vhacd-4.1.0+22ec20a-sourcefeature2"
#define BALL_COLLISION_SOURCE_OWNED_VERSION "vhacd-4.1.0+22ec20a-sourceowned1"
#define BALL_COLLISION_SOURCE_JOINT_VERSION "vhacd-4.1.0+22ec20a-sourcejoint2"

typedef enum BallCollisionVhacdPreset3D {
    BALL_COLLISION_VHACD_PRESET_3D_PREVIEW = 0,
    BALL_COLLISION_VHACD_PRESET_3D_BALANCED,
    BALL_COLLISION_VHACD_PRESET_3D_HIGH_FIDELITY,
    BALL_COLLISION_VHACD_PRESET_3D_THIN_FEATURES
} BallCollisionVhacdPreset3D;

typedef struct BallCollisionVhacdConfig3D {
    uint32_t resolution;
    uint32_t maximum_hulls;
    uint32_t maximum_vertices_per_hull;
    uint32_t maximum_recursion_depth;
    uint32_t minimum_edge_length;
    double minimum_volume_percent_error;
    bool shrink_wrap;
    /* Explicit thin1 profile: exact indexed input; reversible <=8x axis stretch. */
    bool thin_feature_mode;
} BallCollisionVhacdConfig3D;

typedef struct BallCollisionVhacdInput3D {
    const double* points_xyz;
    size_t point_count;
    const uint32_t* triangle_indices;
    size_t triangle_count;
} BallCollisionVhacdInput3D;

typedef struct BallCollisionVhacdHull3D {
    size_t point_count;
    double* points_xyz;
    size_t triangle_count;
    uint32_t* triangle_indices;
    double upstream_volume;
} BallCollisionVhacdHull3D;

typedef struct BallCollisionVhacdResult3D {
    size_t hull_count;
    BallCollisionVhacdHull3D* hulls;
    uint64_t canonical_input_hash;
    uint64_t settings_hash;
    uint64_t canonical_output_hash;
} BallCollisionVhacdResult3D;

typedef enum BallCollisionVhacdFailure3D {
    BALL_COLLISION_VHACD_FAILURE_3D_NONE = 0,
    BALL_COLLISION_VHACD_FAILURE_3D_INVALID_INPUT,
    BALL_COLLISION_VHACD_FAILURE_3D_INVALID_CONFIG,
    BALL_COLLISION_VHACD_FAILURE_3D_ALLOCATION,
    BALL_COLLISION_VHACD_FAILURE_3D_BACKEND,
    BALL_COLLISION_VHACD_FAILURE_3D_EMPTY,
    BALL_COLLISION_VHACD_FAILURE_3D_OUTPUT_CAPACITY,
    BALL_COLLISION_VHACD_FAILURE_3D_INVALID_OUTPUT
} BallCollisionVhacdFailure3D;

BallCollisionVhacdConfig3D ball_collision_vhacd_config_3d(
    BallCollisionVhacdPreset3D preset);
const char* ball_collision_vhacd_backend_3d_version(
    const BallCollisionVhacdConfig3D* config);
/* Offline point-cloud constructor; strict child validation remains the caller's job.
 * Refusal leaves out unchanged. */
bool ball_collision_vhacd_hull_3d_from_points(const double* points_xyz,
    size_t point_count, uint32_t maximum_vertices, BallCollisionVhacdHull3D* out);
void ball_collision_vhacd_hull_3d_free(BallCollisionVhacdHull3D* hull);
void ball_collision_vhacd_result_3d_init(BallCollisionVhacdResult3D* result);
void ball_collision_vhacd_result_3d_free(BallCollisionVhacdResult3D* result);
/* Canonical source/settings identity only, without voxel decomposition. Uses
 * the same validation/canonicalization as decompose; outputs are atomic. */
bool ball_collision_vhacd_identity_3d(const BallCollisionVhacdInput3D* input,
    const BallCollisionVhacdConfig3D* config,uint64_t* source_hash,
    uint64_t* settings_hash,BallCollisionVhacdFailure3D* failure);
bool ball_collision_vhacd_decompose_3d(
    const BallCollisionVhacdInput3D* input,
    const BallCollisionVhacdConfig3D* config,
    BallCollisionVhacdResult3D* out_result,
    BallCollisionVhacdFailure3D* out_failure);
const char* ball_collision_vhacd_failure_3d_name(
    BallCollisionVhacdFailure3D failure);

#ifdef __cplusplus
}
#endif

#endif

#define BALL_COLLISION_SOURCE_JOINT_LEGACY_VERSION "vhacd-4.1.0+22ec20a-sourcejoint1"
