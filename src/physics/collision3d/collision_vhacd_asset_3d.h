#ifndef BALL_COLLISION_VHACD_ASSET_3D_H
#define BALL_COLLISION_VHACD_ASSET_3D_H

#include "physics/collision3d/collision_compound_source_mass_3d.h"
#include "physics/collision3d/collision_compound_principal_3d.h"
#include "physics/collision3d/collision_vhacd_backend_3d.h"
#include "physics/collision3d/collision_owned_quality_3d.h"
#include "physics/collision3d/collision_child_mask_3d.h"

typedef struct BallCollisionVhacdAssetConfig3D {
    BallCollisionVhacdConfig3D backend;
    double provenance_relative_tolerance;
    double maximum_aggregate_hull_volume_bias;
    bool source_partition_refinement;
    bool source_boundary_refinement;
    bool source_joint_repartition;
    bool source_owned_representation;
    bool source_feature_refinement;
    bool source_thin_grouping;
    bool source_connected_grouping;
    bool source_outline_refinement;
    bool source_outline_joint;
    bool source_patch_candidate;
} BallCollisionVhacdAssetConfig3D;

typedef struct BallCollisionVhacdProvenance3D {
    size_t source_triangle_count;
    uint64_t* source_triangle_hash_by_triangle;
    size_t* primary_child_by_triangle;
    BallCollisionChildMask3D* child_mask_by_triangle;
    size_t assigned_triangle_count;
    size_t unassigned_triangle_count;
    size_t multiply_assigned_triangle_count;
    double coverage_ratio;
    double maximum_surface_plane_error_m;
    BallCollisionChildMask3D* proximity_mask_by_triangle;
    size_t proximity_multiply_assigned_triangle_count;
    double maximum_centroid_distance_m;
} BallCollisionVhacdProvenance3D;

typedef struct BallCollisionVhacdAsset3D {
    char asset_id[64];
    BallCollisionVhacdAssetConfig3D config;
    size_t part_count;
    BallCollisionConvexAsset3D* parts;
    BallCollisionCompoundAsset3D compound;
    BallCollisionVhacdProvenance3D provenance;
    /* Readback provenance only: preserve sourcejoint1 on reserialization.
     * New builds always use the current sourcejoint recipe. */
    bool legacy_source_joint_recipe;
    bool legacy_source_feature_recipe;
    BallOwnedQuality3D quality;
    uint64_t source_hash;
    uint64_t settings_hash;
    uint64_t output_hash;
    double source_volume_m3;
    BallCollisionVec3 source_center_of_mass_m;
    BallCollisionMat3D source_unit_mass_inertia_center_m2;
    bool compound_principalized;
    BallCollisionPrincipalFrame3D principal_frame;
    double aggregate_hull_volume_m3;
    double aggregate_hull_volume_bias;
} BallCollisionVhacdAsset3D;

typedef enum BallCollisionVhacdAssetFailure3D {
    BALL_COLLISION_VHACD_ASSET_FAILURE_3D_NONE = 0,
    BALL_COLLISION_VHACD_ASSET_FAILURE_3D_INVALID_SOURCE,
    BALL_COLLISION_VHACD_ASSET_FAILURE_3D_INVALID_CONFIG,
    BALL_COLLISION_VHACD_ASSET_FAILURE_3D_ALLOCATION,
    BALL_COLLISION_VHACD_ASSET_FAILURE_3D_BACKEND,
    BALL_COLLISION_VHACD_ASSET_FAILURE_3D_PART,
    BALL_COLLISION_VHACD_ASSET_FAILURE_3D_COMPOUND,
    BALL_COLLISION_VHACD_ASSET_FAILURE_3D_PROVENANCE,
    BALL_COLLISION_VHACD_ASSET_FAILURE_3D_VOLUME_BUDGET,
    BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_INPUT,
    BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_HULL,
    BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_PATCH,
    BALL_COLLISION_VHACD_ASSET_FAILURE_3D_CANDIDATE_SOURCE_VERTICES
} BallCollisionVhacdAssetFailure3D;

BallCollisionVhacdAssetConfig3D ball_collision_vhacd_asset_3d_default_config(void);
void ball_collision_vhacd_asset_3d_init(BallCollisionVhacdAsset3D* asset);
void ball_collision_vhacd_asset_3d_free(BallCollisionVhacdAsset3D* asset);
/* Proposal clouds are source-bound input, never accepted collision assets. */
typedef struct BallCollisionVhacdCandidate3D {
    uint64_t source_hash,construction_work;
    size_t part_count;
    BallCollisionVhacdHull3D *parts;
} BallCollisionVhacdCandidate3D;
bool ball_collision_vhacd_asset_3d_build_candidate(
    const BallCollisionMeshSource3D *source,
    const BallCollisionVhacdAssetConfig3D *config,
    const BallCollisionVhacdCandidate3D *candidate,
    BallCollisionVhacdAsset3D *out_asset,
    BallCollisionVhacdAssetFailure3D *out_failure);
bool ball_collision_vhacd_asset_3d_build(
    const BallCollisionMeshSource3D* source,
    const BallCollisionVhacdAssetConfig3D* config,
    BallCollisionVhacdAsset3D* out_asset,
    BallCollisionVhacdAssetFailure3D* out_failure);
bool ball_collision_vhacd_asset_3d_validate(
    const BallCollisionVhacdAsset3D* asset);
/* New-profile geometric admission; construction/validate alone are structural.
 * Requires unique complete source ownership, all four continuous bounds and
 * the independent overlap budget, plus original child/vertex/mass constraints.
 * Native scene/dynamics qualification remains separate. */
bool ball_collision_vhacd_asset_3d_owned_geometry_passes(const BallCollisionVhacdAsset3D* asset);
const char* ball_collision_vhacd_asset_failure_3d_name(
    BallCollisionVhacdAssetFailure3D failure);

#endif
