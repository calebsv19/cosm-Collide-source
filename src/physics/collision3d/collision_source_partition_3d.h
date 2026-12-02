#ifndef BALL_COLLISION_SOURCE_PARTITION_3D_H
#define BALL_COLLISION_SOURCE_PARTITION_3D_H
#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include <stdint.h>
/* Offline candidate construction, never an admission or physical certificate. */
typedef struct BallCollisionSourcePartitionConfig3D {
    size_t maximum_parts, maximum_vertices_per_part;
    double minimum_child_source_volume_ratio, target_relative_volume_error;
    double maximum_patch_distance_m;
    double provenance_relative_tolerance;
    bool boundary_refinement;
    bool joint_repartition;
    bool quality_refinement;
    bool feature_refinement;
    bool thin_feature_grouping;
    bool connected_thin_grouping;
    bool outline_refinement;
    bool outline_joint_repartition;
    uint64_t maximum_work;
} BallCollisionSourcePartitionConfig3D;
typedef struct BallCollisionSourcePartitionStats3D {
    size_t source_triangle_count, covered_source_triangles, split_count;
    size_t hull_calls, rejected_candidates;
    uint64_t work, geometry_hash;
    double maximum_patch_distance_m, aggregate_volume_m3, relative_volume_error;
    bool target_volume_met;
    /* Construction samples only, never complete geometry certificates. */
    bool boundary_refinement_attempted;
    size_t boundary_merge_count, boundary_split_count, boundary_query_refusals;
    size_t multiply_assigned_source_triangles;
    double maximum_sampled_intrusion_m;
    bool joint_refinement_attempted;
    size_t joint_trials, joint_repartitions;
    bool quality_refinement_attempted;
    size_t quality_split_count,quality_joint_count,quality_volume_repair_count;
    bool thin_grouping_attempted,thin_grouping_accepted;
    size_t connected_stage_calls,connected_surface_groups,connected_mixed_skips,connected_plane_candidates,connected_layer_splits;
    uint64_t connected_work;
    size_t outline_trials,outline_splits;
    uint64_t outline_work;
    size_t outline_joint_trials,outline_joint_commits;
    uint64_t outline_joint_work;
    size_t outline_joint_hull_refusals,outline_joint_small_refusals,outline_joint_patch_refusals,outline_joint_volume_refusals,outline_joint_coverage_refusals,outline_joint_gain_refusals;
    size_t thin_levels_discovered,thin_seed_parts,inside_cache_hits;
    size_t thin_hull_refusals,thin_small_refusals,thin_patch_refusals,thin_coverage_refusals;
    size_t feature_trials,feature_splits,feature_capacity_merges,feature_joint_repartitions;
} BallCollisionSourcePartitionStats3D;
typedef struct BallCollisionSourcePartition3D {
    size_t part_count;
    BallCollisionConvexAsset3D *parts;
    BallCollisionSourcePartitionStats3D stats;
} BallCollisionSourcePartition3D;
typedef enum BallCollisionSourcePartitionFailure3D {
    BALL_SOURCE_PARTITION_3D_NONE = 0,
    BALL_SOURCE_PARTITION_3D_INPUT,
    BALL_SOURCE_PARTITION_3D_CONFIG,
    BALL_SOURCE_PARTITION_3D_ALLOCATION,
    BALL_SOURCE_PARTITION_3D_HULL,
    BALL_SOURCE_PARTITION_3D_CAPACITY,
    BALL_SOURCE_PARTITION_3D_WORK,
    BALL_SOURCE_PARTITION_3D_PATCH_DISTANCE,
    BALL_SOURCE_PARTITION_3D_BOUNDARY_QUERY
} BallCollisionSourcePartitionFailure3D;
/* On success this callback owns a new strictly validated convex asset in out.
 * The caller's points are immutable. A refusal must leave out unchanged. */
typedef bool (*BallCollisionSourcePartitionHull3D)(const char *asset_id,
                                                   const BallCollisionVec3 *points,
                                                   size_t point_count, size_t maximum_vertices,
                                                   BallCollisionConvexAsset3D *out, void *user);
BallCollisionSourcePartitionConfig3D ball_collision_source_partition_3d_default_config(void);
void ball_collision_source_partition_3d_free(BallCollisionSourcePartition3D *result);
bool ball_collision_source_partition_3d_build(const BallCollisionMeshSource3D *source,
                                              const BallCollisionSourcePartitionConfig3D *config,
                                              BallCollisionSourcePartitionHull3D build_hull,
                                              void *user, BallCollisionSourcePartition3D *out,
                                              BallCollisionSourcePartitionFailure3D *failure);
#endif
