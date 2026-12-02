#ifndef BALL_RIGID_COMPOUND_MANIFOLD_ADAPTER_3D_H
#define BALL_RIGID_COMPOUND_MANIFOLD_ADAPTER_3D_H

#include "physics/rigid3d/rigid_compound_contact_3d.h"

enum { BALL_RIGID3D_COMPOUND_MAX_MANIFOLDS_PER_PAIR = 4 };

typedef struct BallRigid3DCompoundContactClusters {
    size_t cluster_count;
    bool capacity_pressure;
    BallRigidCompoundContactSet3D
        clusters[BALL_RIGID3D_COMPOUND_MAX_MANIFOLDS_PER_PAIR];
} BallRigid3DCompoundContactClusters;

typedef struct BallRigid3DCompoundManifoldAdapterResult {
    size_t input_points;
    size_t aligned_points;
    size_t selected_points;
    size_t dropped_points;
    double support_span_m;
} BallRigid3DCompoundManifoldAdapterResult;

/* Reduces a compound contact cloud to a deterministic, spatially distributed
 * four-point manifold suitable for the persistent convex manifold solver. */
bool ball_rigid3d_compound_contacts_to_manifold(
    const BallRigidCompoundContactSet3D* contacts,
    double minimum_normal_alignment,
    BallConvexSupportManifold3D* out_manifold,
    BallRigid3DCompoundManifoldAdapterResult* out_result);

/* Partitions a concave compound pair into deterministic normal clusters so
 * independent child-hull directions are not collapsed into one constraint. */
bool ball_rigid3d_compound_contact_clusters(
    const BallRigidCompoundContactSet3D* contacts,
    double minimum_normal_alignment,
    BallRigid3DCompoundContactClusters* out_clusters);

#endif
