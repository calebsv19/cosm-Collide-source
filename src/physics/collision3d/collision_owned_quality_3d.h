#ifndef BALL_COLLISION_OWNED_QUALITY_3D_H
#define BALL_COLLISION_OWNED_QUALITY_3D_H
#include "physics/collision3d/collision_convex_overlap_3d.h"
#include "physics/collision3d/collision_geometry_certificate_3d.h"
typedef struct BallOwnedQuality3D {
 bool measured;
 double tolerance_m,maximum_overlap_ratio;
 uint64_t geometry_hash,source_hash,settings_hash;
 BallConvexOverlap3D overlap;
 BallGeometryCertificate3D direction[4];
 uint64_t work[4];
} BallOwnedQuality3D;
uint64_t ball_collision_owned_geometry_hash_3d(const BallCollisionConvexAsset3D *parts,size_t count);
/* Measures all four continuous directions under the existing embedded oriented
 * closed-boundary/floating-margin assumptions. Unknown is never acceptance. */
bool ball_collision_owned_quality_3d_measure(const BallCollisionMeshSource3D *source,
 const BallCollisionConvexAsset3D *parts,size_t count,double maximum_overlap_ratio,
 BallOwnedQuality3D *out);
bool ball_collision_owned_quality_3d_passes(const BallOwnedQuality3D *quality,double source_volume);
#endif
