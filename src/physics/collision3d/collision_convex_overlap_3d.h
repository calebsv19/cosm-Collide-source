#ifndef BALL_COLLISION_CONVEX_OVERLAP_3D_H
#define BALL_COLLISION_CONVEX_OVERLAP_3D_H
#include "physics/collision3d/collision_convex_asset_3d.h"
#include <stdint.h>
typedef struct BallConvexOverlap3D {
 double pairwise_volume_upper_m3;
 double numeric_margin_m;
 size_t tested_pairs,positive_aabb_pairs;
 uint64_t work;
} BallConvexOverlap3D;
/* Bounded floating-margin outer half-space intersection of convex children.
 * The sum of pairwise volumes upper-bounds redundant union volume, including
 * triple intersections. Not an exact-arithmetic or arbitrary-mesh certificate.
 * All parts share one Cartesian metre frame. Atomic refusal on budget/capacity. */
bool ball_collision_convex_overlap_3d_measure(const BallCollisionConvexAsset3D *parts,
 size_t count,uint64_t maximum_work,BallConvexOverlap3D *out);
#endif
