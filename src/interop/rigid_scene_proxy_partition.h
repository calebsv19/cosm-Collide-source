#ifndef BALL_RIGID_SCENE_PROXY_PARTITION_H
#define BALL_RIGID_SCENE_PROXY_PARTITION_H
#include "physics/collision3d/collision_convex_overlap_3d.h"
typedef struct BallRigidProxyDomain {size_t count; double planes[10][4];} BallRigidProxyDomain;
/* Independent vertex-support slab outer bound, using declared separators only
 * as candidate DIRECTIONS. Actual supports of both native solids decide width.
 * The caller retains its overlap threshold and bounded work allowance. */
bool ball_rigid_proxy_partition_overlap(const BallCollisionConvexAsset3D *parts,
 const BallRigidProxyDomain *domains,size_t count,uint64_t maximum_work,
 BallConvexOverlap3D *out);
#endif
