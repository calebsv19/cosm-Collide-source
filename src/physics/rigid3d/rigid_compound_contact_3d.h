#ifndef BALL_RIGID_COMPOUND_CONTACT_3D_H
#define BALL_RIGID_COMPOUND_CONTACT_3D_H
#include <stdint.h>
#include "physics/rigid3d/rigid_compound_candidates_3d.h"
#include "physics/collision3d/collision_convex_manifold_3d.h"
enum { BALL_RIGID_COMPOUND_3D_MAX_CONTACTS = 32 };
typedef struct BallRigidCompoundContactPoint3D { uint64_t feature_key; size_t child_a,child_b; BallCollisionVec3 point_m,normal_from_a_to_b; double penetration_depth_m; } BallRigidCompoundContactPoint3D;
typedef struct BallRigidCompoundContactSet3D {
    size_t child_pairs_tested, overlapping_child_pairs;
    size_t raw_points, merged_points, unique_points;
    size_t contact_count, dropped_points;
    bool capacity_pressure;
    BallRigidCompoundContactPoint3D contacts[BALL_RIGID_COMPOUND_3D_MAX_CONTACTS];
} BallRigidCompoundContactSet3D;
bool ball_rigid3d_compound_contacts_3d(const BallRigid3DCompoundBody*a,const BallRigid3DCompoundBody*b,const BallRigidCompoundCandidateSet3D*candidates,BallRigidCompoundContactSet3D*out);
#endif
