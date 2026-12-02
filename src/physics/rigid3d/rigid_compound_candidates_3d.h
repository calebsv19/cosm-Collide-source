#ifndef BALL_RIGID_COMPOUND_CANDIDATES_3D_H
#define BALL_RIGID_COMPOUND_CANDIDATES_3D_H
#include "physics/rigid3d/rigid_compound_body_3d.h"
/* Storage/work is independent of representation capacity. Overfull queries
 * refuse; the scene retains its stricter496 aggregate candidate gate. */
enum { BALL_RIGID_COMPOUND_3D_MAX_CHILD_PAIRS = 4096 };
typedef struct BallRigidCompoundChildPair3D { size_t child_a,child_b; } BallRigidCompoundChildPair3D;
typedef struct BallRigidCompoundCandidateSet3D { size_t possible_pairs,aabb_tests,rejected_pairs,pair_count; BallRigidCompoundChildPair3D pairs[BALL_RIGID_COMPOUND_3D_MAX_CHILD_PAIRS]; } BallRigidCompoundCandidateSet3D;
bool ball_rigid3d_compound_candidates_3d(const BallRigid3DCompoundBody*a,const BallRigid3DCompoundBody*b,double padding_m,BallRigidCompoundCandidateSet3D*out);
/* Bounded, read-only batch admission. Each dynamic child's posed AABB is
 * expanded by its body's supplied motion envelope; statics use zero motion.
 * Padding is an upper bound on EVERY point's travel, including rotation.
 * It is supplied by the caller, not inferred from endpoint COM positions.
 * The function does no narrowphase work and never changes bodies/caches.
 * A capacity refusal reports the first over-budget count in out. */
typedef struct BallRigidCompoundCandidateWork3D {
    size_t possible_pairs, candidate_pairs, rejected_pairs, static_static_skips;
    bool capacity_pressure;
} BallRigidCompoundCandidateWork3D;
bool ball_rigid3d_compound_candidate_work_3d(
    BallRigid3DCompoundBody *const *bodies, size_t body_count,
    const double *motion_padding_m, double contact_padding_m,
    size_t pair_limit, BallRigidCompoundCandidateWork3D *out);
#endif
