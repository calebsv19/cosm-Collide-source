#ifndef BALL_BOUNCE_RIGID_CONVEX_CONTACT_CACHE_3D_H
#define BALL_BOUNCE_RIGID_CONVEX_CONTACT_CACHE_3D_H

#include "physics/rigid3d/rigid_capacity_3d.h"
#include <stdbool.h>
#include <stddef.h>

#include "physics/collision3d/collision_convex_manifold_3d.h"
#include "physics/rigid3d/rigid_body_3d.h"

enum {
    /* Storage must cover every pair in the bounded native profile. */
    BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS = BALL_RIGID3D_CAPACITY_PAIRS,
    BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS = BALL_CONVEX_MANIFOLD_3D_MAX_POINTS,
    BALL_RIGID3D_CONTACT_CACHE_DEFAULT_TTL_FRAMES = 2
};

typedef struct BallRigid3DContactCachePoint {
    bool active;
    unsigned long generation;
    unsigned int feature_id;
    BallCollisionVec3 local_anchor_low;
    BallCollisionVec3 local_anchor_high;
    double accumulated_normal_impulse;
    /* World-space impulse applied to the canonical high-id body. */
    BallCollisionVec3 accumulated_tangent_impulse_low_to_high;
    unsigned long last_seen_frame;
    bool warm_start_frame_initialized;
    unsigned long last_warm_start_frame;
} BallRigid3DContactCachePoint;

typedef struct BallRigid3DContactCachePair {
    bool active;
    unsigned long generation;
    int body_id_low;
    int body_id_high;
    unsigned long last_seen_frame;
    /* Dimensionless multiplier relative to the cache's canonical one-meter
     * anchor tolerances. Owned per pair so mixed scales can coexist. */
    double anchor_tolerance_scale;
    BallCollisionVec3 canonical_normal_low_to_high;
    BallRigid3DContactCachePoint points[BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS];
} BallRigid3DContactCachePair;

typedef struct BallRigid3DContactCacheDiagnostics {
    unsigned long frame_advances;
    unsigned long pair_hits;
    unsigned long pair_misses;
    unsigned long pair_evictions;
    unsigned long exact_point_matches;
    unsigned long anchor_point_matches;
    unsigned long new_points;
    unsigned long point_replacements;
    unsigned long point_retirements;
    unsigned long normal_resets;
    unsigned long scale_resets;
} BallRigid3DContactCacheDiagnostics;

typedef struct BallRigid3DContactCache {
    bool frame_initialized;
    unsigned long current_frame;
    unsigned int ttl_frames;
    double exact_anchor_tolerance_m;
    double fallback_anchor_tolerance_m;
    double minimum_normal_alignment;
    unsigned long next_generation;
    BallRigid3DContactCachePair pairs[BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS];
    BallRigid3DContactCacheDiagnostics diagnostics;
} BallRigid3DContactCache;

typedef struct BallRigid3DContactCacheBinding {
    bool valid;
    bool input_order_reversed;
    int pair_slot;
    unsigned long pair_generation;
    int point_count;
    int point_slots[BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS];
    unsigned long point_generations[BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS];
    int exact_matches;
    int anchor_matches;
    int new_points;
    double anchor_tolerance_scale;
    bool scale_reset;
} BallRigid3DContactCacheBinding;

void ball_rigid3d_contact_cache_init(BallRigid3DContactCache* cache);
void ball_rigid3d_contact_cache_clear(BallRigid3DContactCache* cache);
bool ball_rigid3d_contact_cache_advance(BallRigid3DContactCache* cache, unsigned long frame);
bool ball_rigid3d_contact_cache_bind_manifold(
    BallRigid3DContactCache* cache,
    unsigned long frame,
    const BallRigidBody3D* body_a,
    const BallRigidBody3D* body_b,
    const BallConvexSupportManifold3D* manifold,
    BallRigid3DContactCacheBinding* out_binding);
bool ball_rigid3d_contact_cache_bind_manifold_scaled(
    BallRigid3DContactCache* cache,
    unsigned long frame,
    const BallRigidBody3D* body_a,
    const BallRigidBody3D* body_b,
    const BallConvexSupportManifold3D* manifold,
    double anchor_tolerance_scale,
    BallRigid3DContactCacheBinding* out_binding);
bool ball_rigid3d_contact_cache_read_impulse(
    const BallRigid3DContactCache* cache,
    const BallRigid3DContactCacheBinding* binding,
    int manifold_point_index,
    double* out_impulse);
bool ball_rigid3d_contact_cache_read_impulses(
    const BallRigid3DContactCache* cache,
    const BallRigid3DContactCacheBinding* binding,
    int manifold_point_index,
    double* out_normal_impulse,
    BallCollisionVec3* out_tangent_impulse);
bool ball_rigid3d_contact_cache_claim_warm_start(
    BallRigid3DContactCache* cache,
    const BallRigid3DContactCacheBinding* binding,
    int manifold_point_index,
    double* out_impulse,
    bool* out_should_apply);
bool ball_rigid3d_contact_cache_claim_warm_start_impulses(
    BallRigid3DContactCache* cache,
    const BallRigid3DContactCacheBinding* binding,
    int manifold_point_index,
    double* out_normal_impulse,
    BallCollisionVec3* out_tangent_impulse,
    bool* out_should_apply);
bool ball_rigid3d_contact_cache_write_impulse(
    BallRigid3DContactCache* cache,
    const BallRigid3DContactCacheBinding* binding,
    int manifold_point_index,
    double impulse);
bool ball_rigid3d_contact_cache_write_impulses(
    BallRigid3DContactCache* cache,
    const BallRigid3DContactCacheBinding* binding,
    int manifold_point_index,
    double normal_impulse,
    BallCollisionVec3 tangent_impulse);
bool ball_rigid3d_contact_cache_validate(const BallRigid3DContactCache* cache);
bool ball_rigid3d_contact_cache_write_summary(
    const BallRigid3DContactCache* cache, char* buffer, size_t buffer_size);

#endif
