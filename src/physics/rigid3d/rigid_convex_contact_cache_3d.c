#include "physics/rigid3d/rigid_convex_contact_cache_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static BallCollisionQuat3D quat_normalize(BallCollisionQuat3D q) {
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    return length > 0.0
        ? (BallCollisionQuat3D){q.w/length, q.x/length, q.y/length, q.z/length}
        : ball_collision_quat3d_identity();
}

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static BallCollisionVec3 quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionQuat3D n = quat_normalize(q);
    const BallCollisionQuat3D p = {0.0, v.x, v.y, v.z};
    const BallCollisionQuat3D c = {n.w, -n.x, -n.y, -n.z};
    const BallCollisionQuat3D r = quat_mul(quat_mul(n, p), c);
    return ball_collision_vec3(r.x, r.y, r.z);
}

static BallCollisionVec3 local_anchor(const BallRigidBody3D* body, BallCollisionVec3 world_point) {
    const BallCollisionQuat3D q = quat_normalize(body->orientation);
    const BallCollisionQuat3D inverse = {q.w, -q.x, -q.y, -q.z};
    return quat_rotate(inverse, ball_collision_geometry_vec3_sub(world_point, body->position_m));
}

static double anchor_distance(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(a, b));
}

static void clear_pair(BallRigid3DContactCache* cache, int pair_index, bool evicted) {
    BallRigid3DContactCachePair* pair = &cache->pairs[pair_index];
    if (pair->active) {
        for (int i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS; ++i) {
            if (pair->points[i].active) ++cache->diagnostics.point_retirements;
        }
        if (evicted) ++cache->diagnostics.pair_evictions;
    }
    memset(pair, 0, sizeof(*pair));
}

static void clear_points(BallRigid3DContactCache* cache, BallRigid3DContactCachePair* pair) {
    for (int i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS; ++i) {
        if (pair->points[i].active) ++cache->diagnostics.point_retirements;
        memset(&pair->points[i], 0, sizeof(pair->points[i]));
    }
}

void ball_rigid3d_contact_cache_init(BallRigid3DContactCache* cache) {
    if (cache == NULL) return;
    memset(cache, 0, sizeof(*cache));
    cache->ttl_frames = BALL_RIGID3D_CONTACT_CACHE_DEFAULT_TTL_FRAMES;
    cache->exact_anchor_tolerance_m = 0.05;
    cache->fallback_anchor_tolerance_m = 0.025;
    cache->minimum_normal_alignment = 0.80;
    cache->next_generation = 1;
}

void ball_rigid3d_contact_cache_clear(BallRigid3DContactCache* cache) {
    ball_rigid3d_contact_cache_init(cache);
}

bool ball_rigid3d_contact_cache_advance(BallRigid3DContactCache* cache, unsigned long frame) {
    if (cache == NULL || cache->ttl_frames == 0 ||
        !(cache->exact_anchor_tolerance_m > 0.0) || !(cache->fallback_anchor_tolerance_m > 0.0) ||
        !isfinite(cache->exact_anchor_tolerance_m) || !isfinite(cache->fallback_anchor_tolerance_m) ||
        cache->fallback_anchor_tolerance_m > cache->exact_anchor_tolerance_m ||
        !isfinite(cache->minimum_normal_alignment) || cache->minimum_normal_alignment < -1.0 ||
        cache->minimum_normal_alignment > 1.0) return false;
    if (cache->frame_initialized && frame < cache->current_frame) return false;
    if (cache->frame_initialized && frame == cache->current_frame) return true;
    cache->frame_initialized = true;
    cache->current_frame = frame;
    ++cache->diagnostics.frame_advances;
    for (int pair_index = 0; pair_index < BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS; ++pair_index) {
        BallRigid3DContactCachePair* pair = &cache->pairs[pair_index];
        if (!pair->active) continue;
        if (frame - pair->last_seen_frame > cache->ttl_frames) {
            clear_pair(cache, pair_index, true);
            continue;
        }
        for (int point_index = 0; point_index < BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS; ++point_index) {
            BallRigid3DContactCachePoint* point = &pair->points[point_index];
            if (point->active && frame - point->last_seen_frame > cache->ttl_frames) {
                memset(point, 0, sizeof(*point));
                ++cache->diagnostics.point_retirements;
            }
        }
    }
    return true;
}

static int find_pair(const BallRigid3DContactCache* cache, int low, int high) {
    for (int i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS; ++i) {
        if (cache->pairs[i].active && cache->pairs[i].body_id_low == low &&
            cache->pairs[i].body_id_high == high) return i;
    }
    return -1;
}

static int allocate_pair(BallRigid3DContactCache* cache) {
    int oldest = 0;
    for (int i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS; ++i) {
        if (!cache->pairs[i].active) return i;
        if (cache->pairs[i].last_seen_frame < cache->pairs[oldest].last_seen_frame) oldest = i;
    }
    clear_pair(cache, oldest, true);
    return oldest;
}

static unsigned long claim_generation(BallRigid3DContactCache* cache) {
    const unsigned long generation = cache->next_generation;
    if (generation == 0 || generation == ~0UL) return 0;
    ++cache->next_generation;
    return generation;
}

static bool point_used(const BallRigid3DContactCacheBinding* binding, int slot) {
    for (int i = 0; i < binding->point_count; ++i) {
        if (binding->point_slots[i] == slot) return true;
    }
    return false;
}

static bool fallback_feature_family_matches(
    unsigned int cached_feature_id, unsigned int incoming_feature_id) {
    const unsigned int cached_kind = cached_feature_id >> 28;
    const unsigned int incoming_kind = incoming_feature_id >> 28;
    if (cached_kind == incoming_kind) return true;
    const bool cached_face =
        cached_kind == (unsigned int)BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A ||
        cached_kind == (unsigned int)BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B;
    const bool incoming_face =
        incoming_kind == (unsigned int)BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A ||
        incoming_kind == (unsigned int)BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B;
    return cached_face && incoming_face;
}

static int best_point_match(
    const BallRigid3DContactCache* cache,
    const BallRigid3DContactCachePair* pair,
    const BallRigid3DContactCacheBinding* binding,
    unsigned int feature_id,
    BallCollisionVec3 low_anchor,
    BallCollisionVec3 high_anchor,
    bool exact) {
    int best = -1;
    double best_score = INFINITY;
    const double tolerance = (exact ? cache->exact_anchor_tolerance_m :
        cache->fallback_anchor_tolerance_m) * pair->anchor_tolerance_scale;
    for (int i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS; ++i) {
        const BallRigid3DContactCachePoint* point = &pair->points[i];
        if (!point->active || point_used(binding, i) ||
            (exact && point->feature_id != feature_id) ||
            (!exact && !fallback_feature_family_matches(
                point->feature_id, feature_id))) continue;
        const double low_distance = anchor_distance(point->local_anchor_low, low_anchor);
        const double high_distance = anchor_distance(point->local_anchor_high, high_anchor);
        if (low_distance > tolerance || high_distance > tolerance) continue;
        const double score = low_distance + high_distance;
        if (score < best_score) { best = i; best_score = score; }
    }
    return best;
}

static int allocate_point(BallRigid3DContactCache* cache, BallRigid3DContactCachePair* pair,
    const BallRigid3DContactCacheBinding* binding) {
    int oldest = -1;
    for (int i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS; ++i) {
        if (!pair->points[i].active) return i;
        if (point_used(binding, i)) continue;
        if (oldest < 0 || pair->points[i].last_seen_frame < pair->points[oldest].last_seen_frame ||
            (pair->points[i].last_seen_frame == pair->points[oldest].last_seen_frame &&
             pair->points[i].accumulated_normal_impulse < pair->points[oldest].accumulated_normal_impulse)) oldest = i;
    }
    if (oldest >= 0) {
        ++cache->diagnostics.point_replacements;
        memset(&pair->points[oldest], 0, sizeof(pair->points[oldest]));
    }
    return oldest;
}

bool ball_rigid3d_contact_cache_bind_manifold(
    BallRigid3DContactCache* cache, unsigned long frame,
    const BallRigidBody3D* body_a, const BallRigidBody3D* body_b,
    const BallConvexSupportManifold3D* manifold,
    BallRigid3DContactCacheBinding* out_binding) {
    return ball_rigid3d_contact_cache_bind_manifold_scaled(
        cache, frame, body_a, body_b, manifold, 1.0, out_binding);
}

bool ball_rigid3d_contact_cache_bind_manifold_scaled(
    BallRigid3DContactCache* cache, unsigned long frame,
    const BallRigidBody3D* body_a, const BallRigidBody3D* body_b,
    const BallConvexSupportManifold3D* manifold, double anchor_tolerance_scale,
    BallRigid3DContactCacheBinding* out_binding) {
    if (cache == NULL || body_a == NULL || body_b == NULL || manifold == NULL || out_binding == NULL ||
        body_a == body_b || body_a->id == body_b->id || !ball_rigid_body_validate_3d(body_a) ||
        !ball_rigid_body_validate_3d(body_b) || !ball_convex_manifold_3d_validate(manifold) ||
        !(anchor_tolerance_scale > 0.0) || !isfinite(anchor_tolerance_scale) ||
        !isfinite(cache->exact_anchor_tolerance_m * anchor_tolerance_scale) ||
        !isfinite(cache->fallback_anchor_tolerance_m * anchor_tolerance_scale) ||
        !ball_rigid3d_contact_cache_advance(cache, frame)) return false;
    memset(out_binding, 0, sizeof(*out_binding));
    for (int i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS; ++i) out_binding->point_slots[i] = -1;
    const bool reversed = body_a->id > body_b->id;
    const BallRigidBody3D* low_body = reversed ? body_b : body_a;
    const BallRigidBody3D* high_body = reversed ? body_a : body_b;
    int pair_index = find_pair(cache, low_body->id, high_body->id);
    const bool new_pair = pair_index < 0;
    if (pair_index >= 0) ++cache->diagnostics.pair_hits;
    else {
        pair_index = allocate_pair(cache);
        BallRigid3DContactCachePair* pair = &cache->pairs[pair_index];
        const unsigned long generation = claim_generation(cache);
        if (generation == 0) return false;
        pair->active = true;
        pair->generation = generation;
        pair->body_id_low = low_body->id;
        pair->body_id_high = high_body->id;
        pair->anchor_tolerance_scale = anchor_tolerance_scale;
        ++cache->diagnostics.pair_misses;
    }
    BallRigid3DContactCachePair* pair = &cache->pairs[pair_index];
    const double scale_difference = fabs(
        pair->anchor_tolerance_scale - anchor_tolerance_scale);
    const double scale_reference = fmax(
        pair->anchor_tolerance_scale, anchor_tolerance_scale);
    if (!new_pair && scale_difference > 1.0e-12 * scale_reference) {
        clear_points(cache, pair);
        pair->anchor_tolerance_scale = anchor_tolerance_scale;
        ++cache->diagnostics.scale_resets;
        out_binding->scale_reset = true;
    }
    out_binding->anchor_tolerance_scale = anchor_tolerance_scale;
    const BallCollisionVec3 canonical_normal = reversed
        ? ball_collision_geometry_vec3_scale(manifold->normal_from_a_to_b, -1.0)
        : manifold->normal_from_a_to_b;
    if (new_pair) {
        pair->canonical_normal_low_to_high = canonical_normal;
    } else if (ball_collision_geometry_vec3_dot(
            pair->canonical_normal_low_to_high, canonical_normal) < cache->minimum_normal_alignment) {
        clear_points(cache, pair);
        ++cache->diagnostics.normal_resets;
        pair->canonical_normal_low_to_high = canonical_normal;
    } else {
        pair->canonical_normal_low_to_high = canonical_normal;
    }
    for (int point_index = 0; point_index < BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS; ++point_index) {
        BallRigid3DContactCachePoint* point = &pair->points[point_index];
        if (!point->active) continue;
        point->accumulated_tangent_impulse_low_to_high = ball_collision_geometry_vec3_sub(
            point->accumulated_tangent_impulse_low_to_high,
            ball_collision_geometry_vec3_scale(canonical_normal,
                ball_collision_geometry_vec3_dot(
                    point->accumulated_tangent_impulse_low_to_high, canonical_normal)));
    }
    pair->last_seen_frame = frame;
    out_binding->input_order_reversed = reversed;
    out_binding->pair_slot = pair_index;
    out_binding->pair_generation = pair->generation;
    for (int point_index = 0; point_index < manifold->point_count; ++point_index) {
        const BallConvexManifoldPoint3D* source = &manifold->points[point_index];
        const BallCollisionVec3 low_anchor = local_anchor(low_body, source->point_m);
        const BallCollisionVec3 high_anchor = local_anchor(high_body, source->point_m);
        int slot = best_point_match(cache, pair, out_binding, source->feature_id,
            low_anchor, high_anchor, true);
        if (slot >= 0) {
            ++out_binding->exact_matches;
            ++cache->diagnostics.exact_point_matches;
        } else {
            slot = best_point_match(cache, pair, out_binding, source->feature_id,
                low_anchor, high_anchor, false);
            if (slot >= 0) {
                ++out_binding->anchor_matches;
                ++cache->diagnostics.anchor_point_matches;
            } else {
                slot = allocate_point(cache, pair, out_binding);
                if (slot < 0) return false;
                const unsigned long generation = claim_generation(cache);
                if (generation == 0) return false;
                pair->points[slot].generation = generation;
                ++out_binding->new_points;
                ++cache->diagnostics.new_points;
            }
        }
        BallRigid3DContactCachePoint* destination = &pair->points[slot];
        destination->active = true;
        destination->feature_id = source->feature_id;
        destination->local_anchor_low = low_anchor;
        destination->local_anchor_high = high_anchor;
        destination->last_seen_frame = frame;
        out_binding->point_slots[point_index] = slot;
        out_binding->point_generations[point_index] = destination->generation;
        ++out_binding->point_count;
    }
    out_binding->valid = true;
    return ball_rigid3d_contact_cache_validate(cache);
}

static bool binding_point(
    const BallRigid3DContactCache* cache, const BallRigid3DContactCacheBinding* binding,
    int manifold_point_index, const BallRigid3DContactCachePoint** out_point) {
    if (cache == NULL || binding == NULL || out_point == NULL || !binding->valid ||
        binding->pair_slot < 0 || binding->pair_slot >= BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS ||
        manifold_point_index < 0 || manifold_point_index >= binding->point_count) return false;
    const int slot = binding->point_slots[manifold_point_index];
    if (slot < 0 || slot >= BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS ||
        !cache->pairs[binding->pair_slot].active ||
        cache->pairs[binding->pair_slot].generation != binding->pair_generation ||
        !cache->pairs[binding->pair_slot].points[slot].active ||
        cache->pairs[binding->pair_slot].points[slot].generation !=
            binding->point_generations[manifold_point_index]) return false;
    *out_point = &cache->pairs[binding->pair_slot].points[slot];
    return true;
}

bool ball_rigid3d_contact_cache_read_impulse(
    const BallRigid3DContactCache* cache, const BallRigid3DContactCacheBinding* binding,
    int manifold_point_index, double* out_impulse) {
    const BallRigid3DContactCachePoint* point = NULL;
    if (out_impulse == NULL || !binding_point(cache, binding, manifold_point_index, &point)) return false;
    *out_impulse = point->accumulated_normal_impulse;
    return isfinite(*out_impulse) && *out_impulse >= 0.0;
}

bool ball_rigid3d_contact_cache_read_impulses(
    const BallRigid3DContactCache* cache, const BallRigid3DContactCacheBinding* binding,
    int manifold_point_index, double* out_normal_impulse,
    BallCollisionVec3* out_tangent_impulse) {
    const BallRigid3DContactCachePoint* point = NULL;
    if (out_normal_impulse == NULL || out_tangent_impulse == NULL ||
        !binding_point(cache, binding, manifold_point_index, &point)) return false;
    *out_normal_impulse = point->accumulated_normal_impulse;
    *out_tangent_impulse = binding->input_order_reversed
        ? ball_collision_geometry_vec3_scale(
            point->accumulated_tangent_impulse_low_to_high, -1.0)
        : point->accumulated_tangent_impulse_low_to_high;
    return isfinite(*out_normal_impulse) && *out_normal_impulse >= 0.0 &&
        isfinite(out_tangent_impulse->x) && isfinite(out_tangent_impulse->y) &&
        isfinite(out_tangent_impulse->z);
}

bool ball_rigid3d_contact_cache_claim_warm_start(
    BallRigid3DContactCache* cache, const BallRigid3DContactCacheBinding* binding,
    int manifold_point_index, double* out_impulse, bool* out_should_apply) {
    BallCollisionVec3 unused_tangent;
    return ball_rigid3d_contact_cache_claim_warm_start_impulses(cache, binding,
        manifold_point_index, out_impulse, &unused_tangent, out_should_apply);
}

bool ball_rigid3d_contact_cache_claim_warm_start_impulses(
    BallRigid3DContactCache* cache, const BallRigid3DContactCacheBinding* binding,
    int manifold_point_index, double* out_normal_impulse,
    BallCollisionVec3* out_tangent_impulse, bool* out_should_apply) {
    const BallRigid3DContactCachePoint* point = NULL;
    if (out_normal_impulse == NULL || out_tangent_impulse == NULL || out_should_apply == NULL ||
        !binding_point(cache, binding, manifold_point_index, &point) ||
        !ball_rigid3d_contact_cache_read_impulses(cache, binding, manifold_point_index,
            out_normal_impulse, out_tangent_impulse)) return false;
    BallRigid3DContactCachePoint* mutable_point =
        &cache->pairs[binding->pair_slot].points[binding->point_slots[manifold_point_index]];
    *out_should_apply = !mutable_point->warm_start_frame_initialized ||
        mutable_point->last_warm_start_frame != cache->current_frame;
    mutable_point->warm_start_frame_initialized = true;
    mutable_point->last_warm_start_frame = cache->current_frame;
    return true;
}

bool ball_rigid3d_contact_cache_write_impulse(
    BallRigid3DContactCache* cache, const BallRigid3DContactCacheBinding* binding,
    int manifold_point_index, double impulse) {
    const BallRigid3DContactCachePoint* point = NULL;
    if (!isfinite(impulse) || impulse < 0.0 ||
        !binding_point(cache, binding, manifold_point_index, &point)) return false;
    BallRigid3DContactCachePoint* mutable_point =
        &cache->pairs[binding->pair_slot].points[binding->point_slots[manifold_point_index]];
    mutable_point->accumulated_normal_impulse = impulse;
    return true;
}

bool ball_rigid3d_contact_cache_write_impulses(
    BallRigid3DContactCache* cache, const BallRigid3DContactCacheBinding* binding,
    int manifold_point_index, double normal_impulse, BallCollisionVec3 tangent_impulse) {
    const BallRigid3DContactCachePoint* point = NULL;
    if (!isfinite(normal_impulse) || normal_impulse < 0.0 ||
        !isfinite(tangent_impulse.x) || !isfinite(tangent_impulse.y) ||
        !isfinite(tangent_impulse.z) ||
        !binding_point(cache, binding, manifold_point_index, &point)) return false;
    const BallRigid3DContactCachePair* pair = &cache->pairs[binding->pair_slot];
    const BallCollisionVec3 canonical_tangent = binding->input_order_reversed
        ? ball_collision_geometry_vec3_scale(tangent_impulse, -1.0) : tangent_impulse;
    if (fabs(ball_collision_geometry_vec3_dot(
            canonical_tangent, pair->canonical_normal_low_to_high)) >
        1.0e-7 * (1.0 + ball_collision_geometry_vec3_length(canonical_tangent))) return false;
    BallRigid3DContactCachePoint* mutable_point =
        &cache->pairs[binding->pair_slot].points[binding->point_slots[manifold_point_index]];
    mutable_point->accumulated_normal_impulse = normal_impulse;
    mutable_point->accumulated_tangent_impulse_low_to_high = canonical_tangent;
    return true;
}

static bool finite_vec(BallCollisionVec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

bool ball_rigid3d_contact_cache_validate(const BallRigid3DContactCache* cache) {
    if (cache == NULL || cache->ttl_frames == 0 || !(cache->exact_anchor_tolerance_m > 0.0) ||
        !(cache->fallback_anchor_tolerance_m > 0.0) ||
        !isfinite(cache->exact_anchor_tolerance_m) ||
        !isfinite(cache->fallback_anchor_tolerance_m) ||
        cache->fallback_anchor_tolerance_m > cache->exact_anchor_tolerance_m ||
        !isfinite(cache->minimum_normal_alignment) || cache->minimum_normal_alignment < -1.0 ||
        cache->minimum_normal_alignment > 1.0 || cache->next_generation == 0 ||
        cache->next_generation == ~0UL) return false;
    for (int i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS; ++i) {
        const BallRigid3DContactCachePair* pair = &cache->pairs[i];
        if (!pair->active) continue;
        if (pair->generation == 0 || pair->generation >= cache->next_generation ||
            pair->body_id_low >= pair->body_id_high ||
            !(pair->anchor_tolerance_scale > 0.0) ||
            !isfinite(pair->anchor_tolerance_scale) ||
            (cache->frame_initialized && pair->last_seen_frame > cache->current_frame) ||
            !finite_vec(pair->canonical_normal_low_to_high) ||
            fabs(ball_collision_geometry_vec3_length(pair->canonical_normal_low_to_high) - 1.0) > 1.0e-6) return false;
        for (int j = i + 1; j < BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS; ++j) {
            if (cache->pairs[j].active && cache->pairs[j].body_id_low == pair->body_id_low &&
                cache->pairs[j].body_id_high == pair->body_id_high) return false;
        }
        for (int p = 0; p < BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS; ++p) {
            const BallRigid3DContactCachePoint* point = &pair->points[p];
            if (!point->active) continue;
            if (point->generation == 0 || point->generation >= cache->next_generation ||
                point->feature_id == 0 || !finite_vec(point->local_anchor_low) ||
                !finite_vec(point->local_anchor_high) || !isfinite(point->accumulated_normal_impulse) ||
                !finite_vec(point->accumulated_tangent_impulse_low_to_high) ||
                point->accumulated_normal_impulse < 0.0 || point->last_seen_frame > pair->last_seen_frame ||
                fabs(ball_collision_geometry_vec3_dot(
                    point->accumulated_tangent_impulse_low_to_high,
                    pair->canonical_normal_low_to_high)) >
                    1.0e-7 * (1.0 + ball_collision_geometry_vec3_length(
                        point->accumulated_tangent_impulse_low_to_high))) return false;
            if (point->warm_start_frame_initialized &&
                point->last_warm_start_frame > cache->current_frame) return false;
        }
    }
    return true;
}

bool ball_rigid3d_contact_cache_write_summary(
    const BallRigid3DContactCache* cache, char* buffer, size_t buffer_size) {
    if (!ball_rigid3d_contact_cache_validate(cache) || buffer == NULL || buffer_size == 0) return false;
    int active_pairs = 0;
    int active_points = 0;
    int tangent_points = 0;
    double tangent_impulse_sum = 0.0;
    for (int i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS; ++i) {
        if (!cache->pairs[i].active) continue;
        ++active_pairs;
        for (int p = 0; p < BALL_RIGID3D_CONTACT_CACHE_MAX_POINTS; ++p)
            if (cache->pairs[i].points[p].active) {
                ++active_points;
                const double tangent_magnitude = ball_collision_geometry_vec3_length(
                    cache->pairs[i].points[p].accumulated_tangent_impulse_low_to_high);
                tangent_impulse_sum += tangent_magnitude;
                if (tangent_magnitude > 1.0e-12) ++tangent_points;
            }
    }
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_contact_cache frame=%lu pairs=%d points=%d tangent_points=%d tangent_impulse=%.6f pair_hits=%lu pair_misses=%lu exact=%lu anchor=%lu new=%lu replacements=%lu retired=%lu evictions=%lu normal_resets=%lu scale_resets=%lu",
        cache->current_frame, active_pairs, active_points, tangent_points, tangent_impulse_sum,
        cache->diagnostics.pair_hits,
        cache->diagnostics.pair_misses, cache->diagnostics.exact_point_matches,
        cache->diagnostics.anchor_point_matches, cache->diagnostics.new_points,
        cache->diagnostics.point_replacements, cache->diagnostics.point_retirements,
        cache->diagnostics.pair_evictions, cache->diagnostics.normal_resets,
        cache->diagnostics.scale_resets);
    return written >= 0 && (size_t)written < buffer_size;
}
