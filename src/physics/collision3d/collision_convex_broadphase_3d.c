#include "physics/collision3d/collision_convex_broadphase_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static BallCollisionConvexBroadphaseResult3D result_begin(
    int proxy_count, const BallCollisionConvexBroadphaseConfig3D* config) {
    BallCollisionConvexBroadphaseResult3D result = {
        .proxy_count = proxy_count,
        .pair_capacity = config != NULL ? config->pair_capacity : 0,
        .failure_source_a_index = -1,
        .failure_source_b_index = -1,
        .failure_body_a_id = -1,
        .failure_body_b_id = -1,
    };
    if (proxy_count >= 0 &&
        proxy_count <= BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PROXIES)
        result.possible_pairs = proxy_count * (proxy_count - 1) / 2;
    return result;
}

static bool record_failure(
    BallCollisionConvexBroadphaseSet3D* set,
    BallCollisionConvexBroadphaseResult3D result,
    BallCollisionConvexBroadphaseFailureKind3D failure_kind,
    const BallCollisionConvexBroadphaseProxy3D* a,
    const BallCollisionConvexBroadphaseProxy3D* b) {
    result.failure_kind = failure_kind;
    if (a != NULL) {
        result.failure_source_a_index = a->source_index;
        result.failure_body_a_id = a->body_id;
    }
    if (b != NULL) {
        result.failure_source_b_index = b->source_index;
        result.failure_body_b_id = b->body_id;
    }
    if (set != NULL) {
        memset(set, 0, sizeof(*set));
        set->result = result;
    }
    return false;
}

static bool pair_precedes(
    const BallCollisionConvexBroadphasePair3D* lhs,
    const BallCollisionConvexBroadphasePair3D* rhs) {
    if (lhs->source_a_index != rhs->source_a_index)
        return lhs->source_a_index < rhs->source_a_index;
    if (lhs->source_b_index != rhs->source_b_index)
        return lhs->source_b_index < rhs->source_b_index;
    if (lhs->body_a_id != rhs->body_a_id) return lhs->body_a_id < rhs->body_a_id;
    return lhs->body_b_id < rhs->body_b_id;
}

static BallCollisionConvexBroadphasePair3D ordered_pair(
    const BallCollisionConvexBroadphaseProxy3D* a,
    const BallCollisionConvexBroadphaseProxy3D* b) {
    if (a->source_index < b->source_index ||
        (a->source_index == b->source_index && a->body_id < b->body_id))
        return (BallCollisionConvexBroadphasePair3D){
            a->source_index, b->source_index, a->body_id, b->body_id};
    return (BallCollisionConvexBroadphasePair3D){
        b->source_index, a->source_index, b->body_id, a->body_id};
}

static void sort_pairs(BallCollisionConvexBroadphaseSet3D* set) {
    for (int i = 1; i < set->pair_count; ++i) {
        const BallCollisionConvexBroadphasePair3D pair = set->pairs[i];
        int insertion = i;
        while (insertion > 0 && pair_precedes(&pair, &set->pairs[insertion - 1])) {
            set->pairs[insertion] = set->pairs[insertion - 1];
            --insertion;
        }
        set->pairs[insertion] = pair;
    }
}

BallCollisionConvexBroadphaseConfig3D
ball_collision_convex_broadphase_3d_default_config(void) {
    return (BallCollisionConvexBroadphaseConfig3D){
        .pair_capacity = BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PAIRS,
        .aabb_padding_m = 1.0e-9,
        .include_static_static = false,
    };
}

bool ball_collision_convex_broadphase_3d_config_validate(
    const BallCollisionConvexBroadphaseConfig3D* config) {
    return config != NULL && config->pair_capacity >= 1 &&
        config->pair_capacity <= BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PAIRS &&
        isfinite(config->aabb_padding_m) && config->aabb_padding_m >= 0.0 &&
        config->aabb_padding_m <= 1.0;
}

bool ball_collision_convex_broadphase_3d_proxy_validate(
    const BallCollisionConvexBroadphaseProxy3D* proxy) {
    return proxy != NULL && proxy->source_index >= 0 &&
        proxy->source_index < BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PROXIES &&
        proxy->body_id >= 0 &&
        ball_gjk_shape_3d_validate(&proxy->shape);
}

bool ball_collision_convex_broadphase_3d_shape_aabb(
    const BallGjkShape3D* shape, double padding_m,
    BallCollisionAabb3D* out_aabb) {
    if (out_aabb == NULL || !ball_gjk_shape_3d_validate(shape) ||
        !isfinite(padding_m) || padding_m < 0.0 || padding_m > 1.0)
        return false;
    BallCollisionVec3 positive_x;
    BallCollisionVec3 negative_x;
    BallCollisionVec3 positive_y;
    BallCollisionVec3 negative_y;
    BallCollisionVec3 positive_z;
    BallCollisionVec3 negative_z;
    if (!ball_gjk_shape_support_3d(shape, ball_collision_vec3(1.0, 0.0, 0.0),
            &positive_x) ||
        !ball_gjk_shape_support_3d(shape, ball_collision_vec3(-1.0, 0.0, 0.0),
            &negative_x) ||
        !ball_gjk_shape_support_3d(shape, ball_collision_vec3(0.0, 1.0, 0.0),
            &positive_y) ||
        !ball_gjk_shape_support_3d(shape, ball_collision_vec3(0.0, -1.0, 0.0),
            &negative_y) ||
        !ball_gjk_shape_support_3d(shape, ball_collision_vec3(0.0, 0.0, 1.0),
            &positive_z) ||
        !ball_gjk_shape_support_3d(shape, ball_collision_vec3(0.0, 0.0, -1.0),
            &negative_z)) return false;
    const BallCollisionAabb3D aabb = {
        .min_m = {negative_x.x - padding_m, negative_y.y - padding_m,
            negative_z.z - padding_m},
        .max_m = {positive_x.x + padding_m, positive_y.y + padding_m,
            positive_z.z + padding_m},
    };
    if (!ball_collision_aabb_3d_validate(&aabb)) return false;
    *out_aabb = aabb;
    return true;
}

bool ball_collision_convex_broadphase_3d_aabb_overlap(
    const BallCollisionAabb3D* a, const BallCollisionAabb3D* b) {
    return ball_collision_aabb_3d_validate(a) && ball_collision_aabb_3d_validate(b) &&
        a->min_m.x <= b->max_m.x && a->max_m.x >= b->min_m.x &&
        a->min_m.y <= b->max_m.y && a->max_m.y >= b->min_m.y &&
        a->min_m.z <= b->max_m.z && a->max_m.z >= b->min_m.z;
}

bool ball_collision_convex_broadphase_3d_discover(
    const BallCollisionConvexBroadphaseProxy3D* proxies, int proxy_count,
    const BallCollisionConvexBroadphaseConfig3D* config,
    BallCollisionConvexBroadphaseSet3D* out_set) {
    if (out_set == NULL) return false;
    memset(out_set, 0, sizeof(*out_set));
    BallCollisionConvexBroadphaseResult3D result = result_begin(proxy_count, config);
    if (proxies == NULL || proxy_count < 0 ||
        proxy_count > BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PROXIES)
        return record_failure(out_set, result,
            BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_INVALID_ARGUMENT, NULL, NULL);
    if (!ball_collision_convex_broadphase_3d_config_validate(config))
        return record_failure(out_set, result,
            BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_INVALID_CONFIG, NULL, NULL);
    BallCollisionAabb3D aabbs[BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PROXIES];
    for (int i = 0; i < proxy_count; ++i) {
        if (!ball_collision_convex_broadphase_3d_proxy_validate(&proxies[i]))
            return record_failure(out_set, result,
                BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_INVALID_PROXY,
                &proxies[i], NULL);
        for (int j = 0; j < i; ++j)
            if (proxies[i].source_index == proxies[j].source_index ||
                proxies[i].body_id == proxies[j].body_id)
                return record_failure(out_set, result,
                    BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_INVALID_PROXY,
                    &proxies[j], &proxies[i]);
        if (!ball_collision_convex_broadphase_3d_shape_aabb(
                &proxies[i].shape, config->aabb_padding_m, &aabbs[i]))
            return record_failure(out_set, result,
                BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_AABB_BUILD,
                &proxies[i], NULL);
    }
    BallCollisionConvexBroadphaseSet3D scratch = {0};
    for (int a = 0; a < proxy_count; ++a) {
        for (int b = a + 1; b < proxy_count; ++b) {
            ++result.pairs_visited;
            if (!config->include_static_static && proxies[a].is_static &&
                proxies[b].is_static) {
                ++result.static_static_skips;
                continue;
            }
            ++result.aabb_tests;
            if (!ball_collision_convex_broadphase_3d_aabb_overlap(
                    &aabbs[a], &aabbs[b])) {
                ++result.rejected_pairs;
                continue;
            }
            ++result.candidate_pairs;
            if (result.candidate_pairs > result.high_water_mark)
                result.high_water_mark = result.candidate_pairs;
            if (scratch.pair_count >= config->pair_capacity) {
                result.capacity_exceeded = true;
                return record_failure(out_set, result,
                    BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_PAIR_CAPACITY,
                    &proxies[a], &proxies[b]);
            }
            scratch.pairs[scratch.pair_count++] = ordered_pair(&proxies[a], &proxies[b]);
        }
    }
    sort_pairs(&scratch);
    result.failure_kind = BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_NONE;
    scratch.result = result;
    *out_set = scratch;
    return ball_collision_convex_broadphase_3d_set_validate(out_set);
}

bool ball_collision_convex_broadphase_3d_result_validate(
    const BallCollisionConvexBroadphaseResult3D* result) {
    if (result == NULL ||
        result->failure_kind < BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_NONE ||
        result->failure_kind > BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_PAIR_CAPACITY)
        return false;
    const bool proxy_count_valid = result->proxy_count >= 0 &&
        result->proxy_count <= BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PROXIES;
    const int expected_possible_pairs = proxy_count_valid
        ? result->proxy_count * (result->proxy_count - 1) / 2 : 0;
    if ((!proxy_count_valid && result->failure_kind !=
            BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_INVALID_ARGUMENT) ||
        result->pair_capacity < 0 ||
        result->pair_capacity > BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PAIRS ||
        result->possible_pairs != expected_possible_pairs ||
        result->pairs_visited < 0 || result->pairs_visited > result->possible_pairs ||
        result->static_static_skips < 0 || result->aabb_tests < 0 ||
        result->rejected_pairs < 0 || result->candidate_pairs < 0 ||
        result->high_water_mark < 0 ||
        result->static_static_skips + result->aabb_tests != result->pairs_visited ||
        result->rejected_pairs + result->candidate_pairs != result->aabb_tests ||
        result->high_water_mark != result->candidate_pairs)
        return false;
    if (result->failure_kind == BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_NONE)
        return proxy_count_valid && result->pair_capacity >= 1 &&
            result->pairs_visited == result->possible_pairs &&
            !result->capacity_exceeded && result->candidate_pairs <= result->pair_capacity &&
            result->failure_source_a_index == -1 &&
            result->failure_source_b_index == -1 &&
            result->failure_body_a_id == -1 && result->failure_body_b_id == -1;
    if (result->failure_kind == BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_PAIR_CAPACITY)
        return proxy_count_valid && result->capacity_exceeded && result->pair_capacity >= 1 &&
            result->candidate_pairs == result->pair_capacity + 1 &&
            result->failure_source_a_index >= 0 &&
            result->failure_source_b_index >= 0 &&
            result->failure_body_a_id >= 0 && result->failure_body_b_id >= 0;
    return !result->capacity_exceeded &&
        (proxy_count_valid || result->failure_kind ==
            BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_INVALID_ARGUMENT);
}

bool ball_collision_convex_broadphase_3d_set_validate(
    const BallCollisionConvexBroadphaseSet3D* set) {
    if (set == NULL || !ball_collision_convex_broadphase_3d_result_validate(&set->result) ||
        set->pair_count < 0 ||
        set->pair_count > BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PAIRS)
        return false;
    if (set->result.failure_kind != BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_NONE)
        return set->pair_count == 0;
    if (set->pair_count != set->result.candidate_pairs) return false;
    for (int i = 0; i < set->pair_count; ++i) {
        const BallCollisionConvexBroadphasePair3D* pair = &set->pairs[i];
        if (pair->source_a_index < 0 ||
            pair->source_b_index >= BALL_COLLISION_CONVEX_BROADPHASE_3D_MAX_PROXIES ||
            pair->source_b_index <= pair->source_a_index ||
            pair->body_a_id < 0 || pair->body_b_id < 0 ||
            (i > 0 && (!pair_precedes(&set->pairs[i - 1], pair) ||
                (set->pairs[i - 1].source_a_index == pair->source_a_index &&
                 set->pairs[i - 1].source_b_index == pair->source_b_index)))) return false;
    }
    return true;
}

const char* ball_collision_convex_broadphase_3d_failure_name(
    BallCollisionConvexBroadphaseFailureKind3D failure_kind) {
    switch (failure_kind) {
        case BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_NONE: return "none";
        case BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_INVALID_ARGUMENT:
            return "invalid_argument";
        case BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_INVALID_CONFIG:
            return "invalid_config";
        case BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_INVALID_PROXY:
            return "invalid_proxy";
        case BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_AABB_BUILD:
            return "aabb_build";
        case BALL_COLLISION_CONVEX_BROADPHASE_FAILURE_3D_PAIR_CAPACITY:
            return "pair_capacity";
    }
    return "unknown";
}

bool ball_collision_convex_broadphase_3d_result_write(
    const BallCollisionConvexBroadphaseResult3D* result,
    char* buffer, size_t buffer_size) {
    if (!ball_collision_convex_broadphase_3d_result_validate(result) ||
        buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_broadphase failure=%s proxies=%d capacity=%d possible=%d visited=%d static_skips=%d aabb_tests=%d rejected=%d candidates=%d high_water=%d capacity_exceeded=%d failure_pair=%d:%d failure_ids=%d:%d",
        ball_collision_convex_broadphase_3d_failure_name(result->failure_kind),
        result->proxy_count, result->pair_capacity, result->possible_pairs,
        result->pairs_visited, result->static_static_skips, result->aabb_tests,
        result->rejected_pairs, result->candidate_pairs, result->high_water_mark,
        result->capacity_exceeded ? 1 : 0, result->failure_source_a_index,
        result->failure_source_b_index, result->failure_body_a_id,
        result->failure_body_b_id);
    return written >= 0 && (size_t)written < buffer_size;
}
