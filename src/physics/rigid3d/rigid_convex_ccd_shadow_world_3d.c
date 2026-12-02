#include "physics/rigid3d/rigid_convex_ccd_shadow_world_3d.h"

#include <math.h>
#include <string.h>

_Static_assert(BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_PAIRS ==
    BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES *
    (BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES - 1) / 2,
    "CCD shadow world pair capacity must cover every unordered body pair");

static bool fail_world(BallRigid3DConvexCcdShadowWorldResult* out,
    BallRigid3DConvexCcdShadowWorldFailure failure,
    int body_a_id, int body_b_id) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
        out->failure_kind = failure;
        out->failed_body_a_id = body_a_id;
        out->failed_body_b_id = body_b_id;
        out->earliest_contact_pair_index = -1;
        out->earliest_manifold_pair_index = -1;
        out->earliest_contact_fraction = 1.0;
        out->earliest_manifold_fraction = 1.0;
    }
    return false;
}

static double contact_fraction(
    const BallRigid3DConvexCcdShadowResult* pair) {
    return pair->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT
        ? 0.0 : pair->cast.toi_fraction;
}

static void count_pair(BallRigid3DConvexCcdShadowWorldResult* world,
    const BallRigid3DConvexCcdShadowResult* pair, int pair_index) {
    if (pair->motion.ccd_required) ++world->ccd_required_count;
    if (pair->cast_attempted) ++world->cast_attempt_count;
    if (pair->cast.interval_rescue_used) ++world->interval_rescue_count;
    world->interval_rescue_intervals += pair->cast.interval_rescue_intervals;
    world->interval_rescue_queries += pair->cast.interval_rescue_queries;
    if (pair->endpoint_contact) ++world->endpoint_contact_count;
    if (pair->endpoint_miss_recovered)
        ++world->endpoint_miss_recovered_count;
    if (pair->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_DISCRETE_ONLY)
        ++world->discrete_only_count;
    else if (pair->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_NO_HIT)
        ++world->no_hit_count;
    else if (pair->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK)
        ++world->fallback_count;
    else {
        const double fraction = contact_fraction(pair);
        if (pair->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT)
            ++world->initial_contact_count;
        else ++world->toi_contact_count;
        if (world->earliest_contact_pair_index < 0 ||
            fraction < world->earliest_contact_fraction) {
            world->earliest_contact_pair_index = pair_index;
            world->earliest_contact_fraction = fraction;
        }
        if (pair->toi_manifold_valid) {
            ++world->manifold_event_count;
            if (world->earliest_manifold_pair_index < 0 ||
                fraction < world->earliest_manifold_fraction) {
                world->earliest_manifold_pair_index = pair_index;
                world->earliest_manifold_fraction = fraction;
            }
        }
    }
}

BallRigid3DConvexCcdShadowWorldConfig
ball_rigid3d_convex_ccd_shadow_world_default_config(void) {
    return (BallRigid3DConvexCcdShadowWorldConfig){
        .pair = ball_rigid3d_convex_ccd_shadow_default_config(),
        .pair_capacity = BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_PAIRS,
    };
}

bool ball_rigid3d_convex_ccd_shadow_world_config_validate(
    const BallRigid3DConvexCcdShadowWorldConfig* config) {
    return config != NULL &&
        ball_rigid3d_convex_ccd_shadow_config_validate(&config->pair) &&
        config->pair_capacity >= 1 &&
        config->pair_capacity <=
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_PAIRS;
}

const char* ball_rigid3d_convex_ccd_shadow_world_failure_name(
    BallRigid3DConvexCcdShadowWorldFailure failure) {
    switch (failure) {
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_INVALID_ARGUMENT:
            return "invalid_argument";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_INVALID_CONFIG:
            return "invalid_config";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_BODY_COUNT:
            return "body_count";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_BODY_FRAME:
            return "body_frame";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_DUPLICATE_BODY_ID:
            return "duplicate_body_id";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_PAIR_CAPACITY:
            return "pair_capacity";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_PAIR_QUERY:
            return "pair_query";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_RESULT_VALIDATION:
            return "result_validation";
    }
    return "unknown";
}

bool ball_rigid3d_convex_ccd_shadow_world_result_validate(
    const BallRigid3DConvexCcdShadowWorldResult* result) {
    if (result == NULL || result->failure_kind <
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_NONE ||
        result->failure_kind >
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_RESULT_VALIDATION)
        return false;
    if (result->failure_kind !=
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_NONE) {
        const bool query_failure = result->failure_kind ==
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_PAIR_QUERY;
        return result->body_count == 0 && result->unordered_pair_count == 0 &&
            result->evaluated_pair_count == 0 &&
            result->earliest_contact_pair_index == -1 &&
            result->earliest_manifold_pair_index == -1 &&
            result->earliest_contact_fraction == 1.0 &&
            result->earliest_manifold_fraction == 1.0 &&
            (query_failure
                ? result->failed_body_a_id >= 0 &&
                    result->failed_body_b_id >= 0 &&
                    result->failed_body_a_id < result->failed_body_b_id
                : result->failed_body_a_id == -1 &&
                    result->failed_body_b_id == -1);
    }
    if (result->failed_body_a_id != -1 || result->failed_body_b_id != -1 ||
        result->body_count < 2 || result->body_count >
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES ||
        result->unordered_pair_count !=
            result->body_count * (result->body_count - 1) / 2 ||
        result->static_pair_skips < 0 || result->evaluated_pair_count < 0 ||
        result->evaluated_pair_count >
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_PAIRS ||
        result->evaluated_pair_count + result->static_pair_skips !=
            result->unordered_pair_count) return false;
    int ccd = 0, casts = 0, rescues = 0, rescue_intervals = 0;
    int rescue_queries = 0, discrete = 0, no_hit = 0, initial = 0;
    int toi = 0, fallback = 0, endpoint = 0, recovered = 0, manifolds = 0;
    int earliest_contact = -1, earliest_manifold = -1;
    double contact_time = 1.0, manifold_time = 1.0;
    int previous_a = -1, previous_b = -1;
    for (int i = 0; i < result->evaluated_pair_count; ++i) {
        const BallRigid3DConvexCcdShadowResult* pair = &result->pairs[i];
        if (!ball_rigid3d_convex_ccd_shadow_result_validate(pair) ||
            pair->body_a_id >= pair->body_b_id ||
            (i > 0 && (pair->body_a_id < previous_a ||
             (pair->body_a_id == previous_a &&
              pair->body_b_id <= previous_b)))) return false;
        previous_a = pair->body_a_id;
        previous_b = pair->body_b_id;
        if (pair->motion.ccd_required) ++ccd;
        if (pair->cast_attempted) ++casts;
        if (pair->cast.interval_rescue_used) ++rescues;
        rescue_intervals += pair->cast.interval_rescue_intervals;
        rescue_queries += pair->cast.interval_rescue_queries;
        if (pair->endpoint_contact) ++endpoint;
        if (pair->endpoint_miss_recovered) ++recovered;
        if (pair->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_DISCRETE_ONLY)
            ++discrete;
        else if (pair->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_NO_HIT)
            ++no_hit;
        else if (pair->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK)
            ++fallback;
        else {
            const double fraction = contact_fraction(pair);
            if (pair->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT)
                ++initial;
            else ++toi;
            if (earliest_contact < 0 || fraction < contact_time) {
                earliest_contact = i;
                contact_time = fraction;
            }
            if (pair->toi_manifold_valid) {
                ++manifolds;
                if (earliest_manifold < 0 || fraction < manifold_time) {
                    earliest_manifold = i;
                    manifold_time = fraction;
                }
            }
        }
    }
    return result->ccd_required_count == ccd &&
        result->cast_attempt_count == casts &&
        result->interval_rescue_count == rescues &&
        result->interval_rescue_intervals == rescue_intervals &&
        result->interval_rescue_queries == rescue_queries &&
        result->discrete_only_count == discrete &&
        result->no_hit_count == no_hit &&
        result->initial_contact_count == initial &&
        result->toi_contact_count == toi &&
        result->fallback_count == fallback &&
        result->endpoint_contact_count == endpoint &&
        result->endpoint_miss_recovered_count == recovered &&
        result->manifold_event_count == manifolds &&
        result->earliest_contact_pair_index == earliest_contact &&
        result->earliest_manifold_pair_index == earliest_manifold &&
        result->earliest_contact_fraction == contact_time &&
        result->earliest_manifold_fraction == manifold_time &&
        discrete + no_hit + initial + toi + fallback ==
            result->evaluated_pair_count;
}

bool ball_rigid3d_convex_ccd_shadow_world_run(
    const BallRigid3DConvexCcdBodyFrame* body_frames,
    int body_count,
    const BallRigid3DConvexCcdShadowWorldConfig* config,
    BallRigid3DConvexCcdShadowWorldResult* out_result) {
    if (out_result == NULL) return false;
    if (body_frames == NULL)
        return fail_world(out_result,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_INVALID_ARGUMENT,
            -1, -1);
    if (!ball_rigid3d_convex_ccd_shadow_world_config_validate(config))
        return fail_world(out_result,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_INVALID_CONFIG,
            -1, -1);
    if (body_count < 2 || body_count >
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES)
        return fail_world(out_result,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_BODY_COUNT, -1, -1);
    int order[BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_MAX_BODIES];
    for (int i = 0; i < body_count; ++i) {
        if (!ball_rigid3d_convex_ccd_body_frame_validate(&body_frames[i]))
            return fail_world(out_result,
                BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_BODY_FRAME,
                -1, -1);
        order[i] = i;
        for (int j = 0; j < i; ++j)
            if (body_frames[j].start_body.id ==
                    body_frames[i].start_body.id)
                return fail_world(out_result,
                    BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_DUPLICATE_BODY_ID,
                    -1, -1);
    }
    for (int i = 1; i < body_count; ++i) {
        const int value = order[i];
        int j = i;
        while (j > 0 && body_frames[order[j - 1]].start_body.id >
                body_frames[value].start_body.id) {
            order[j] = order[j - 1];
            --j;
        }
        order[j] = value;
    }
    int eligible_pairs = 0;
    for (int i = 0; i < body_count; ++i)
        for (int j = i + 1; j < body_count; ++j)
            if (!(body_frames[order[i]].start_body.is_static &&
                  body_frames[order[j]].start_body.is_static))
                ++eligible_pairs;
    if (eligible_pairs > config->pair_capacity)
        return fail_world(out_result,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_PAIR_CAPACITY,
            -1, -1);
    BallRigid3DConvexCcdShadowWorldResult result = {
        .failure_kind = BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_NONE,
        .failed_body_a_id = -1,
        .failed_body_b_id = -1,
        .body_count = body_count,
        .unordered_pair_count = body_count * (body_count - 1) / 2,
        .earliest_contact_pair_index = -1,
        .earliest_manifold_pair_index = -1,
        .earliest_contact_fraction = 1.0,
        .earliest_manifold_fraction = 1.0,
    };
    for (int i = 0; i < body_count; ++i) {
        for (int j = i + 1; j < body_count; ++j) {
            const BallRigid3DConvexCcdBodyFrame* a = &body_frames[order[i]];
            const BallRigid3DConvexCcdBodyFrame* b = &body_frames[order[j]];
            if (a->start_body.is_static && b->start_body.is_static) {
                ++result.static_pair_skips;
                continue;
            }
            BallRigid3DConvexCcdShadowResult pair;
            if (!ball_rigid3d_convex_ccd_shadow_pair(
                    a, b, &config->pair, &pair) ||
                !ball_rigid3d_convex_ccd_shadow_result_validate(&pair))
                return fail_world(out_result,
                    BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_PAIR_QUERY,
                    a->start_body.id, b->start_body.id);
            const int pair_index = result.evaluated_pair_count++;
            result.pairs[pair_index] = pair;
            count_pair(&result, &pair, pair_index);
        }
    }
    if (!ball_rigid3d_convex_ccd_shadow_world_result_validate(&result))
        return fail_world(out_result,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_WORLD_FAILURE_RESULT_VALIDATION,
            -1, -1);
    *out_result = result;
    return true;
}
