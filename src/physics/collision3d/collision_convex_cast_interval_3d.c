#include "physics/collision3d/collision_convex_cast_interval_3d.h"

#include "physics/collision3d/collision_convex_motion_sample_3d.h"

#include <math.h>

typedef struct BallCastInterval3D {
    double low;
    double high;
    int depth;
    BallGjkDistanceResult3D low_distance;
    BallGjkDistanceResult3D high_distance;
} BallCastInterval3D;

static bool query_distance(
    const BallCollisionConvexMotion3D* a,
    const BallCollisionConvexMotion3D* b,
    double fraction,
    const BallCollisionConvexCastConfig3D* config,
    BallCollisionConvexCastResult3D* result,
    BallGjkDistanceResult3D* out) {
    BallGjkShape3D shape_a, shape_b;
    if (!ball_collision_convex_motion_3d_sample_shape(
            a, fraction, &shape_a) ||
        !ball_collision_convex_motion_3d_sample_shape(
            b, fraction, &shape_b)) return false;
    ++result->distance_queries;
    ++result->interval_rescue_queries;
    if (!ball_gjk_distance_3d(
            &shape_a, &shape_b, &config->distance_config, out)) return false;
    result->total_distance_iterations += out->iterations;
    return ball_gjk_distance_result_3d_validate(out) &&
        out->kind != BALL_GJK_DISTANCE_3D_ITERATION_LIMIT;
}

static bool is_contact(
    const BallGjkDistanceResult3D* distance,
    double tolerance_m) {
    return distance->kind == BALL_GJK_DISTANCE_3D_OVERLAP ||
        distance->kind == BALL_GJK_DISTANCE_3D_TOUCHING ||
        distance->distance_m <= tolerance_m;
}

static void copy_witness(
    const BallGjkDistanceResult3D* distance,
    BallCollisionConvexCastResult3D* result) {
    result->witness_distance_m = distance->distance_m;
    result->separation_before_m = distance->distance_m;
    result->normal_from_a_to_b = distance->normal_from_a_to_b;
    result->witness_point_a_m = distance->closest_point_a_m;
    result->witness_point_b_m = distance->closest_point_b_m;
}

static bool finish(
    BallCollisionConvexCastKind3D kind,
    double fraction,
    const BallGjkDistanceResult3D* distance,
    BallCollisionConvexCastResult3D* result) {
    result->kind = kind;
    result->failure_kind = BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE;
    result->toi_fraction = fraction;
    copy_witness(distance, result);
    return ball_collision_convex_cast_3d_result_validate(result);
}

static bool refine_hit(
    const BallCollisionConvexMotion3D* a,
    const BallCollisionConvexMotion3D* b,
    const BallCollisionConvexCastConfig3D* config,
    double low,
    double high,
    BallGjkDistanceResult3D low_distance,
    BallCollisionConvexCastResult3D* result) {
    for (int i = 0; i < config->refinement_iteration_limit &&
            high-low > config->time_tolerance_fraction; ++i) {
        const double middle = 0.5*(low+high);
        BallGjkDistanceResult3D distance;
        if (!query_distance(a, b, middle, config, result, &distance))
            return false;
        ++result->refinement_iterations;
        if (is_contact(&distance, config->target_tolerance_m)) {
            high = middle;
        } else {
            low = middle;
            low_distance = distance;
        }
    }
    return finish(BALL_COLLISION_CONVEX_CAST_3D_HIT,
        high, &low_distance, result);
}

bool ball_collision_convex_cast_interval_rescue_3d(
    const BallCollisionConvexMotion3D* a,
    const BallCollisionConvexMotion3D* b,
    const BallCollisionConvexCastConfig3D* config,
    const BallCollisionConvexCastResult3D* exhausted,
    BallCollisionConvexCastResult3D* out) {
    if (out == NULL || a == NULL || b == NULL || config == NULL ||
        exhausted == NULL ||
        !ball_collision_convex_motion_3d_validate(a) ||
        !ball_collision_convex_motion_3d_validate(b) ||
        !ball_collision_convex_cast_3d_config_validate(config) ||
        !ball_collision_convex_cast_3d_result_validate(exhausted) ||
        exhausted->kind != BALL_COLLISION_CONVEX_CAST_3D_ITERATION_LIMIT ||
        !exhausted->rotational_motion_used ||
        !(exhausted->point_motion_bound_m > 0.0)) return false;
    BallCollisionConvexCastResult3D result = *exhausted;
    result.interval_rescue_used = true;
    BallCastInterval3D stack[
        BALL_COLLISION_CONVEX_CAST_INTERVAL_3D_MAX_INTERVALS];
    BallGjkDistanceResult3D initial_low_distance, initial_high_distance;
    if (!query_distance(a, b, exhausted->toi_fraction, config, &result,
            &initial_low_distance) ||
        !query_distance(a, b, 1.0, config, &result,
            &initial_high_distance)) {
        *out = result;
        return false;
    }
    int stack_count = 1;
    stack[0] = (BallCastInterval3D){
        exhausted->toi_fraction, 1.0, 0,
        initial_low_distance, initial_high_distance};
    bool unresolved = false;
    BallGjkDistanceResult3D final_distance = {0};
    while (stack_count > 0) {
        const BallCastInterval3D interval = stack[--stack_count];
        ++result.interval_rescue_intervals;
        if (is_contact(&interval.low_distance, config->target_tolerance_m)) {
            const bool ok = finish(BALL_COLLISION_CONVEX_CAST_3D_HIT,
                interval.low, &interval.low_distance, &result);
            *out = result;
            return ok;
        }
        if (is_contact(&interval.high_distance, config->target_tolerance_m)) {
            const bool ok = refine_hit(a, b, config, interval.low,
                interval.high, interval.low_distance, &result);
            *out = result;
            return ok;
        }
        final_distance = interval.high_distance;
        const double travel_bound = exhausted->point_motion_bound_m *
            (interval.high-interval.low);
        if (interval.low_distance.distance_m >
                config->target_tolerance_m + travel_bound ||
            interval.high_distance.distance_m >
                config->target_tolerance_m + travel_bound)
            continue;
        if (interval.depth >=
                BALL_COLLISION_CONVEX_CAST_INTERVAL_3D_MAX_DEPTH ||
            interval.high-interval.low <= config->time_tolerance_fraction ||
            stack_count+2 >
                BALL_COLLISION_CONVEX_CAST_INTERVAL_3D_MAX_INTERVALS ||
            result.interval_rescue_intervals >=
                BALL_COLLISION_CONVEX_CAST_INTERVAL_3D_MAX_INTERVALS) {
            unresolved = true;
            break;
        }
        const double middle = 0.5*(interval.low+interval.high);
        BallGjkDistanceResult3D middle_distance;
        if (!query_distance(a, b, middle, config, &result,
                &middle_distance)) {
            *out = result;
            return false;
        }
        stack[stack_count++] = (BallCastInterval3D){
            middle, interval.high, interval.depth+1,
            middle_distance, interval.high_distance};
        stack[stack_count++] = (BallCastInterval3D){
            interval.low, middle, interval.depth+1,
            interval.low_distance, middle_distance};
    }
    if (!unresolved) {
        const bool ok = finish(BALL_COLLISION_CONVEX_CAST_3D_NO_HIT,
            1.0, &final_distance, &result);
        *out = result;
        return ok;
    }
    result.kind = BALL_COLLISION_CONVEX_CAST_3D_ITERATION_LIMIT;
    result.failure_kind = BALL_COLLISION_CONVEX_CAST_FAILURE_3D_ITERATION_LIMIT;
    *out = result;
    return false;
}
