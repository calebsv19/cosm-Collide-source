#include "physics/collision3d/collision_convex_cast_3d.h"

#include "physics/collision3d/collision_convex_cast_rotating_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/collision3d/collision_convex_motion_sample_3d.h"

#include <math.h>
#include <string.h>

static bool finite_vec3(BallCollisionVec3 value) {
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static BallCollisionVec3 subtract(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static double dot(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_dot(a, b);
}

static bool same_orientation(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    const double direct = fabs(a.w-b.w) + fabs(a.x-b.x) +
        fabs(a.y-b.y) + fabs(a.z-b.z);
    const double negated = fabs(a.w+b.w) + fabs(a.x+b.x) +
        fabs(a.y+b.y) + fabs(a.z+b.z);
    return fmin(direct, negated) <= 1.0e-10;
}

static BallGjkShape3D shape_at(const BallCollisionConvexMotion3D* motion,
    double fraction) {
    BallGjkShape3D shape;
    if (!ball_collision_convex_motion_3d_sample_shape(
            motion, fraction, &shape)) return motion->start_shape;
    return shape;
}

static void failure_result(BallCollisionConvexCastFailure3D failure,
    BallCollisionConvexCastResult3D* out_result) {
    memset(out_result, 0, sizeof(*out_result));
    out_result->kind = BALL_COLLISION_CONVEX_CAST_3D_INVALID;
    out_result->failure_kind = failure;
}

static bool query_distance(const BallCollisionConvexMotion3D* motion_a,
    const BallCollisionConvexMotion3D* motion_b, double fraction,
    const BallCollisionConvexCastConfig3D* config,
    BallCollisionConvexCastResult3D* accumulator,
    BallGjkDistanceResult3D* out_distance) {
    const BallGjkShape3D a = shape_at(motion_a, fraction);
    const BallGjkShape3D b = shape_at(motion_b, fraction);
    ++accumulator->distance_queries;
    if (!ball_gjk_distance_3d(&a, &b, &config->distance_config,
            out_distance)) return false;
    accumulator->total_distance_iterations += out_distance->iterations;
    return ball_gjk_distance_result_3d_validate(out_distance) &&
        out_distance->kind != BALL_GJK_DISTANCE_3D_ITERATION_LIMIT;
}

static BallCollisionConvexCastFailure3D distance_failure(
    const BallGjkDistanceResult3D* distance) {
    return distance != NULL &&
        distance->kind == BALL_GJK_DISTANCE_3D_ITERATION_LIMIT
        ? BALL_COLLISION_CONVEX_CAST_FAILURE_3D_DISTANCE_ITERATION_LIMIT
        : BALL_COLLISION_CONVEX_CAST_FAILURE_3D_DISTANCE_QUERY;
}

static void copy_witness(const BallGjkDistanceResult3D* distance,
    BallCollisionConvexCastResult3D* result) {
    result->witness_distance_m = distance->distance_m;
    result->normal_from_a_to_b = distance->normal_from_a_to_b;
    result->witness_point_a_m = distance->closest_point_a_m;
    result->witness_point_b_m = distance->closest_point_b_m;
}

static bool finish_no_hit(const BallCollisionConvexMotion3D* motion_a,
    const BallCollisionConvexMotion3D* motion_b,
    const BallCollisionConvexCastConfig3D* config,
    BallCollisionConvexCastResult3D* result) {
    BallGjkDistanceResult3D end_distance;
    if (!query_distance(motion_a, motion_b, 1.0, config, result,
            &end_distance)) {
        failure_result(distance_failure(&end_distance), result);
        return false;
    }
    result->kind = BALL_COLLISION_CONVEX_CAST_3D_NO_HIT;
    result->failure_kind = BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE;
    result->toi_fraction = 1.0;
    copy_witness(&end_distance, result);
    result->separation_before_m = end_distance.distance_m;
    return ball_collision_convex_cast_3d_result_validate(result);
}

static bool refine_hit(const BallCollisionConvexMotion3D* motion_a,
    const BallCollisionConvexMotion3D* motion_b,
    const BallCollisionConvexCastConfig3D* config, double low, double high,
    const BallGjkDistanceResult3D* low_distance,
    BallCollisionConvexCastResult3D* result) {
    BallGjkDistanceResult3D best_separated = *low_distance;
    for (int iteration = 0;
        iteration < config->refinement_iteration_limit &&
        high - low > config->time_tolerance_fraction; ++iteration) {
        const double middle = 0.5 * (low + high);
        BallGjkDistanceResult3D distance;
        if (!query_distance(motion_a, motion_b, middle, config, result,
                &distance)) {
            failure_result(distance_failure(&distance), result);
            return false;
        }
        ++result->refinement_iterations;
        if (distance.kind == BALL_GJK_DISTANCE_3D_OVERLAP ||
            distance.kind == BALL_GJK_DISTANCE_3D_TOUCHING ||
            distance.distance_m <= config->target_tolerance_m) {
            high = middle;
        } else {
            low = middle;
            best_separated = distance;
        }
    }
    result->kind = BALL_COLLISION_CONVEX_CAST_3D_HIT;
    result->failure_kind = BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE;
    result->toi_fraction = high;
    result->separation_before_m = best_separated.distance_m;
    copy_witness(&best_separated, result);
    return ball_collision_convex_cast_3d_result_validate(result);
}

static bool refine_stationary_contact(
    const BallCollisionConvexMotion3D* motion_a,
    const BallCollisionConvexMotion3D* motion_b,
    const BallCollisionConvexCastConfig3D* config,
    BallCollisionVec3 relative_motion, double low, double high,
    const BallGjkDistanceResult3D* low_distance,
    const BallGjkDistanceResult3D* high_distance,
    BallCollisionConvexCastResult3D* result) {
    BallGjkDistanceResult3D best = low_distance->distance_m <= high_distance->distance_m
        ? *low_distance : *high_distance;
    double best_fraction = low_distance->distance_m <= high_distance->distance_m
        ? low : high;
    for (int iteration = 0;
        iteration < config->refinement_iteration_limit &&
        high - low > config->time_tolerance_fraction; ++iteration) {
        const double middle = 0.5 * (low + high);
        BallGjkDistanceResult3D distance;
        if (!query_distance(motion_a, motion_b, middle, config, result,
                &distance)) {
            failure_result(distance_failure(&distance), result);
            return false;
        }
        ++result->refinement_iterations;
        if (distance.distance_m < best.distance_m) {
            best = distance;
            best_fraction = middle;
        }
        if (distance.kind == BALL_GJK_DISTANCE_3D_OVERLAP ||
            distance.kind == BALL_GJK_DISTANCE_3D_TOUCHING ||
            distance.distance_m <= config->target_tolerance_m) {
            result->kind = BALL_COLLISION_CONVEX_CAST_3D_HIT;
            result->failure_kind = BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE;
            result->toi_fraction = middle;
            result->separation_before_m = distance.distance_m;
            copy_witness(&distance, result);
            return ball_collision_convex_cast_3d_result_validate(result);
        }
        const double closing = dot(relative_motion,
            distance.normal_from_a_to_b);
        if (closing > 0.0) low = middle;
        else high = middle;
    }
    if (best.distance_m <= config->target_tolerance_m) {
        result->kind = BALL_COLLISION_CONVEX_CAST_3D_HIT;
        result->failure_kind = BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE;
        result->toi_fraction = best_fraction;
        result->separation_before_m = best.distance_m;
        copy_witness(&best, result);
        return ball_collision_convex_cast_3d_result_validate(result);
    }
    return finish_no_hit(motion_a, motion_b, config, result);
}

BallCollisionConvexCastConfig3D
ball_collision_convex_cast_3d_default_config(void) {
    BallCollisionConvexCastConfig3D config = {
        BALL_COLLISION_CONVEX_CAST_3D_DEFAULT_ITERATION_LIMIT,
        BALL_COLLISION_CONVEX_CAST_3D_DEFAULT_REFINEMENT_LIMIT,
        1.0e-7,
        1.0e-9,
        {0}
    };
    config.distance_config = ball_gjk_distance_3d_default_config();
    return config;
}

bool ball_collision_convex_cast_3d_config_validate(
    const BallCollisionConvexCastConfig3D* config) {
    return config != NULL && config->cast_iteration_limit > 0 &&
        config->cast_iteration_limit <=
            BALL_COLLISION_CONVEX_CAST_3D_MAX_ITERATION_LIMIT &&
        config->refinement_iteration_limit > 0 &&
        config->refinement_iteration_limit <=
            BALL_COLLISION_CONVEX_CAST_3D_MAX_REFINEMENT_LIMIT &&
        isfinite(config->target_tolerance_m) &&
        config->target_tolerance_m > 0.0 &&
        isfinite(config->time_tolerance_fraction) &&
        config->time_tolerance_fraction > 0.0 &&
        config->time_tolerance_fraction < 1.0 &&
        config->distance_config.iteration_limit > 0 &&
        config->distance_config.iteration_limit <=
            BALL_GJK_DISTANCE_3D_MAX_ITERATION_LIMIT &&
        isfinite(config->distance_config.distance_tolerance_m) &&
        config->distance_config.distance_tolerance_m > 0.0 &&
        config->distance_config.distance_tolerance_m <
            config->target_tolerance_m;
}

const char* ball_collision_convex_cast_3d_kind_name(
    BallCollisionConvexCastKind3D kind) {
    switch (kind) {
        case BALL_COLLISION_CONVEX_CAST_3D_NO_HIT: return "no_hit";
        case BALL_COLLISION_CONVEX_CAST_3D_HIT: return "hit";
        case BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING:
            return "initial_touching";
        case BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP:
            return "initial_overlap";
        case BALL_COLLISION_CONVEX_CAST_3D_ITERATION_LIMIT:
            return "iteration_limit";
        case BALL_COLLISION_CONVEX_CAST_3D_INVALID:
        default: return "invalid";
    }
}

const char* ball_collision_convex_cast_3d_failure_name(
    BallCollisionConvexCastFailure3D failure) {
    switch (failure) {
        case BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE: return "none";
        case BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_ARGUMENT:
            return "invalid_argument";
        case BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_CONFIG:
            return "invalid_config";
        case BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_MOTION:
            return "invalid_motion";
        case BALL_COLLISION_CONVEX_CAST_FAILURE_3D_UNSUPPORTED_ROTATION:
            return "unsupported_rotation";
        case BALL_COLLISION_CONVEX_CAST_FAILURE_3D_DISTANCE_QUERY:
            return "distance_query";
        case BALL_COLLISION_CONVEX_CAST_FAILURE_3D_DISTANCE_ITERATION_LIMIT:
            return "distance_iteration_limit";
        case BALL_COLLISION_CONVEX_CAST_FAILURE_3D_STAGNATION:
            return "stagnation";
        case BALL_COLLISION_CONVEX_CAST_FAILURE_3D_ITERATION_LIMIT:
            return "iteration_limit";
    }
    return "unknown";
}

bool ball_collision_convex_cast_3d_result_validate(
    const BallCollisionConvexCastResult3D* result) {
    if (result == NULL || result->kind < BALL_COLLISION_CONVEX_CAST_3D_INVALID ||
        result->kind > BALL_COLLISION_CONVEX_CAST_3D_ITERATION_LIMIT ||
        result->failure_kind < BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE ||
        result->failure_kind >
            BALL_COLLISION_CONVEX_CAST_FAILURE_3D_ITERATION_LIMIT ||
        !isfinite(result->toi_fraction) || !isfinite(result->witness_distance_m) ||
        !isfinite(result->separation_before_m) ||
        !finite_vec3(result->normal_from_a_to_b) ||
        !finite_vec3(result->witness_point_a_m) ||
        !finite_vec3(result->witness_point_b_m) ||
        result->cast_iterations < 0 || result->refinement_iterations < 0 ||
        result->distance_queries < 0 || result->total_distance_iterations < 0 ||
        result->interval_rescue_intervals < 0 ||
        result->interval_rescue_queries < 0 ||
        result->interval_rescue_queries > result->distance_queries ||
        !isfinite(result->last_advancement_fraction) ||
        !isfinite(result->last_closing_motion_m) ||
        !isfinite(result->angular_travel_a_rad) ||
        !isfinite(result->angular_travel_b_rad) ||
        !isfinite(result->point_motion_bound_m) ||
        result->angular_travel_a_rad < 0.0 ||
        result->angular_travel_b_rad < 0.0 ||
        result->point_motion_bound_m < 0.0) return false;
    if (result->failure_kind != BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE)
        return result->kind == BALL_COLLISION_CONVEX_CAST_3D_INVALID ||
            result->kind == BALL_COLLISION_CONVEX_CAST_3D_ITERATION_LIMIT;
    if (result->kind == BALL_COLLISION_CONVEX_CAST_3D_INVALID ||
        result->kind == BALL_COLLISION_CONVEX_CAST_3D_ITERATION_LIMIT ||
        result->toi_fraction < 0.0 || result->toi_fraction > 1.0 ||
        result->witness_distance_m < 0.0 || result->separation_before_m < 0.0 ||
        result->distance_queries <= 0 || result->total_distance_iterations <= 0)
        return false;
    if (result->rotational_motion_used)
        return result->conservative_advancement_used &&
            result->point_motion_bound_m > 0.0 &&
            (result->angular_travel_a_rad > 1.0e-10 ||
             result->angular_travel_b_rad > 1.0e-10);
    if (result->conservative_advancement_used ||
        result->angular_travel_a_rad != 0.0 ||
        result->angular_travel_b_rad != 0.0 ||
        result->point_motion_bound_m != 0.0) return false;
    return true;
}

bool ball_collision_convex_cast_3d(
    const BallCollisionConvexMotion3D* motion_a,
    const BallCollisionConvexMotion3D* motion_b,
    const BallCollisionConvexCastConfig3D* config,
    BallCollisionConvexCastResult3D* out_result) {
    if (out_result == NULL) return false;
    failure_result(BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_ARGUMENT,
        out_result);
    if (motion_a == NULL || motion_b == NULL) return false;
    if (!ball_collision_convex_cast_3d_config_validate(config)) {
        failure_result(BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_CONFIG,
            out_result);
        return false;
    }
    if (!ball_collision_convex_motion_3d_validate(motion_a) ||
        !ball_collision_convex_motion_3d_validate(motion_b)) {
        failure_result(BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_MOTION,
            out_result);
        return false;
    }
    if (!same_orientation(motion_a->start_shape.orientation,
            motion_a->end_shape.orientation) ||
        !same_orientation(motion_b->start_shape.orientation,
            motion_b->end_shape.orientation)) {
        return ball_collision_convex_cast_rotating_3d(
            motion_a, motion_b, config, out_result);
    }
    BallCollisionConvexCastResult3D result = {0};
    BallGjkDistanceResult3D distance;
    if (!query_distance(motion_a, motion_b, 0.0, config, &result, &distance)) {
        failure_result(distance_failure(&distance), out_result);
        return false;
    }
    if (distance.kind == BALL_GJK_DISTANCE_3D_OVERLAP) {
        result.kind = BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP;
        result.failure_kind = BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE;
        result.toi_fraction = 0.0;
        copy_witness(&distance, &result);
        *out_result = result;
        return ball_collision_convex_cast_3d_result_validate(out_result);
    }
    if (distance.kind == BALL_GJK_DISTANCE_3D_TOUCHING ||
        distance.distance_m <= config->target_tolerance_m) {
        result.kind = BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING;
        result.failure_kind = BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE;
        result.toi_fraction = 0.0;
        result.separation_before_m = distance.distance_m;
        copy_witness(&distance, &result);
        *out_result = result;
        return ball_collision_convex_cast_3d_result_validate(out_result);
    }
    const BallCollisionVec3 delta_a = subtract(motion_a->end_shape.position_m,
        motion_a->start_shape.position_m);
    const BallCollisionVec3 delta_b = subtract(motion_b->end_shape.position_m,
        motion_b->start_shape.position_m);
    const BallCollisionVec3 relative_motion = subtract(delta_a, delta_b);
    double fraction = 0.0;
    double prior_fraction = 0.0;
    double prior_closing = 0.0;
    BallGjkDistanceResult3D prior_distance = distance;
    bool have_prior = false;
    for (int iteration = 1; iteration <= config->cast_iteration_limit;
        ++iteration) {
        result.cast_iterations = iteration;
        const double closing = dot(relative_motion,
            distance.normal_from_a_to_b);
        result.last_closing_motion_m = closing;
        if (!(closing > config->distance_config.distance_tolerance_m)) {
            if (have_prior && prior_closing > 0.0 && fraction > prior_fraction) {
                *out_result = result;
                return refine_stationary_contact(motion_a, motion_b, config,
                    relative_motion, prior_fraction, fraction, &prior_distance,
                    &distance, out_result);
            }
            *out_result = result;
            return finish_no_hit(motion_a, motion_b, config, out_result);
        }
        const double advancement =
            (distance.distance_m - config->target_tolerance_m) / closing;
        result.last_advancement_fraction = advancement;
        if (!isfinite(advancement) || advancement < 0.0) {
            failure_result(BALL_COLLISION_CONVEX_CAST_FAILURE_3D_STAGNATION,
                out_result);
            return false;
        }
        const double next_fraction = fraction + advancement;
        if (next_fraction > 1.0 + config->time_tolerance_fraction) {
            *out_result = result;
            return finish_no_hit(motion_a, motion_b, config, out_result);
        }
        if (next_fraction <= fraction + config->time_tolerance_fraction) {
            if (distance.distance_m <= 2.0 * config->target_tolerance_m) {
                result.kind = BALL_COLLISION_CONVEX_CAST_3D_HIT;
                result.failure_kind = BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE;
                result.toi_fraction = fraction;
                result.separation_before_m = distance.distance_m;
                copy_witness(&distance, &result);
                *out_result = result;
                return ball_collision_convex_cast_3d_result_validate(out_result);
            }
            failure_result(BALL_COLLISION_CONVEX_CAST_FAILURE_3D_STAGNATION,
                out_result);
            return false;
        }
        const double bounded_next = next_fraction > 1.0 ? 1.0 : next_fraction;
        BallGjkDistanceResult3D next_distance;
        if (!query_distance(motion_a, motion_b, bounded_next, config, &result,
                &next_distance)) {
            failure_result(distance_failure(&next_distance), out_result);
            return false;
        }
        if (next_distance.kind == BALL_GJK_DISTANCE_3D_OVERLAP ||
            next_distance.kind == BALL_GJK_DISTANCE_3D_TOUCHING ||
            next_distance.distance_m <= config->target_tolerance_m) {
            *out_result = result;
            return refine_hit(motion_a, motion_b, config, fraction,
                bounded_next, &distance, out_result);
        }
        if (bounded_next >= 1.0 - config->time_tolerance_fraction) {
            *out_result = result;
            return finish_no_hit(motion_a, motion_b, config, out_result);
        }
        prior_fraction = fraction;
        prior_closing = closing;
        prior_distance = distance;
        have_prior = true;
        fraction = bounded_next;
        distance = next_distance;
    }
    result.kind = BALL_COLLISION_CONVEX_CAST_3D_ITERATION_LIMIT;
    result.failure_kind = BALL_COLLISION_CONVEX_CAST_FAILURE_3D_ITERATION_LIMIT;
    result.toi_fraction = fraction;
    result.separation_before_m = distance.distance_m;
    copy_witness(&distance, &result);
    *out_result = result;
    return true;
}
