#include "physics/collision3d/collision_convex_cast_rotating_3d.h"

#include "physics/collision3d/collision_convex_motion_sample_3d.h"
#include "physics/collision3d/collision_convex_cast_interval_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <string.h>

static void fail(BallCollisionConvexCastFailure3D failure,
    BallCollisionConvexCastResult3D* out) {
    memset(out, 0, sizeof(*out));
    out->failure_kind = failure;
}

static bool radius(const BallGjkShape3D* shape, double* out_radius) {
    if (out_radius == NULL || !ball_gjk_shape_3d_validate(shape)) return false;
    double value = 0.0;
    if (shape->kind == BALL_GJK_SHAPE_3D_SPHERE) {
        value = shape->data.sphere_radius_m;
    } else if (shape->kind == BALL_GJK_SHAPE_3D_BOX) {
        value = ball_collision_geometry_vec3_length(
            shape->data.box_half_extents_m);
    } else if (shape->kind == BALL_GJK_SHAPE_3D_HULL) {
        for (int i = 0; i < shape->data.hull->vertex_count; ++i) {
            const double candidate = ball_collision_geometry_vec3_length(
                shape->data.hull->local_vertices[i]);
            if (candidate > value) value = candidate;
        }
    } else if (shape->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET) {
        for (size_t i = 0; i < shape->data.convex_asset->vertex_count; ++i) {
            const double candidate = ball_collision_geometry_vec3_length(
                shape->data.convex_asset->local_vertices[i]);
            if (candidate > value) value = candidate;
        }
    } else if (shape->kind == BALL_GJK_SHAPE_3D_TRIANGLE) {
        for (int i = 0; i < 3; ++i) {
            const double candidate = ball_collision_geometry_vec3_length(
                shape->data.triangle_vertices_m[i]);
            if (candidate > value) value = candidate;
        }
    }
    if (!isfinite(value) || !(value > 0.0)) return false;
    *out_radius = value;
    return true;
}

static bool distance_at(
    const BallCollisionConvexMotion3D* a,
    const BallCollisionConvexMotion3D* b,
    double fraction,
    const BallCollisionConvexCastConfig3D* config,
    BallCollisionConvexCastResult3D* result,
    BallGjkDistanceResult3D* out_distance) {
    if (out_distance == NULL) return false;
    memset(out_distance, 0, sizeof(*out_distance));
    BallGjkShape3D shape_a, shape_b;
    if (!ball_collision_convex_motion_3d_sample_shape(a, fraction, &shape_a) ||
        !ball_collision_convex_motion_3d_sample_shape(b, fraction, &shape_b))
        return false;
    ++result->distance_queries;
    if (!ball_gjk_distance_3d(&shape_a, &shape_b, &config->distance_config,
            out_distance)) return false;
    result->total_distance_iterations += out_distance->iterations;
    return ball_gjk_distance_result_3d_validate(out_distance) &&
        out_distance->kind != BALL_GJK_DISTANCE_3D_ITERATION_LIMIT;
}

static void witness(const BallGjkDistanceResult3D* distance,
    BallCollisionConvexCastResult3D* result) {
    result->witness_distance_m = distance->distance_m;
    result->separation_before_m = distance->distance_m;
    result->normal_from_a_to_b = distance->normal_from_a_to_b;
    result->witness_point_a_m = distance->closest_point_a_m;
    result->witness_point_b_m = distance->closest_point_b_m;
}

static BallCollisionConvexCastFailure3D distance_failure(
    const BallGjkDistanceResult3D* distance) {
    return distance != NULL &&
        distance->kind == BALL_GJK_DISTANCE_3D_ITERATION_LIMIT
        ? BALL_COLLISION_CONVEX_CAST_FAILURE_3D_DISTANCE_ITERATION_LIMIT
        : BALL_COLLISION_CONVEX_CAST_FAILURE_3D_DISTANCE_QUERY;
}

static bool finish(
    BallCollisionConvexCastKind3D kind,
    double fraction,
    const BallGjkDistanceResult3D* distance,
    BallCollisionConvexCastResult3D* result) {
    result->kind = kind;
    result->failure_kind = BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE;
    result->toi_fraction = fraction;
    witness(distance, result);
    return ball_collision_convex_cast_3d_result_validate(result);
}

static bool refine(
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
        if (!distance_at(a, b, middle, config, result, &distance)) {
            fail(distance_failure(&distance), result);
            return false;
        }
        ++result->refinement_iterations;
        if (distance.kind == BALL_GJK_DISTANCE_3D_OVERLAP ||
            distance.kind == BALL_GJK_DISTANCE_3D_TOUCHING ||
            distance.distance_m <= config->target_tolerance_m) {
            high = middle;
        } else {
            low = middle;
            low_distance = distance;
        }
    }
    return finish(BALL_COLLISION_CONVEX_CAST_3D_HIT, high,
        &low_distance, result);
}

bool ball_collision_convex_cast_rotating_3d(
    const BallCollisionConvexMotion3D* motion_a,
    const BallCollisionConvexMotion3D* motion_b,
    const BallCollisionConvexCastConfig3D* config,
    BallCollisionConvexCastResult3D* out_result) {
    if (out_result == NULL) return false;
    fail(BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_ARGUMENT, out_result);
    if (motion_a == NULL || motion_b == NULL ||
        !ball_collision_convex_cast_3d_config_validate(config) ||
        !ball_collision_convex_motion_3d_validate(motion_a) ||
        !ball_collision_convex_motion_3d_validate(motion_b)) return false;
    BallCollisionConvexCastResult3D result = {
        .rotational_motion_used = true,
        .conservative_advancement_used = true};
    double radius_a, radius_b;
    if (!ball_collision_convex_motion_3d_angular_travel(
            motion_a->start_shape.orientation,
            motion_a->end_shape.orientation, &result.angular_travel_a_rad) ||
        !ball_collision_convex_motion_3d_angular_travel(
            motion_b->start_shape.orientation,
            motion_b->end_shape.orientation, &result.angular_travel_b_rad) ||
        !radius(&motion_a->start_shape, &radius_a) ||
        !radius(&motion_b->start_shape, &radius_b)) {
        fail(BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_MOTION, out_result);
        return false;
    }
    const BallCollisionVec3 delta_a = ball_collision_geometry_vec3_sub(
        motion_a->end_shape.position_m, motion_a->start_shape.position_m);
    const BallCollisionVec3 delta_b = ball_collision_geometry_vec3_sub(
        motion_b->end_shape.position_m, motion_b->start_shape.position_m);
    result.point_motion_bound_m = ball_collision_geometry_vec3_length(
        ball_collision_geometry_vec3_sub(delta_a, delta_b)) +
        result.angular_travel_a_rad*radius_a +
        result.angular_travel_b_rad*radius_b;
    if (!(result.point_motion_bound_m > 0.0) ||
        !isfinite(result.point_motion_bound_m)) {
        fail(BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_MOTION, out_result);
        return false;
    }
    BallGjkDistanceResult3D distance;
    if (!distance_at(motion_a, motion_b, 0.0, config, &result, &distance)) {
        fail(distance_failure(&distance), out_result);
        return false;
    }
    if (distance.kind == BALL_GJK_DISTANCE_3D_OVERLAP) {
        if (!finish(BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP,
                0.0, &distance, &result)) return false;
        *out_result = result;
        return true;
    }
    if (distance.kind == BALL_GJK_DISTANCE_3D_TOUCHING ||
        distance.distance_m <= config->target_tolerance_m) {
        if (!finish(BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING,
                0.0, &distance, &result)) return false;
        *out_result = result;
        return true;
    }
    double fraction = 0.0;
    for (int iteration = 1; iteration <= config->cast_iteration_limit; ++iteration) {
        result.cast_iterations = iteration;
        const double advancement =
            (distance.distance_m-config->target_tolerance_m) /
            result.point_motion_bound_m;
        result.last_advancement_fraction = advancement;
        result.last_closing_motion_m = result.point_motion_bound_m;
        if (!isfinite(advancement) || advancement < 0.0) {
            fail(BALL_COLLISION_CONVEX_CAST_FAILURE_3D_STAGNATION, out_result);
            return false;
        }
        if (advancement <= config->time_tolerance_fraction) {
            if (!finish(BALL_COLLISION_CONVEX_CAST_3D_HIT,
                    fraction, &distance, &result)) return false;
            *out_result = result;
            return true;
        }
        const double next = fmin(1.0, fraction+advancement);
        BallGjkDistanceResult3D next_distance;
        if (!distance_at(motion_a, motion_b, next, config,
                &result, &next_distance)) {
            fail(distance_failure(&next_distance), out_result);
            return false;
        }
        if (next_distance.kind == BALL_GJK_DISTANCE_3D_OVERLAP ||
            next_distance.kind == BALL_GJK_DISTANCE_3D_TOUCHING ||
            next_distance.distance_m <= config->target_tolerance_m) {
            if (!refine(motion_a, motion_b, config, fraction, next,
                    distance, &result)) return false;
            *out_result = result;
            return true;
        }
        if (next >= 1.0-config->time_tolerance_fraction) {
            if (!finish(BALL_COLLISION_CONVEX_CAST_3D_NO_HIT,
                    1.0, &next_distance, &result)) return false;
            *out_result = result;
            return true;
        }
        fraction = next;
        distance = next_distance;
    }
    result.kind = BALL_COLLISION_CONVEX_CAST_3D_ITERATION_LIMIT;
    result.failure_kind = BALL_COLLISION_CONVEX_CAST_FAILURE_3D_ITERATION_LIMIT;
    result.toi_fraction = fraction;
    witness(&distance, &result);
    *out_result = result;
    if (ball_collision_convex_cast_interval_rescue_3d(
            motion_a, motion_b, config, &result, out_result)) return true;
    return ball_collision_convex_cast_3d_result_validate(out_result);
}
