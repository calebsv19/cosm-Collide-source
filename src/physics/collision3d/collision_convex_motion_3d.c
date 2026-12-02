#include "physics/collision3d/collision_convex_motion_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/collision3d/collision_convex_motion_sample_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool finite_vec(BallCollisionVec3 value) {
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static bool same_geometry(const BallGjkShape3D* a, const BallGjkShape3D* b) {
    if (a->kind != b->kind) return false;
    switch (a->kind) {
        case BALL_GJK_SHAPE_3D_SPHERE:
            return a->data.sphere_radius_m == b->data.sphere_radius_m;
        case BALL_GJK_SHAPE_3D_BOX:
            return a->data.box_half_extents_m.x == b->data.box_half_extents_m.x &&
                a->data.box_half_extents_m.y == b->data.box_half_extents_m.y &&
                a->data.box_half_extents_m.z == b->data.box_half_extents_m.z;
        case BALL_GJK_SHAPE_3D_HULL:
            return a->data.hull == b->data.hull;
        case BALL_GJK_SHAPE_3D_CONVEX_ASSET:
            return a->data.convex_asset == b->data.convex_asset;
        case BALL_GJK_SHAPE_3D_TRIANGLE:
            return memcmp(a->data.triangle_vertices_m,
                b->data.triangle_vertices_m,
                sizeof(a->data.triangle_vertices_m)) == 0;
        default:
            return false;
    }
}

static bool bounding_radius(const BallGjkShape3D* shape, double* out_radius_m) {
    if (out_radius_m == NULL || !ball_gjk_shape_3d_validate(shape)) return false;
    double radius = 0.0;
    if (shape->kind == BALL_GJK_SHAPE_3D_SPHERE) {
        radius = shape->data.sphere_radius_m;
    } else if (shape->kind == BALL_GJK_SHAPE_3D_BOX) {
        radius = ball_collision_geometry_vec3_length(shape->data.box_half_extents_m);
    } else if (shape->kind == BALL_GJK_SHAPE_3D_HULL) {
        for (int i = 0; i < shape->data.hull->vertex_count; ++i) {
            const double candidate = ball_collision_geometry_vec3_length(
                shape->data.hull->local_vertices[i]);
            if (candidate > radius) radius = candidate;
        }
    } else if (shape->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET) {
        for (size_t i = 0; i < shape->data.convex_asset->vertex_count; ++i) {
            const double candidate = ball_collision_geometry_vec3_length(
                shape->data.convex_asset->local_vertices[i]);
            if (candidate > radius) radius = candidate;
        }
    } else if (shape->kind == BALL_GJK_SHAPE_3D_TRIANGLE) {
        for (int i = 0; i < 3; ++i) {
            const double candidate = ball_collision_geometry_vec3_length(
                shape->data.triangle_vertices_m[i]);
            if (candidate > radius) radius = candidate;
        }
    }
    if (!isfinite(radius) || !(radius > 0.0)) return false;
    *out_radius_m = radius;
    return true;
}

static bool envelope_validate(const BallCollisionConvexMotionEnvelope3D* envelope) {
    return envelope != NULL && ball_collision_aabb_3d_validate(&envelope->bounds) &&
        isfinite(envelope->bounding_radius_m) && envelope->bounding_radius_m > 0.0 &&
        isfinite(envelope->center_travel_m) && envelope->center_travel_m >= 0.0 &&
        isfinite(envelope->angular_travel_rad) && envelope->angular_travel_rad >= 0.0 &&
        isfinite(envelope->point_travel_bound_m) &&
        envelope->point_travel_bound_m >= envelope->center_travel_m;
}

static bool endpoint_contact(BallGjkIntersectionKind3D kind) {
    return kind == BALL_GJK_INTERSECTION_3D_TOUCHING ||
        kind == BALL_GJK_INTERSECTION_3D_OVERLAP;
}

static bool fail_result(BallCollisionConvexMotionPairResult3D* out,
    BallCollisionConvexMotionFailure3D failure_kind) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
        out->failure_kind = failure_kind;
    }
    return false;
}

BallCollisionConvexMotionConfig3D
ball_collision_convex_motion_3d_default_config(void) {
    return (BallCollisionConvexMotionConfig3D){
        .maximum_relative_motion_fraction = 0.5,
        .aabb_padding_m = 1.0e-9,
        .gjk_iteration_limit = BALL_GJK_3D_DEFAULT_ITERATION_LIMIT,
    };
}

bool ball_collision_convex_motion_3d_config_validate(
    const BallCollisionConvexMotionConfig3D* config) {
    return config != NULL && isfinite(config->maximum_relative_motion_fraction) &&
        config->maximum_relative_motion_fraction > 0.0 &&
        config->maximum_relative_motion_fraction <= 1.0 &&
        isfinite(config->aabb_padding_m) && config->aabb_padding_m >= 0.0 &&
        config->aabb_padding_m <= 1.0 && config->gjk_iteration_limit >= 1 &&
        config->gjk_iteration_limit <= BALL_GJK_3D_MAX_ITERATION_LIMIT;
}

bool ball_collision_convex_motion_3d_validate(
    const BallCollisionConvexMotion3D* motion) {
    return motion != NULL && ball_gjk_shape_3d_validate(&motion->start_shape) &&
        ball_gjk_shape_3d_validate(&motion->end_shape) &&
        same_geometry(&motion->start_shape, &motion->end_shape);
}

bool ball_collision_convex_motion_3d_envelope(
    const BallCollisionConvexMotion3D* motion, double padding_m,
    BallCollisionConvexMotionEnvelope3D* out_envelope) {
    if (out_envelope == NULL) return false;
    memset(out_envelope, 0, sizeof(*out_envelope));
    if (!ball_collision_convex_motion_3d_validate(motion) ||
        !isfinite(padding_m) || padding_m < 0.0 || padding_m > 1.0) return false;
    double radius, angle;
    if (!bounding_radius(&motion->start_shape, &radius) ||
        !ball_collision_convex_motion_3d_angular_travel(
            motion->start_shape.orientation,
            motion->end_shape.orientation, &angle)) return false;
    const BallCollisionVec3 start = motion->start_shape.position_m;
    const BallCollisionVec3 end = motion->end_shape.position_m;
    const double expanded = radius + padding_m;
    const BallCollisionAabb3D bounds = {
        .min_m = {fmin(start.x, end.x) - expanded,
            fmin(start.y, end.y) - expanded,
            fmin(start.z, end.z) - expanded},
        .max_m = {fmax(start.x, end.x) + expanded,
            fmax(start.y, end.y) + expanded,
            fmax(start.z, end.z) + expanded},
    };
    const double center_travel = ball_collision_geometry_vec3_length(
        ball_collision_geometry_vec3_sub(end, start));
    const BallCollisionConvexMotionEnvelope3D built = {
        .bounds = bounds,
        .bounding_radius_m = radius,
        .center_travel_m = center_travel,
        .angular_travel_rad = angle,
        .point_travel_bound_m = center_travel + angle * radius,
    };
    if (!finite_vec(start) || !finite_vec(end) || !envelope_validate(&built))
        return false;
    *out_envelope = built;
    return true;
}

bool ball_collision_convex_motion_pair_3d_classify(
    const BallCollisionConvexMotion3D* motion_a,
    const BallCollisionConvexMotion3D* motion_b,
    const BallCollisionConvexMotionConfig3D* config,
    BallCollisionConvexMotionPairResult3D* out_result) {
    if (out_result == NULL) return false;
    memset(out_result, 0, sizeof(*out_result));
    if (motion_a == NULL || motion_b == NULL)
        return fail_result(out_result,
            BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_ARGUMENT);
    if (!ball_collision_convex_motion_3d_config_validate(config))
        return fail_result(out_result,
            BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_CONFIG);
    if (!ball_collision_convex_motion_3d_validate(motion_a) ||
        !ball_collision_convex_motion_3d_validate(motion_b))
        return fail_result(out_result,
            BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_MOTION);
    BallCollisionConvexMotionPairResult3D result = {0};
    if (!ball_collision_convex_motion_3d_envelope(
            motion_a, config->aabb_padding_m, &result.envelope_a) ||
        !ball_collision_convex_motion_3d_envelope(
            motion_b, config->aabb_padding_m, &result.envelope_b))
        return fail_result(out_result,
            BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_ENVELOPE_BUILD);
    BallGjkResult3D start, end;
    if (!ball_gjk_intersect_3d(&motion_a->start_shape, &motion_b->start_shape,
            config->gjk_iteration_limit, &start) ||
        !ball_gjk_intersect_3d(&motion_a->end_shape, &motion_b->end_shape,
            config->gjk_iteration_limit, &end))
        return fail_result(out_result,
            BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_GJK_QUERY);
    if (start.kind == BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT ||
        end.kind == BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT)
        return fail_result(out_result,
            BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_GJK_ITERATION_LIMIT);
    double length_a, length_b;
    if (!ball_gjk_shape_3d_characteristic_length_m(
            &motion_a->start_shape, &length_a) ||
        !ball_gjk_shape_3d_characteristic_length_m(
            &motion_b->start_shape, &length_b))
        return fail_result(out_result,
            BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_MOTION);
    const BallCollisionVec3 delta_a = ball_collision_geometry_vec3_sub(
        motion_a->end_shape.position_m, motion_a->start_shape.position_m);
    const BallCollisionVec3 delta_b = ball_collision_geometry_vec3_sub(
        motion_b->end_shape.position_m, motion_b->start_shape.position_m);
    result.failure_kind = BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_NONE;
    result.start_intersection = start.kind;
    result.end_intersection = end.kind;
    result.swept_aabb_overlap = ball_collision_convex_broadphase_3d_aabb_overlap(
        &result.envelope_a.bounds, &result.envelope_b.bounds);
    result.relative_motion_bound_m = ball_collision_geometry_vec3_length(
        ball_collision_geometry_vec3_sub(delta_a, delta_b)) +
        result.envelope_a.angular_travel_rad * result.envelope_a.bounding_radius_m +
        result.envelope_b.angular_travel_rad * result.envelope_b.bounding_radius_m;
    result.minimum_characteristic_length_m = fmin(length_a, length_b);
    result.relative_motion_fraction = result.relative_motion_bound_m /
        result.minimum_characteristic_length_m;
    result.endpoint_miss_risk = result.swept_aabb_overlap &&
        !endpoint_contact(result.start_intersection) &&
        !endpoint_contact(result.end_intersection) &&
        result.relative_motion_bound_m > 0.0;
    result.ccd_required = result.swept_aabb_overlap &&
        result.relative_motion_fraction > config->maximum_relative_motion_fraction;
    if (!ball_collision_convex_motion_pair_3d_result_validate(&result))
        return fail_result(out_result,
            BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_MOTION);
    *out_result = result;
    return true;
}

bool ball_collision_convex_motion_pair_3d_result_validate(
    const BallCollisionConvexMotionPairResult3D* result) {
    if (result == NULL || result->failure_kind <
            BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_NONE ||
        result->failure_kind >
            BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_GJK_ITERATION_LIMIT)
        return false;
    if (result->failure_kind != BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_NONE)
        return result->start_intersection == BALL_GJK_INTERSECTION_3D_INVALID &&
            result->end_intersection == BALL_GJK_INTERSECTION_3D_INVALID &&
            !result->swept_aabb_overlap && !result->endpoint_miss_risk &&
            !result->ccd_required;
    if (!envelope_validate(&result->envelope_a) ||
        !envelope_validate(&result->envelope_b) ||
        result->start_intersection < BALL_GJK_INTERSECTION_3D_SEPARATED ||
        result->start_intersection > BALL_GJK_INTERSECTION_3D_OVERLAP ||
        result->end_intersection < BALL_GJK_INTERSECTION_3D_SEPARATED ||
        result->end_intersection > BALL_GJK_INTERSECTION_3D_OVERLAP ||
        !isfinite(result->relative_motion_bound_m) ||
        result->relative_motion_bound_m < 0.0 ||
        !isfinite(result->minimum_characteristic_length_m) ||
        result->minimum_characteristic_length_m <= 0.0 ||
        !isfinite(result->relative_motion_fraction) ||
        result->relative_motion_fraction < 0.0) return false;
    if (result->endpoint_miss_risk && (!result->swept_aabb_overlap ||
            endpoint_contact(result->start_intersection) ||
            endpoint_contact(result->end_intersection))) return false;
    if (result->ccd_required && !result->swept_aabb_overlap) return false;
    return true;
}

const char* ball_collision_convex_motion_3d_failure_name(
    BallCollisionConvexMotionFailure3D failure_kind) {
    switch (failure_kind) {
        case BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_NONE: return "none";
        case BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_ARGUMENT:
            return "invalid_argument";
        case BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_CONFIG:
            return "invalid_config";
        case BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_MOTION:
            return "invalid_motion";
        case BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_ENVELOPE_BUILD:
            return "envelope_build";
        case BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_GJK_QUERY:
            return "gjk_query";
        case BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_GJK_ITERATION_LIMIT:
            return "gjk_iteration_limit";
    }
    return "unknown";
}

bool ball_collision_convex_motion_pair_3d_result_write(
    const BallCollisionConvexMotionPairResult3D* result,
    char* buffer, size_t buffer_size) {
    if (!ball_collision_convex_motion_pair_3d_result_validate(result) ||
        buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_motion failure=%s start=%s end=%s swept=%d endpoint_miss=%d ccd_required=%d relative_bound=%.12gm min_length=%.12gm motion_fraction=%.12g radius_a=%.12gm radius_b=%.12gm angular_a=%.12grad angular_b=%.12grad",
        ball_collision_convex_motion_3d_failure_name(result->failure_kind),
        ball_gjk_intersection_kind_3d_name(result->start_intersection),
        ball_gjk_intersection_kind_3d_name(result->end_intersection),
        result->swept_aabb_overlap ? 1 : 0,
        result->endpoint_miss_risk ? 1 : 0,
        result->ccd_required ? 1 : 0,
        result->relative_motion_bound_m,
        result->minimum_characteristic_length_m,
        result->relative_motion_fraction,
        result->envelope_a.bounding_radius_m,
        result->envelope_b.bounding_radius_m,
        result->envelope_a.angular_travel_rad,
        result->envelope_b.angular_travel_rad);
    return written >= 0 && (size_t)written < buffer_size;
}
