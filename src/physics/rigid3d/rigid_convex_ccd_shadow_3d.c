#include "physics/rigid3d/rigid_convex_ccd_shadow_3d.h"

#include "physics/collision3d/collision_convex_motion_sample_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <string.h>

static bool same_vec(BallCollisionVec3 a, BallCollisionVec3 b) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

static bool same_quat(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return a.w == b.w && a.x == b.x && a.y == b.y && a.z == b.z;
}

static bool same_shape(
    const BallCollisionShape3D* a, const BallCollisionShape3D* b) {
    if (a->kind != b->kind) return false;
    if (a->kind == BALL_COLLISION_SHAPE_3D_SPHERE)
        return a->data.sphere.radius_m == b->data.sphere.radius_m;
    if (a->kind == BALL_COLLISION_SHAPE_3D_BOX)
        return same_vec(a->data.box.half_extents_m,
            b->data.box.half_extents_m);
    return false;
}

static bool same_body_contract(
    const BallRigidBody3D* a, const BallRigidBody3D* b) {
    return a->id == b->id && a->is_static == b->is_static &&
        same_shape(&a->shape, &b->shape) && a->mass_kg == b->mass_kg &&
        a->inverse_mass == b->inverse_mass &&
        same_vec(a->inertia_kg_m2, b->inertia_kg_m2) &&
        same_vec(a->inverse_inertia, b->inverse_inertia) &&
        a->material.restitution == b->material.restitution &&
        a->material.friction == b->material.friction;
}

static bool fail_result(BallRigid3DConvexCcdShadowResult* out,
    BallRigid3DConvexCcdShadowFailure failure) {
    if (out != NULL) {
        memset(out, 0, sizeof(*out));
        out->failure_kind = failure;
        out->body_a_id = -1;
        out->body_b_id = -1;
    }
    return false;
}

static BallGjkShape3D interpolate_shape(
    const BallCollisionConvexMotion3D* motion, double fraction) {
    BallGjkShape3D shape;
    if (!ball_collision_convex_motion_3d_sample_shape(
            motion, fraction, &shape)) return motion->start_shape;
    return shape;
}

static bool endpoint_is_contact(BallConvexPenetrationKind3D kind) {
    return kind == BALL_CONVEX_PENETRATION_3D_TOUCHING ||
        kind == BALL_CONVEX_PENETRATION_3D_OVERLAP;
}

static BallRigid3DConvexCcdShadowFallback cast_fallback(
    BallCollisionConvexCastFailure3D failure) {
    if (failure == BALL_COLLISION_CONVEX_CAST_FAILURE_3D_UNSUPPORTED_ROTATION)
        return BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_UNSUPPORTED_ROTATION;
    if (failure == BALL_COLLISION_CONVEX_CAST_FAILURE_3D_ITERATION_LIMIT)
        return BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_CAST_ITERATION_LIMIT;
    if (failure ==
            BALL_COLLISION_CONVEX_CAST_FAILURE_3D_DISTANCE_ITERATION_LIMIT)
        return BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_DISTANCE_ITERATION_LIMIT;
    return BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_CAST_QUERY;
}

static void set_fallback(BallRigid3DConvexCcdShadowResult* result,
    BallRigid3DConvexCcdShadowFallback fallback) {
    result->kind = BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK;
    result->fallback_kind = fallback;
}

static bool build_motion(const BallRigid3DConvexCcdBodyFrame* frame,
    BallCollisionConvexMotion3D* out_motion) {
    return out_motion != NULL &&
        ball_rigid3d_body_gjk_shape(
            &frame->start_body, frame->hull, &out_motion->start_shape) &&
        ball_rigid3d_body_gjk_shape(
            &frame->end_body, frame->hull, &out_motion->end_shape) &&
        ball_collision_convex_motion_3d_validate(out_motion);
}

static BallCollisionVec3 manifold_centroid(
    const BallConvexSupportManifold3D* manifold) {
    BallCollisionVec3 result = ball_collision_vec3(0.0, 0.0, 0.0);
    for (int i = 0; i < manifold->point_count; ++i)
        result = ball_collision_geometry_vec3_add(
            result, manifold->points[i].point_m);
    return ball_collision_geometry_vec3_scale(
        result, 1.0 / (double)manifold->point_count);
}

static void record_contact_metrics(BallRigid3DConvexCcdShadowResult* result,
    const BallCollisionConvexMotion3D* motion_a,
    const BallCollisionConvexMotion3D* motion_b) {
    const BallCollisionVec3 delta_a = ball_collision_geometry_vec3_sub(
        motion_a->end_shape.position_m, motion_a->start_shape.position_m);
    const BallCollisionVec3 delta_b = ball_collision_geometry_vec3_sub(
        motion_b->end_shape.position_m, motion_b->start_shape.position_m);
    const BallCollisionVec3 relative = ball_collision_geometry_vec3_sub(
        delta_a, delta_b);
    result->relative_normal_motion_m = result->cast.rotational_motion_used
        ? result->cast.point_motion_bound_m
        : ball_collision_geometry_vec3_dot(
            relative, result->cast.normal_from_a_to_b);
    result->cast_manifold_normal_alignment = ball_collision_geometry_vec3_dot(
        result->cast.normal_from_a_to_b,
        result->toi_manifold.normal_from_a_to_b);
    const BallCollisionVec3 witness_mid = ball_collision_geometry_vec3_scale(
        ball_collision_geometry_vec3_add(result->cast.witness_point_a_m,
            result->cast.witness_point_b_m), 0.5);
    result->normal_witness_offset_m = fabs(ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(
            manifold_centroid(&result->toi_manifold), witness_mid),
        result->cast.normal_from_a_to_b));
}

static bool probe_toi_manifold(BallRigid3DConvexCcdShadowResult* result,
    const BallCollisionConvexMotion3D* motion_a,
    const BallCollisionConvexMotion3D* motion_b,
    const BallRigid3DConvexCcdShadowConfig* config) {
    double advance = config->initial_manifold_probe_fraction;
    for (int iteration = 1;
         iteration <= config->manifold_probe_iteration_limit; ++iteration) {
        if (advance > config->maximum_manifold_probe_fraction)
            advance = config->maximum_manifold_probe_fraction;
        double fraction = result->cast.toi_fraction + advance;
        if (fraction > 1.0) fraction = 1.0;
        const BallGjkShape3D shape_a = interpolate_shape(motion_a, fraction);
        const BallGjkShape3D shape_b = interpolate_shape(motion_b, fraction);
        BallConvexPenetrationResult3D penetration;
        ++result->manifold_probe_iterations;
        if (!ball_convex_penetration_3d(&shape_a, &shape_b,
                config->penetration_direction_limit, &penetration) ||
            !ball_convex_penetration_result_3d_validate(&penetration) ||
            penetration.kind == BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT) {
            set_fallback(result,
                BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_PENETRATION);
            return true;
        }
        result->toi_penetration = penetration;
        result->manifold_sample_fraction = fraction;
        result->manifold_probe_advance_fraction =
            fraction - result->cast.toi_fraction;
        if (penetration.kind == BALL_CONVEX_PENETRATION_3D_OVERLAP) {
            if (!ball_convex_support_manifold_3d(&shape_a, &shape_b,
                    &penetration, &result->toi_manifold)) {
                set_fallback(result,
                    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_MANIFOLD);
                return true;
            }
            result->toi_manifold_valid = true;
            result->endpoint_miss_recovered = result->motion.endpoint_miss_risk &&
                !result->endpoint_contact;
            result->kind = BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT;
            record_contact_metrics(result, motion_a, motion_b);
            return true;
        }
        if (fraction >= 1.0 ||
            advance >= config->maximum_manifold_probe_fraction) break;
        advance *= 2.0;
    }
    set_fallback(result,
        BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_EXHAUSTED);
    return true;
}

BallRigid3DConvexCcdShadowConfig
ball_rigid3d_convex_ccd_shadow_default_config(void) {
    return (BallRigid3DConvexCcdShadowConfig){
        .motion = ball_collision_convex_motion_3d_default_config(),
        .cast = ball_collision_convex_cast_3d_default_config(),
        .penetration_direction_limit = 40,
        .manifold_probe_iteration_limit = 12,
        .initial_manifold_probe_fraction = 1.0e-7,
        .maximum_manifold_probe_fraction = 1.0e-3,
    };
}

bool ball_rigid3d_convex_ccd_shadow_config_validate(
    const BallRigid3DConvexCcdShadowConfig* config) {
    return config != NULL &&
        ball_collision_convex_motion_3d_config_validate(&config->motion) &&
        ball_collision_convex_cast_3d_config_validate(&config->cast) &&
        config->penetration_direction_limit >= 4 &&
        config->penetration_direction_limit <= 128 &&
        config->manifold_probe_iteration_limit >= 1 &&
        config->manifold_probe_iteration_limit <=
            BALL_RIGID3D_CONVEX_CCD_SHADOW_MAX_PROBE_ITERATIONS &&
        isfinite(config->initial_manifold_probe_fraction) &&
        config->initial_manifold_probe_fraction > 0.0 &&
        isfinite(config->maximum_manifold_probe_fraction) &&
        config->maximum_manifold_probe_fraction >=
            config->initial_manifold_probe_fraction &&
        config->maximum_manifold_probe_fraction <= 1.0;
}

bool ball_rigid3d_convex_ccd_body_frame_validate(
    const BallRigid3DConvexCcdBodyFrame* frame) {
    if (frame == NULL || !ball_rigid_body_validate_3d(&frame->start_body) ||
        !ball_rigid_body_validate_3d(&frame->end_body) ||
        frame->start_body.id < 0 ||
        !same_body_contract(&frame->start_body, &frame->end_body) ||
        frame->start_body.shape.kind == BALL_COLLISION_SHAPE_3D_PLANE ||
        (frame->hull != NULL &&
         !ball_collision_convex_hull_3d_validate(frame->hull))) return false;
    if (frame->start_body.is_static &&
        (!same_vec(frame->start_body.position_m, frame->end_body.position_m) ||
         !same_quat(frame->start_body.orientation,
             frame->end_body.orientation) ||
         !same_vec(frame->start_body.velocity_mps,
             frame->end_body.velocity_mps) ||
         !same_vec(frame->start_body.angular_velocity_radps,
             frame->end_body.angular_velocity_radps))) return false;
    BallGjkShape3D start_shape;
    BallGjkShape3D end_shape;
    return ball_rigid3d_body_gjk_shape(
            &frame->start_body, frame->hull, &start_shape) &&
        ball_rigid3d_body_gjk_shape(
            &frame->end_body, frame->hull, &end_shape);
}

bool ball_rigid3d_convex_ccd_body_frame_init(
    const BallRigidBody3D* start_body,
    const BallRigidBody3D* end_body,
    const BallCollisionConvexHull3D* optional_hull,
    BallRigid3DConvexCcdBodyFrame* out_frame) {
    if (out_frame == NULL) return false;
    memset(out_frame, 0, sizeof(*out_frame));
    if (start_body == NULL || end_body == NULL) return false;
    BallRigid3DConvexCcdBodyFrame frame = {
        .start_body = *start_body,
        .end_body = *end_body,
        .hull = optional_hull,
    };
    if (!ball_rigid3d_convex_ccd_body_frame_validate(&frame)) return false;
    *out_frame = frame;
    return true;
}

const char* ball_rigid3d_convex_ccd_shadow_kind_name(
    BallRigid3DConvexCcdShadowKind kind) {
    switch (kind) {
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_DISCRETE_ONLY:
            return "discrete_only";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_NO_HIT: return "no_hit";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT:
            return "initial_contact";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT: return "toi_contact";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK: return "fallback";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_INVALID:
        default: return "invalid";
    }
}

const char* ball_rigid3d_convex_ccd_shadow_failure_name(
    BallRigid3DConvexCcdShadowFailure failure) {
    switch (failure) {
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_ARGUMENT:
            return "invalid_argument";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_CONFIG:
            return "invalid_config";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_BODY_FRAME:
            return "invalid_body_frame";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_PAIR:
            return "invalid_pair";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_SHAPE_BUILD:
            return "shape_build";
    }
    return "unknown";
}

const char* ball_rigid3d_convex_ccd_shadow_fallback_name(
    BallRigid3DConvexCcdShadowFallback fallback) {
    switch (fallback) {
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE: return "none";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_MOTION_QUERY:
            return "motion_query";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_MOTION_ITERATION_LIMIT:
            return "motion_iteration_limit";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_ENDPOINT_PENETRATION:
            return "endpoint_penetration";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_ENDPOINT_MANIFOLD:
            return "endpoint_manifold";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_UNSUPPORTED_ROTATION:
            return "unsupported_rotation";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_CAST_QUERY:
            return "cast_query";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_CAST_ITERATION_LIMIT:
            return "cast_iteration_limit";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_DISTANCE_ITERATION_LIMIT:
            return "distance_iteration_limit";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_PENETRATION:
            return "probe_penetration";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_MANIFOLD:
            return "probe_manifold";
        case BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_EXHAUSTED:
            return "probe_exhausted";
    }
    return "unknown";
}

bool ball_rigid3d_convex_ccd_shadow_result_validate(
    const BallRigid3DConvexCcdShadowResult* result) {
    if (result == NULL || result->failure_kind <
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_NONE ||
        result->failure_kind >
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_SHAPE_BUILD ||
        result->fallback_kind < BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE ||
        result->fallback_kind >
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_EXHAUSTED)
        return false;
    if (result->failure_kind != BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_NONE)
        return result->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_INVALID &&
            result->fallback_kind ==
                BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE &&
            result->body_a_id == -1 && result->body_b_id == -1 &&
            !result->cast_attempted && !result->endpoint_penetration_valid &&
            !result->endpoint_contact &&
            !result->endpoint_manifold_valid && !result->toi_manifold_valid;
    if (result->kind <= BALL_RIGID3D_CONVEX_CCD_SHADOW_INVALID ||
        result->kind > BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK ||
        result->body_a_id < 0 || result->body_b_id < 0 ||
        result->body_a_id == result->body_b_id ||
        !ball_collision_convex_motion_pair_3d_result_validate(&result->motion))
        return false;
    if (!result->endpoint_penetration_valid) {
        return result->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK &&
            !result->cast_attempted && !result->endpoint_contact &&
            !result->endpoint_manifold_valid && !result->toi_manifold_valid &&
            (result->fallback_kind ==
                BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_MOTION_QUERY ||
             result->fallback_kind ==
                BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_MOTION_ITERATION_LIMIT ||
             result->fallback_kind ==
                BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_ENDPOINT_PENETRATION);
    }
    if (!ball_convex_penetration_result_3d_validate(
            &result->endpoint_penetration) ||
        result->endpoint_contact != endpoint_is_contact(
            result->endpoint_penetration.kind) ||
        (result->endpoint_manifold_valid &&
         result->endpoint_penetration.kind !=
            BALL_CONVEX_PENETRATION_3D_OVERLAP) ||
        (!result->endpoint_manifold_valid &&
         result->endpoint_penetration.kind ==
            BALL_CONVEX_PENETRATION_3D_OVERLAP &&
         !(result->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK &&
           result->fallback_kind ==
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_ENDPOINT_MANIFOLD)) ||
        (result->endpoint_manifold_valid &&
         !ball_convex_manifold_3d_validate(&result->endpoint_manifold)))
        return false;
    if (result->cast_attempted &&
        !ball_collision_convex_cast_3d_result_validate(&result->cast))
        return false;
    if (result->toi_manifold_valid &&
        (!ball_convex_penetration_result_3d_validate(&result->toi_penetration) ||
         result->toi_penetration.kind != BALL_CONVEX_PENETRATION_3D_OVERLAP ||
         !ball_convex_manifold_3d_validate(&result->toi_manifold) ||
         !isfinite(result->manifold_sample_fraction) ||
         result->manifold_sample_fraction < result->cast.toi_fraction ||
         result->manifold_sample_fraction > 1.0)) return false;
    if (result->endpoint_miss_recovered &&
        (!result->toi_manifold_valid || result->endpoint_contact ||
         !result->motion.endpoint_miss_risk)) return false;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK)
        return result->fallback_kind !=
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE;
    if (result->fallback_kind !=
        BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_NONE) return false;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT)
        return result->cast_attempted && result->cast.kind ==
            BALL_COLLISION_CONVEX_CAST_3D_HIT && result->toi_manifold_valid &&
            isfinite(result->relative_normal_motion_m) &&
            result->relative_normal_motion_m > 0.0 &&
            isfinite(result->cast_manifold_normal_alignment) &&
            result->cast_manifold_normal_alignment >= -1.000001 &&
            result->cast_manifold_normal_alignment <= 1.000001 &&
            isfinite(result->normal_witness_offset_m) &&
            result->normal_witness_offset_m >= 0.0;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT)
        return result->cast_attempted &&
            (result->cast.kind ==
                BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING ||
             result->cast.kind ==
                BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP);
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_NO_HIT)
        return result->cast_attempted && result->cast.kind ==
            BALL_COLLISION_CONVEX_CAST_3D_NO_HIT &&
            !result->toi_manifold_valid;
    return result->kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_DISCRETE_ONLY &&
        !result->cast_attempted && !result->motion.ccd_required;
}

bool ball_rigid3d_convex_ccd_shadow_pair(
    const BallRigid3DConvexCcdBodyFrame* body_a,
    const BallRigid3DConvexCcdBodyFrame* body_b,
    const BallRigid3DConvexCcdShadowConfig* config,
    BallRigid3DConvexCcdShadowResult* out_result) {
    if (out_result == NULL) return false;
    if (body_a == NULL || body_b == NULL)
        return fail_result(out_result,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_ARGUMENT);
    if (!ball_rigid3d_convex_ccd_shadow_config_validate(config))
        return fail_result(out_result,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_CONFIG);
    if (!ball_rigid3d_convex_ccd_body_frame_validate(body_a) ||
        !ball_rigid3d_convex_ccd_body_frame_validate(body_b))
        return fail_result(out_result,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_BODY_FRAME);
    if (body_a->start_body.id == body_b->start_body.id ||
        (body_a->start_body.is_static && body_b->start_body.is_static))
        return fail_result(out_result,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_INVALID_PAIR);
    BallCollisionConvexMotion3D motion_a;
    BallCollisionConvexMotion3D motion_b;
    if (!build_motion(body_a, &motion_a) || !build_motion(body_b, &motion_b))
        return fail_result(out_result,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FAILURE_SHAPE_BUILD);
    BallRigid3DConvexCcdShadowResult result = {
        .body_a_id = body_a->start_body.id,
        .body_b_id = body_b->start_body.id,
    };
    if (!ball_collision_convex_motion_pair_3d_classify(
            &motion_a, &motion_b, &config->motion, &result.motion)) {
        set_fallback(&result,
            result.motion.failure_kind ==
                BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_GJK_ITERATION_LIMIT
                ? BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_MOTION_ITERATION_LIMIT
                : BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_MOTION_QUERY);
        *out_result = result;
        return ball_rigid3d_convex_ccd_shadow_result_validate(out_result);
    }
    if (!ball_convex_penetration_3d(&motion_a.end_shape, &motion_b.end_shape,
            config->penetration_direction_limit,
            &result.endpoint_penetration) ||
        !ball_convex_penetration_result_3d_validate(
            &result.endpoint_penetration) ||
        result.endpoint_penetration.kind ==
            BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT) {
        set_fallback(&result,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_ENDPOINT_PENETRATION);
        *out_result = result;
        return ball_rigid3d_convex_ccd_shadow_result_validate(out_result);
    }
    result.endpoint_contact = endpoint_is_contact(
        result.endpoint_penetration.kind);
    result.endpoint_penetration_valid = true;
    if (result.endpoint_penetration.kind ==
            BALL_CONVEX_PENETRATION_3D_OVERLAP) {
        if (!ball_convex_support_manifold_3d(
                &motion_a.end_shape, &motion_b.end_shape,
                &result.endpoint_penetration, &result.endpoint_manifold)) {
            set_fallback(&result,
                BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_ENDPOINT_MANIFOLD);
            *out_result = result;
            return ball_rigid3d_convex_ccd_shadow_result_validate(out_result);
        }
        result.endpoint_manifold_valid = true;
    }
    if (!result.motion.ccd_required) {
        result.kind = BALL_RIGID3D_CONVEX_CCD_SHADOW_DISCRETE_ONLY;
        *out_result = result;
        return ball_rigid3d_convex_ccd_shadow_result_validate(out_result);
    }
    result.cast_attempted = true;
    if (!ball_collision_convex_cast_3d(
            &motion_a, &motion_b, &config->cast, &result.cast)) {
        set_fallback(&result, cast_fallback(result.cast.failure_kind));
        *out_result = result;
        return ball_rigid3d_convex_ccd_shadow_result_validate(out_result);
    }
    if (result.cast.kind == BALL_COLLISION_CONVEX_CAST_3D_ITERATION_LIMIT) {
        set_fallback(&result,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_CAST_ITERATION_LIMIT);
    } else if (result.cast.kind == BALL_COLLISION_CONVEX_CAST_3D_NO_HIT) {
        result.kind = BALL_RIGID3D_CONVEX_CCD_SHADOW_NO_HIT;
    } else if (result.cast.kind ==
            BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING) {
        result.kind = BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT;
    } else if (result.cast.kind ==
            BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP) {
        result.kind = BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT;
        const BallGjkShape3D start_a = motion_a.start_shape;
        const BallGjkShape3D start_b = motion_b.start_shape;
        if (!ball_convex_penetration_3d(&start_a, &start_b,
                config->penetration_direction_limit, &result.toi_penetration) ||
            result.toi_penetration.kind != BALL_CONVEX_PENETRATION_3D_OVERLAP ||
            !ball_convex_support_manifold_3d(&start_a, &start_b,
                &result.toi_penetration, &result.toi_manifold)) {
            set_fallback(&result,
                BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_MANIFOLD);
        } else {
            result.toi_manifold_valid = true;
            result.manifold_sample_fraction = 0.0;
        }
    } else if (result.cast.kind == BALL_COLLISION_CONVEX_CAST_3D_HIT) {
        if (!probe_toi_manifold(
                &result, &motion_a, &motion_b, config)) return false;
    } else {
        set_fallback(&result,
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_CAST_QUERY);
    }
    *out_result = result;
    return ball_rigid3d_convex_ccd_shadow_result_validate(out_result);
}
