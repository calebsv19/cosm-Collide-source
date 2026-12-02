#include "physics/rigid3d/rigid_convex_ccd_reentry_3d.h"

#include "physics/collision3d/collision_convex_motion_sample_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <string.h>

static bool build_motion(
    const BallRigid3DConvexCcdBodyFrame* frame,
    BallCollisionConvexMotion3D* out) {
    return out != NULL &&
        ball_rigid3d_body_gjk_shape(
            &frame->start_body, frame->hull, &out->start_shape) &&
        ball_rigid3d_body_gjk_shape(
            &frame->end_body, frame->hull, &out->end_shape) &&
        ball_collision_convex_motion_3d_validate(out);
}

static BallCollisionVec3 lerp_vec(
    BallCollisionVec3 a, BallCollisionVec3 b, double fraction) {
    return ball_collision_geometry_vec3_add(a,
        ball_collision_geometry_vec3_scale(
            ball_collision_geometry_vec3_sub(b, a), fraction));
}

static bool sampled_frame(
    const BallRigid3DConvexCcdBodyFrame* source,
    const BallCollisionConvexMotion3D* motion,
    double fraction,
    BallRigid3DConvexCcdBodyFrame* out) {
    if (source->start_body.is_static) {
        *out = *source;
        return ball_rigid3d_convex_ccd_body_frame_validate(out);
    }
    BallGjkShape3D sampled_shape;
    if (!ball_collision_convex_motion_3d_sample_shape(
            motion, fraction, &sampled_shape)) return false;
    BallRigidBody3D start = source->start_body;
    start.position_m = lerp_vec(source->start_body.position_m,
        source->end_body.position_m, fraction);
    start.orientation = sampled_shape.orientation;
    return ball_rigid3d_convex_ccd_body_frame_init(
        &start, &source->end_body, source->hull, out);
}

static bool distance_is_separated(
    const BallGjkDistanceResult3D* distance,
    double clearance_m) {
    return distance->kind == BALL_GJK_DISTANCE_3D_SEPARATED &&
        distance->distance_m > clearance_m;
}

static bool fail_result(
    BallRigid3DConvexCcdReentryResult* out,
    BallRigid3DConvexCcdReentryFailure failure,
    int body_a_id,
    int body_b_id,
    int samples) {
    memset(out, 0, sizeof(*out));
    out->kind = BALL_RIGID3D_CONVEX_CCD_REENTRY_INVALID;
    out->failure_kind = failure;
    out->body_a_id = body_a_id;
    out->body_b_id = body_b_id;
    out->separation_samples = samples;
    out->separation_fraction = 1.0;
    out->contact_fraction = 1.0;
    return false;
}

const char* ball_rigid3d_convex_ccd_reentry_kind_name(
    BallRigid3DConvexCcdReentryKind kind) {
    switch (kind) {
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_INVALID: return "invalid";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_NO_SEPARATION: return "no_separation";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_NO_CONTACT: return "no_contact";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_CONTACT: return "contact";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_FALLBACK: return "fallback";
    }
    return "unknown";
}

const char* ball_rigid3d_convex_ccd_reentry_failure_name(
    BallRigid3DConvexCcdReentryFailure failure) {
    switch (failure) {
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_INVALID_ARGUMENT: return "invalid_argument";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_INVALID_BODY_FRAME: return "invalid_body_frame";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_INVALID_CONFIG: return "invalid_config";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_MOTION_BUILD: return "motion_build";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_MOTION_SAMPLE: return "motion_sample";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_DISTANCE_QUERY: return "distance_query";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_DISTANCE_ITERATION_LIMIT: return "distance_iteration_limit";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_SLICED_FRAME: return "sliced_frame";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_SHADOW_QUERY: return "shadow_query";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_SAMPLED_RECOVERY: return "sampled_recovery";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_UNEXPECTED_SHADOW_KIND: return "unexpected_shadow_kind";
        case BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_RESULT_VALIDATION: return "result_validation";
    }
    return "unknown";
}

bool ball_rigid3d_convex_ccd_reentry_result_validate(
    const BallRigid3DConvexCcdReentryResult* result) {
    if (result == NULL || result->failure_kind <
            BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_NONE ||
        result->failure_kind >
            BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_RESULT_VALIDATION ||
        result->body_a_id < -1 || result->body_b_id < -1 ||
        result->separation_samples < 0 ||
        result->separation_samples >
            BALL_RIGID3D_CONVEX_CCD_REENTRY_MAX_SAMPLES ||
        result->sampled_contact_queries < 0 ||
        result->sampled_contact_queries >
            BALL_RIGID3D_CONVEX_CCD_REENTRY_MAX_SAMPLES ||
        !isfinite(result->separation_fraction) ||
        result->separation_fraction < 0.0 ||
        result->separation_fraction > 1.0 ||
        !isfinite(result->contact_fraction) ||
        result->contact_fraction < 0.0 || result->contact_fraction > 1.0)
        return false;
    if (result->failure_kind !=
            BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_NONE)
        return result->kind == BALL_RIGID3D_CONVEX_CCD_REENTRY_INVALID;
    if (
        result->kind <= BALL_RIGID3D_CONVEX_CCD_REENTRY_INVALID ||
        result->kind > BALL_RIGID3D_CONVEX_CCD_REENTRY_FALLBACK ||
        result->body_a_id < 0 || result->body_b_id < 0 ||
        result->body_a_id == result->body_b_id ||
        result->separation_samples < 1 ||
        result->separation_samples >
            BALL_RIGID3D_CONVEX_CCD_REENTRY_MAX_SAMPLES)
        return false;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_REENTRY_NO_SEPARATION)
        return result->separation_fraction == 1.0 &&
            result->contact_fraction == 1.0 &&
            !result->sampled_contact_recovery_used &&
            !result->manifold_valid;
    if (!ball_rigid3d_convex_ccd_shadow_result_validate(&result->shadow))
        return false;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_REENTRY_CONTACT)
        return result->manifold_valid &&
            ball_convex_manifold_3d_validate(&result->manifold) &&
            result->contact_fraction >= result->separation_fraction &&
            (result->sampled_contact_recovery_used
                ? result->shadow.kind ==
                    BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK &&
                    result->sampled_contact_queries > 0
                : result->shadow.kind ==
                    BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT &&
                    result->shadow.toi_manifold_valid &&
                    result->sampled_contact_queries == 0);
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_REENTRY_FALLBACK)
        return result->shadow.kind ==
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK;
    return result->kind == BALL_RIGID3D_CONVEX_CCD_REENTRY_NO_CONTACT &&
        !result->sampled_contact_recovery_used && !result->manifold_valid &&
        (result->shadow.kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_NO_HIT ||
         result->shadow.kind == BALL_RIGID3D_CONVEX_CCD_SHADOW_DISCRETE_ONLY);
}

static int recover_sampled_contact(
    const BallCollisionConvexMotion3D* motion_a,
    const BallCollisionConvexMotion3D* motion_b,
    const BallRigid3DConvexCcdShadowConfig* config,
    BallRigid3DConvexCcdReentryResult* result) {
    const double start = result->separation_fraction;
    const double conservative_contact_distance_m =
        config->cast.target_tolerance_m +
        result->shadow.cast.point_motion_bound_m /
            BALL_RIGID3D_CONVEX_CCD_REENTRY_MAX_SAMPLES;
    for (int sample = 1;
            sample <= BALL_RIGID3D_CONVEX_CCD_REENTRY_MAX_SAMPLES; ++sample) {
        const double fraction = start + (1.0-start) *
            (double)sample / BALL_RIGID3D_CONVEX_CCD_REENTRY_MAX_SAMPLES;
        BallGjkShape3D shape_a, shape_b;
        BallGjkDistanceResult3D distance;
        BallConvexPenetrationResult3D penetration;
        ++result->sampled_contact_queries;
        if (!ball_collision_convex_motion_3d_sample_shape(
                motion_a, fraction, &shape_a) ||
            !ball_collision_convex_motion_3d_sample_shape(
                motion_b, fraction, &shape_b) ||
            !ball_gjk_distance_3d(&shape_a, &shape_b,
                &config->cast.distance_config, &distance) ||
            !ball_gjk_distance_result_3d_validate(&distance) ||
            distance.kind == BALL_GJK_DISTANCE_3D_ITERATION_LIMIT)
            return -1;
        if (distance.kind != BALL_GJK_DISTANCE_3D_OVERLAP) {
            if (distance.distance_m > conservative_contact_distance_m)
                continue;
            const BallCollisionVec3 point = lerp_vec(
                distance.closest_point_a_m, distance.closest_point_b_m, 0.5);
            result->manifold = (BallConvexSupportManifold3D){
                .point_count = 1,
                .normal_from_a_to_b = distance.normal_from_a_to_b,
                .feature_kind = BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK,
                .reference_face_index = -1,
                .incident_face_index = -1,
                .points = {{point, 0.0, 1u}},
                .points_m = {point}
            };
        } else if (!ball_convex_penetration_3d(&shape_a, &shape_b,
                config->penetration_direction_limit, &penetration) ||
            !ball_convex_penetration_result_3d_validate(&penetration) ||
            penetration.kind == BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT)
            return -1;
        else if (penetration.kind != BALL_CONVEX_PENETRATION_3D_OVERLAP ||
            !ball_convex_support_manifold_3d(
                &shape_a, &shape_b, &penetration, &result->manifold))
            return -1;
        result->kind = BALL_RIGID3D_CONVEX_CCD_REENTRY_CONTACT;
        result->contact_fraction = fraction;
        result->sampled_contact_recovery_used = true;
        result->manifold_valid = true;
        return 1;
    }
    return 0;
}

bool ball_rigid3d_convex_ccd_reentry_query(
    const BallRigid3DConvexCcdBodyFrame* body_a,
    const BallRigid3DConvexCcdBodyFrame* body_b,
    const BallRigid3DConvexCcdShadowConfig* shadow_config,
    BallRigid3DConvexCcdReentryResult* out) {
    if (out == NULL) return false;
    if (body_a == NULL || body_b == NULL)
        return fail_result(out,
            BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_INVALID_ARGUMENT,
            -1, -1, 0);
    const int body_a_id = body_a->start_body.id;
    const int body_b_id = body_b->start_body.id;
    if (!ball_rigid3d_convex_ccd_body_frame_validate(body_a) ||
        !ball_rigid3d_convex_ccd_body_frame_validate(body_b))
        return fail_result(out,
            BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_INVALID_BODY_FRAME,
            body_a_id, body_b_id, 0);
    if (!ball_rigid3d_convex_ccd_shadow_config_validate(shadow_config))
        return fail_result(out,
            BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_INVALID_CONFIG,
            body_a_id, body_b_id, 0);
    BallCollisionConvexMotion3D motion_a, motion_b;
    if (!build_motion(body_a, &motion_a) || !build_motion(body_b, &motion_b))
        return fail_result(out,
            BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_MOTION_BUILD,
            body_a_id, body_b_id, 0);
    BallRigid3DConvexCcdReentryResult result = {
        .body_a_id = body_a_id,
        .body_b_id = body_b_id,
        .separation_fraction = 1.0,
        .contact_fraction = 1.0
    };
    const double clearance_m = 4.0 *
        shadow_config->cast.target_tolerance_m;
    BallRigid3DConvexCcdBodyFrame sliced_a, sliced_b;
    bool found_separation = false;
    for (int sample = 1;
            sample <= BALL_RIGID3D_CONVEX_CCD_REENTRY_MAX_SAMPLES; ++sample) {
        const double fraction = (double)sample /
            BALL_RIGID3D_CONVEX_CCD_REENTRY_MAX_SAMPLES;
        BallGjkShape3D shape_a, shape_b;
        BallGjkDistanceResult3D distance;
        ++result.separation_samples;
        if (!ball_collision_convex_motion_3d_sample_shape(
                &motion_a, fraction, &shape_a) ||
            !ball_collision_convex_motion_3d_sample_shape(
                &motion_b, fraction, &shape_b))
            return fail_result(out,
                BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_MOTION_SAMPLE,
                body_a_id, body_b_id, result.separation_samples);
        if (!ball_gjk_distance_3d(&shape_a, &shape_b,
                &shadow_config->cast.distance_config, &distance) ||
            !ball_gjk_distance_result_3d_validate(&distance))
            return fail_result(out,
                BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_DISTANCE_QUERY,
                body_a_id, body_b_id, result.separation_samples);
        if (distance.kind == BALL_GJK_DISTANCE_3D_ITERATION_LIMIT)
            return fail_result(out,
                BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_DISTANCE_ITERATION_LIMIT,
                body_a_id, body_b_id, result.separation_samples);
        if (!distance_is_separated(&distance, clearance_m)) continue;
        if (!sampled_frame(body_a, &motion_a, fraction, &sliced_a) ||
            !sampled_frame(body_b, &motion_b, fraction, &sliced_b))
            return fail_result(out,
                BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_SLICED_FRAME,
                body_a_id, body_b_id, result.separation_samples);
        result.separation_fraction = fraction;
        found_separation = true;
        if (!ball_rigid3d_convex_ccd_shadow_pair(
                &sliced_a, &sliced_b, shadow_config, &result.shadow))
            return fail_result(out,
                BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_SHADOW_QUERY,
                body_a_id, body_b_id, result.separation_samples);
        if (result.shadow.kind ==
                BALL_RIGID3D_CONVEX_CCD_SHADOW_INITIAL_CONTACT)
            continue;
        if (result.shadow.kind ==
                BALL_RIGID3D_CONVEX_CCD_SHADOW_TOI_CONTACT) {
            result.kind = BALL_RIGID3D_CONVEX_CCD_REENTRY_CONTACT;
            result.contact_fraction = result.separation_fraction +
                (1.0-result.separation_fraction) *
                result.shadow.manifold_sample_fraction;
            result.manifold = result.shadow.toi_manifold;
            result.manifold_valid = true;
        } else if (result.shadow.kind ==
                BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK) {
            result.kind = BALL_RIGID3D_CONVEX_CCD_REENTRY_FALLBACK;
            const int recovery = recover_sampled_contact(
                &motion_a, &motion_b, shadow_config, &result);
            if (recovery < 0)
                return fail_result(out,
                    BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_SAMPLED_RECOVERY,
                    body_a_id, body_b_id, result.separation_samples);
        } else {
            result.kind = BALL_RIGID3D_CONVEX_CCD_REENTRY_NO_CONTACT;
        }
        *out = result;
        if (ball_rigid3d_convex_ccd_reentry_result_validate(out)) return true;
        return fail_result(out,
            BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_RESULT_VALIDATION,
            body_a_id, body_b_id, result.separation_samples);
    }
    if (!found_separation) {
        result.kind = BALL_RIGID3D_CONVEX_CCD_REENTRY_NO_SEPARATION;
        *out = result;
        return ball_rigid3d_convex_ccd_reentry_result_validate(out);
    }
    return fail_result(out,
        BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_UNEXPECTED_SHADOW_KIND,
        body_a_id, body_b_id, result.separation_samples);
}
