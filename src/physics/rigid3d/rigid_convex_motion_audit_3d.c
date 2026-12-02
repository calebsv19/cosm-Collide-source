#include "physics/rigid3d/rigid_convex_motion_audit_3d.h"

#include "physics/collision3d/collision_convex_motion_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    MOTION_AUDIT_FIXTURE_COUNT = 6,
    MOTION_AUDIT_SAMPLES = 129
};

typedef struct MotionFixture {
    BallCollisionConvexMotion3D a;
    BallCollisionConvexMotion3D b;
    bool expect_swept;
    bool expect_endpoint_miss;
    bool expect_ccd;
    bool expect_sampled_contact;
    bool rotating;
} MotionFixture;

static BallCollisionQuat3D axis_angle_z(double radians) {
    return (BallCollisionQuat3D){cos(0.5 * radians), 0.0, 0.0,
        sin(0.5 * radians)};
}

static BallCollisionVec3 mix_vec(
    BallCollisionVec3 a, BallCollisionVec3 b, double t) {
    return ball_collision_vec3(a.x + (b.x - a.x) * t,
        a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t);
}

static bool mix_quat(BallCollisionQuat3D a, BallCollisionQuat3D b,
    double t, BallCollisionQuat3D* out) {
    double dot = a.w*b.w + a.x*b.x + a.y*b.y + a.z*b.z;
    if (dot < 0.0) {
        b = (BallCollisionQuat3D){-b.w, -b.x, -b.y, -b.z};
    }
    BallCollisionQuat3D q = {a.w + (b.w-a.w)*t, a.x + (b.x-a.x)*t,
        a.y + (b.y-a.y)*t, a.z + (b.z-a.z)*t};
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (out == NULL || !isfinite(length) || !(length > 1.0e-12)) return false;
    *out = (BallCollisionQuat3D){q.w/length, q.x/length, q.y/length, q.z/length};
    return true;
}

static bool shape_at(const BallCollisionConvexMotion3D* motion, double t,
    BallGjkShape3D* out) {
    if (motion == NULL || out == NULL) return false;
    *out = motion->start_shape;
    out->position_m = mix_vec(motion->start_shape.position_m,
        motion->end_shape.position_m, t);
    return mix_quat(motion->start_shape.orientation,
        motion->end_shape.orientation, t, &out->orientation) &&
        ball_gjk_shape_3d_validate(out);
}

static bool aabb_contains(const BallCollisionAabb3D* outer,
    const BallCollisionAabb3D* inner) {
    const double tolerance = 1.0e-10;
    return outer->min_m.x <= inner->min_m.x + tolerance &&
        outer->min_m.y <= inner->min_m.y + tolerance &&
        outer->min_m.z <= inner->min_m.z + tolerance &&
        outer->max_m.x + tolerance >= inner->max_m.x &&
        outer->max_m.y + tolerance >= inner->max_m.y &&
        outer->max_m.z + tolerance >= inner->max_m.z;
}

static MotionFixture fixture(BallGjkShape3D a_start, BallGjkShape3D a_end,
    BallGjkShape3D b_start, BallGjkShape3D b_end, bool swept,
    bool endpoint_miss, bool ccd, bool sampled_contact, bool rotating) {
    return (MotionFixture){{a_start, a_end}, {b_start, b_end}, swept,
        endpoint_miss, ccd, sampled_contact, rotating};
}

static bool build_fixtures(MotionFixture out[MOTION_AUDIT_FIXTURE_COUNT],
    BallCollisionConvexHull3D* wedge,
    BallCollisionConvexHull3D* beveled) {
    if (!ball_collision_convex_hull_3d_wedge_fixture(wedge) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(beveled)) return false;
    const BallCollisionQuat3D identity = ball_collision_quat3d_identity();
    out[0] = fixture(
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-2.2,0,0),0.2),
        ball_gjk_shape_3d_sphere(ball_collision_vec3(2.2,0,0),0.2),
        ball_gjk_shape_3d_box(ball_collision_vec3(0,0,0),identity,
            ball_collision_vec3(0.1,0.8,0.8)),
        ball_gjk_shape_3d_box(ball_collision_vec3(0,0,0),identity,
            ball_collision_vec3(0.1,0.8,0.8)), true,true,true,true,false);
    out[1] = fixture(
        ball_gjk_shape_3d_box(ball_collision_vec3(-2.2,0,0),identity,
            ball_collision_vec3(0.2,0.2,0.2)),
        ball_gjk_shape_3d_box(ball_collision_vec3(2.2,0,0),identity,
            ball_collision_vec3(0.2,0.2,0.2)),
        ball_gjk_shape_3d_hull(wedge,ball_collision_vec3(0,0,0),identity),
        ball_gjk_shape_3d_hull(wedge,ball_collision_vec3(0,0,0),identity),
        true,true,true,true,false);
    out[2] = fixture(
        ball_gjk_shape_3d_hull(wedge,ball_collision_vec3(-2.4,0,0),identity),
        ball_gjk_shape_3d_hull(wedge,ball_collision_vec3(2.4,0,0),identity),
        ball_gjk_shape_3d_hull(beveled,ball_collision_vec3(0,0,0),identity),
        ball_gjk_shape_3d_hull(beveled,ball_collision_vec3(0,0,0),identity),
        true,true,true,true,false);
    out[3] = fixture(
        ball_gjk_shape_3d_box(ball_collision_vec3(0,0,0),
            axis_angle_z(-1.5707963267948966),ball_collision_vec3(1.2,0.1,0.1)),
        ball_gjk_shape_3d_box(ball_collision_vec3(0,0,0),
            axis_angle_z(1.5707963267948966),ball_collision_vec3(1.2,0.1,0.1)),
        ball_gjk_shape_3d_sphere(ball_collision_vec3(1.05,0,0),0.1),
        ball_gjk_shape_3d_sphere(ball_collision_vec3(1.05,0,0),0.1),
        true,true,true,true,true);
    out[4] = fixture(
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-2.0,0,0),0.2),
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-0.1,0,0),0.2),
        ball_gjk_shape_3d_box(ball_collision_vec3(0,0,0),identity,
            ball_collision_vec3(0.3,0.3,0.3)),
        ball_gjk_shape_3d_box(ball_collision_vec3(0,0,0),identity,
            ball_collision_vec3(0.3,0.3,0.3)), true,false,true,true,false);
    out[5] = fixture(
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-3.0,0,0),0.2),
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-2.9,0,0),0.2),
        ball_gjk_shape_3d_box(ball_collision_vec3(0,0,0),identity,
            ball_collision_vec3(0.3,0.3,0.3)),
        ball_gjk_shape_3d_box(ball_collision_vec3(0,0,0),identity,
            ball_collision_vec3(0.3,0.3,0.3)), false,false,false,false,false);
    return true;
}

static void fail(BallRigid3DConvexMotionAuditSummary* summary,
    BallRigid3DConvexMotionAuditFailureStage stage, int fixture_index,
    int frame) {
    ++summary->failures;
    if (summary->first_failure_stage ==
            BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_NONE) {
        summary->first_failure_stage = stage;
        summary->first_failure_fixture = fixture_index;
        summary->first_failure_frame = frame;
    }
}

static bool run_invalid_injections(BallRigid3DConvexMotionAuditSummary* summary,
    const MotionFixture* fixture_value) {
    BallCollisionConvexMotionConfig3D config =
        ball_collision_convex_motion_3d_default_config();
    BallCollisionConvexMotionPairResult3D result;
    memset(&result, 0x5a, sizeof(result));
    ++summary->invalid_injections;
    if (!ball_collision_convex_motion_pair_3d_classify(
            NULL, &fixture_value->b, &config, &result) &&
        result.failure_kind ==
            BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_ARGUMENT &&
        ball_collision_convex_motion_pair_3d_result_validate(&result))
        ++summary->atomic_diagnostics;
    config.maximum_relative_motion_fraction = 0.0;
    memset(&result, 0x5a, sizeof(result));
    ++summary->invalid_injections;
    if (!ball_collision_convex_motion_pair_3d_classify(
            &fixture_value->a, &fixture_value->b, &config, &result) &&
        result.failure_kind ==
            BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_CONFIG &&
        ball_collision_convex_motion_pair_3d_result_validate(&result))
        ++summary->atomic_diagnostics;
    BallCollisionConvexMotion3D changed = fixture_value->a;
    changed.end_shape.data.sphere_radius_m *= 2.0;
    config = ball_collision_convex_motion_3d_default_config();
    memset(&result, 0x5a, sizeof(result));
    ++summary->invalid_injections;
    if (!ball_collision_convex_motion_pair_3d_classify(
            &changed, &fixture_value->b, &config, &result) &&
        result.failure_kind ==
            BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_MOTION &&
        ball_collision_convex_motion_pair_3d_result_validate(&result))
        ++summary->atomic_diagnostics;
    changed = fixture_value->a;
    changed.end_shape.orientation = (BallCollisionQuat3D){0};
    memset(&result, 0x5a, sizeof(result));
    ++summary->invalid_injections;
    if (!ball_collision_convex_motion_pair_3d_classify(
            &changed, &fixture_value->b, &config, &result) &&
        result.failure_kind ==
            BALL_COLLISION_CONVEX_MOTION_FAILURE_3D_INVALID_MOTION &&
        ball_collision_convex_motion_pair_3d_result_validate(&result))
        ++summary->atomic_diagnostics;
    return summary->atomic_diagnostics == summary->invalid_injections;
}

const char* ball_rigid3d_convex_motion_audit_failure_stage_name(
    BallRigid3DConvexMotionAuditFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_CLASSIFY: return "classify";
        case BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_ENVELOPE_CONTAINMENT:
            return "envelope_containment";
        case BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_EXPECTATION:
            return "expectation";
        case BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_ATOMIC_DIAGNOSTIC:
            return "atomic_diagnostic";
    }
    return "unknown";
}

bool ball_rigid3d_convex_motion_audit_run(const char* profile_name,
    BallRigid3DConvexMotionAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    BallRigid3DConvexMotionAuditSummary summary = {
        .profile_name = profile_name,
        .sampled_frames_per_fixture = MOTION_AUDIT_SAMPLES,
        .first_failure_fixture = -1,
        .first_failure_frame = -1,
    };
    if (profile_name == NULL ||
        strcmp(profile_name, "convex_motion_envelope_v1") != 0) {
        fail(&summary, BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_PROFILE, -1, -1);
        *out_summary = summary;
        return true;
    }
    MotionFixture fixtures[MOTION_AUDIT_FIXTURE_COUNT];
    BallCollisionConvexHull3D wedge, beveled;
    if (!build_fixtures(fixtures, &wedge, &beveled)) {
        fail(&summary, BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_FIXTURE, -1, -1);
        *out_summary = summary;
        return true;
    }
    summary.fixture_count = MOTION_AUDIT_FIXTURE_COUNT;
    const BallCollisionConvexMotionConfig3D config =
        ball_collision_convex_motion_3d_default_config();
    for (int index = 0; index < MOTION_AUDIT_FIXTURE_COUNT; ++index) {
        const MotionFixture* current = &fixtures[index];
        BallCollisionConvexMotionPairResult3D result;
        if (!ball_collision_convex_motion_pair_3d_classify(
                &current->a, &current->b, &config, &result)) {
            fail(&summary, BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_CLASSIFY,
                index, -1);
            continue;
        }
        if (result.swept_aabb_overlap) ++summary.swept_candidates;
        if (result.endpoint_miss_risk) ++summary.endpoint_miss_risks;
        if (result.ccd_required) ++summary.ccd_required_cases;
        if (result.start_intersection != BALL_GJK_INTERSECTION_3D_SEPARATED ||
            result.end_intersection != BALL_GJK_INTERSECTION_3D_SEPARATED)
            ++summary.endpoint_contact_cases;
        if (!result.ccd_required) ++summary.discrete_safe_cases;
        if (current->a.start_shape.kind == BALL_GJK_SHAPE_3D_SPHERE)
            ++summary.sphere_motion_cases;
        else if (current->a.start_shape.kind == BALL_GJK_SHAPE_3D_BOX)
            ++summary.box_motion_cases;
        else if (current->a.start_shape.kind == BALL_GJK_SHAPE_3D_HULL)
            ++summary.hull_motion_cases;
        if (current->rotating) ++summary.rotating_motion_cases;
        if (result.relative_motion_fraction > summary.maximum_relative_motion_fraction)
            summary.maximum_relative_motion_fraction = result.relative_motion_fraction;
        const double angular = fmax(result.envelope_a.angular_travel_rad,
            result.envelope_b.angular_travel_rad);
        if (angular > summary.maximum_angular_travel_rad)
            summary.maximum_angular_travel_rad = angular;
        bool sampled_contact = false;
        for (int frame = 0; frame < MOTION_AUDIT_SAMPLES; ++frame) {
            const double t = (double)frame / (double)(MOTION_AUDIT_SAMPLES - 1);
            BallGjkShape3D a, b;
            BallCollisionAabb3D aabb_a, aabb_b;
            BallGjkResult3D sampled;
            if (!shape_at(&current->a, t, &a) || !shape_at(&current->b, t, &b) ||
                !ball_collision_convex_broadphase_3d_shape_aabb(&a, 0.0, &aabb_a) ||
                !ball_collision_convex_broadphase_3d_shape_aabb(&b, 0.0, &aabb_b) ||
                !aabb_contains(&result.envelope_a.bounds, &aabb_a) ||
                !aabb_contains(&result.envelope_b.bounds, &aabb_b)) {
                fail(&summary,
                    BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_ENVELOPE_CONTAINMENT,
                    index, frame);
                break;
            }
            summary.envelope_containment_checks += 2;
            if (!ball_gjk_intersect_3d(&a, &b,
                    BALL_GJK_3D_DEFAULT_ITERATION_LIMIT, &sampled)) {
                fail(&summary, BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_CLASSIFY,
                    index, frame);
                break;
            }
            ++summary.sampled_queries;
            if (sampled.kind == BALL_GJK_INTERSECTION_3D_TOUCHING ||
                sampled.kind == BALL_GJK_INTERSECTION_3D_OVERLAP)
                sampled_contact = true;
        }
        if (sampled_contact) ++summary.sampled_transient_contacts;
        if (result.swept_aabb_overlap != current->expect_swept ||
            result.endpoint_miss_risk != current->expect_endpoint_miss ||
            result.ccd_required != current->expect_ccd ||
            sampled_contact != current->expect_sampled_contact)
            fail(&summary, BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_EXPECTATION,
                index, -1);
    }
    if (!run_invalid_injections(&summary, &fixtures[0]))
        fail(&summary,
            BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_ATOMIC_DIAGNOSTIC, -1, -1);
    *out_summary = summary;
    return true;
}

bool ball_rigid3d_convex_motion_audit_summary_validate(
    const BallRigid3DConvexMotionAuditSummary* summary) {
    return summary != NULL && summary->profile_name != NULL &&
        strcmp(summary->profile_name, "convex_motion_envelope_v1") == 0 &&
        summary->fixture_count == MOTION_AUDIT_FIXTURE_COUNT &&
        summary->sampled_frames_per_fixture == MOTION_AUDIT_SAMPLES &&
        summary->sampled_queries == MOTION_AUDIT_FIXTURE_COUNT * MOTION_AUDIT_SAMPLES &&
        summary->envelope_containment_checks ==
            2 * MOTION_AUDIT_FIXTURE_COUNT * MOTION_AUDIT_SAMPLES &&
        summary->swept_candidates == 5 && summary->endpoint_miss_risks == 4 &&
        summary->sampled_transient_contacts == 5 &&
        summary->ccd_required_cases == 5 && summary->endpoint_contact_cases == 1 &&
        summary->discrete_safe_cases == 1 && summary->sphere_motion_cases == 3 &&
        summary->box_motion_cases == 2 && summary->hull_motion_cases == 1 &&
        summary->rotating_motion_cases == 1 && summary->invalid_injections == 4 &&
        summary->atomic_diagnostics == 4 &&
        isfinite(summary->maximum_relative_motion_fraction) &&
        summary->maximum_relative_motion_fraction > 1.0 &&
        isfinite(summary->maximum_angular_travel_rad) &&
        summary->maximum_angular_travel_rad > 3.0 &&
        summary->failures == 0 && summary->first_failure_stage ==
            BALL_RIGID3D_CONVEX_MOTION_AUDIT_FAILURE_NONE &&
        summary->first_failure_fixture == -1 && summary->first_failure_frame == -1;
}

bool ball_rigid3d_convex_motion_audit_summary_write(
    const BallRigid3DConvexMotionAuditSummary* summary,
    char* buffer, size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_motion_audit profile=%s fixtures=%d samples_per_fixture=%d sampled_queries=%d containment_checks=%d swept_candidates=%d endpoint_miss_risks=%d sampled_transient_contacts=%d ccd_required=%d endpoint_contacts=%d discrete_safe=%d sphere=%d box=%d hull=%d rotating=%d invalid_injections=%d atomic_diagnostics=%d max_motion_fraction=%.12g max_angular_travel=%.12grad failures=%d first_stage=%s first_fixture=%d first_frame=%d\n",
        summary->profile_name != NULL ? summary->profile_name : "none",
        summary->fixture_count, summary->sampled_frames_per_fixture,
        summary->sampled_queries, summary->envelope_containment_checks,
        summary->swept_candidates, summary->endpoint_miss_risks,
        summary->sampled_transient_contacts, summary->ccd_required_cases,
        summary->endpoint_contact_cases, summary->discrete_safe_cases,
        summary->sphere_motion_cases, summary->box_motion_cases,
        summary->hull_motion_cases, summary->rotating_motion_cases,
        summary->invalid_injections, summary->atomic_diagnostics,
        summary->maximum_relative_motion_fraction,
        summary->maximum_angular_travel_rad, summary->failures,
        ball_rigid3d_convex_motion_audit_failure_stage_name(
            summary->first_failure_stage), summary->first_failure_fixture,
        summary->first_failure_frame);
    return written >= 0 && (size_t)written < buffer_size;
}
