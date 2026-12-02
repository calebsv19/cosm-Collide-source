#include "physics/rigid3d/rigid_convex_cast_audit_3d.h"

#include "physics/collision3d/collision_convex_cast_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum { CAST_AUDIT_FIXTURE_COUNT = 11 };

typedef struct CastFixture3D {
    BallCollisionConvexMotion3D a;
    BallCollisionConvexMotion3D b;
    BallCollisionConvexCastKind3D expected_kind;
    double expected_toi;
    double toi_tolerance;
} CastFixture3D;

static BallCollisionVec3 subtract(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static double dot(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_dot(a, b);
}

static BallCollisionConvexMotion3D motion(BallGjkShape3D start,
    BallGjkShape3D end) {
    return (BallCollisionConvexMotion3D){start, end};
}

static BallGjkShape3D translated_shape(BallGjkShape3D shape,
    BallCollisionVec3 offset) {
    shape.position_m.x += offset.x;
    shape.position_m.y += offset.y;
    shape.position_m.z += offset.z;
    return shape;
}

static BallCollisionConvexMotion3D translated_motion(
    BallCollisionConvexMotion3D value, BallCollisionVec3 offset) {
    value.start_shape = translated_shape(value.start_shape, offset);
    value.end_shape = translated_shape(value.end_shape, offset);
    return value;
}

static CastFixture3D fixture(BallCollisionConvexMotion3D a,
    BallCollisionConvexMotion3D b, BallCollisionConvexCastKind3D kind,
    double toi) {
    return (CastFixture3D){a, b, kind, toi, 2.0e-6};
}

static bool build_fixtures(CastFixture3D out[CAST_AUDIT_FIXTURE_COUNT],
    BallCollisionConvexHull3D* wedge,
    BallCollisionConvexHull3D* beveled) {
    if (out == NULL ||
        !ball_collision_convex_hull_3d_wedge_fixture(wedge) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(beveled))
        return false;
    const BallCollisionQuat3D q = ball_collision_quat3d_identity();
    const BallGjkShape3D thin_box = ball_gjk_shape_3d_box(
        ball_collision_vec3(0,0,0), q, ball_collision_vec3(0.1,0.8,0.8));
    const BallGjkShape3D unit_box = ball_gjk_shape_3d_box(
        ball_collision_vec3(0,0,0), q, ball_collision_vec3(0.3,0.3,0.3));
    const BallGjkShape3D static_wedge = ball_gjk_shape_3d_hull(
        wedge, ball_collision_vec3(0,0,0), q);
    const BallGjkShape3D static_beveled = ball_gjk_shape_3d_hull(
        beveled, ball_collision_vec3(0,0,0), q);
    out[0] = fixture(motion(
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-2.2,0,0),0.2),
        ball_gjk_shape_3d_sphere(ball_collision_vec3(2.2,0,0),0.2)),
        motion(thin_box, thin_box), BALL_COLLISION_CONVEX_CAST_3D_HIT,
        1.9 / 4.4);
    out[1] = fixture(motion(
        ball_gjk_shape_3d_box(ball_collision_vec3(-2.2,-0.4,0),q,
            ball_collision_vec3(0.2,0.2,0.2)),
        ball_gjk_shape_3d_box(ball_collision_vec3(2.2,-0.4,0),q,
            ball_collision_vec3(0.2,0.2,0.2))),
        motion(static_wedge, static_wedge), BALL_COLLISION_CONVEX_CAST_3D_HIT,
        1.4 / 4.4);
    out[2] = fixture(motion(
        ball_gjk_shape_3d_hull(wedge,ball_collision_vec3(-2.4,0,0),q),
        ball_gjk_shape_3d_hull(wedge,ball_collision_vec3(2.4,0,0),q)),
        motion(static_beveled, static_beveled),
        BALL_COLLISION_CONVEX_CAST_3D_HIT, 0.25);
    out[3] = fixture(motion(
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-2,0,0),0.25),
        ball_gjk_shape_3d_sphere(ball_collision_vec3(2,0,0),0.25)),
        motion(
        ball_gjk_shape_3d_sphere(ball_collision_vec3(1,0,0),0.25),
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-1,0,0),0.25)),
        BALL_COLLISION_CONVEX_CAST_3D_HIT, 2.5 / 6.0);
    out[4] = fixture(motion(
        ball_gjk_shape_3d_box(ball_collision_vec3(-3,0,0),q,
            ball_collision_vec3(0.4,0.4,0.4)),
        ball_gjk_shape_3d_box(ball_collision_vec3(1,0,0),q,
            ball_collision_vec3(0.4,0.4,0.4))),
        motion(
        ball_gjk_shape_3d_box(ball_collision_vec3(1.5,0,0),q,
            ball_collision_vec3(0.5,0.5,0.5)),
        ball_gjk_shape_3d_box(ball_collision_vec3(1.5,0,0),q,
            ball_collision_vec3(0.5,0.5,0.5))),
        BALL_COLLISION_CONVEX_CAST_3D_HIT, 0.9);
    out[5] = fixture(motion(
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-2,1,0),0.2),
        ball_gjk_shape_3d_sphere(ball_collision_vec3(2,1,0),0.2)),
        motion(unit_box, unit_box), BALL_COLLISION_CONVEX_CAST_3D_NO_HIT, 1.0);
    out[6] = fixture(motion(
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-1,0,0),0.2),
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-2,0,0),0.2)),
        motion(unit_box, unit_box), BALL_COLLISION_CONVEX_CAST_3D_NO_HIT, 1.0);
    out[7] = fixture(motion(
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-0.5,0,0),0.2),
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-1.0,0,0),0.2)),
        motion(unit_box, unit_box),
        BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING, 0.0);
    out[8] = fixture(motion(
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-0.4,0,0),0.2),
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-1.0,0,0),0.2)),
        motion(unit_box, unit_box),
        BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP, 0.0);
    out[9] = fixture(motion(
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-2,0.5,0),0.2),
        ball_gjk_shape_3d_sphere(ball_collision_vec3(2,0.5,0),0.2)),
        motion(unit_box, unit_box), BALL_COLLISION_CONVEX_CAST_3D_HIT, 0.425);
    out[9].toi_tolerance = 6.0e-5;
    const BallCollisionVec3 large = {1000000.0,-2000000.0,3000000.0};
    out[10] = fixture(translated_motion(out[0].a, large),
        translated_motion(out[0].b, large),
        BALL_COLLISION_CONVEX_CAST_3D_HIT, 1.9 / 4.4);
    return true;
}

static void fail(BallRigid3DConvexCastAuditSummary* summary,
    BallRigid3DConvexCastAuditFailureStage stage, int fixture_index) {
    ++summary->failures;
    if (summary->first_failure_stage ==
            BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_NONE) {
        summary->first_failure_stage = stage;
        summary->first_failure_fixture = fixture_index;
    }
}

static void count_result(BallRigid3DConvexCastAuditSummary* summary,
    const BallCollisionConvexCastResult3D* result) {
    ++summary->cast_queries;
    if (result->kind == BALL_COLLISION_CONVEX_CAST_3D_HIT)
        ++summary->hit_results;
    else if (result->kind == BALL_COLLISION_CONVEX_CAST_3D_NO_HIT)
        ++summary->no_hit_results;
    else if (result->kind == BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING)
        ++summary->initial_touching_results;
    else if (result->kind == BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP)
        ++summary->initial_overlap_results;
    summary->total_distance_queries += result->distance_queries;
    summary->total_distance_iterations += result->total_distance_iterations;
    if (result->cast_iterations > summary->maximum_cast_iterations)
        summary->maximum_cast_iterations = result->cast_iterations;
    if (result->refinement_iterations > summary->maximum_refinement_iterations)
        summary->maximum_refinement_iterations = result->refinement_iterations;
    if (result->witness_distance_m > summary->maximum_witness_distance_m)
        summary->maximum_witness_distance_m = result->witness_distance_m;
}

static bool check_oracle(BallRigid3DConvexCastAuditSummary* summary,
    const CastFixture3D* fixture_value,
    const BallCollisionConvexCastResult3D* result) {
    ++summary->oracle_comparisons;
    const double error = fabs(result->toi_fraction - fixture_value->expected_toi);
    if (error > summary->maximum_toi_error) summary->maximum_toi_error = error;
    const bool not_late = result->kind != BALL_COLLISION_CONVEX_CAST_3D_HIT ||
        result->toi_fraction <= fixture_value->expected_toi + 2.0e-7;
    if (result->kind == fixture_value->expected_kind &&
        error <= fixture_value->toi_tolerance && not_late) {
        ++summary->oracle_matches;
        return true;
    }
    return false;
}

static bool run_invalid_injections(BallRigid3DConvexCastAuditSummary* summary,
    const CastFixture3D* fixture_value,
    const BallCollisionConvexCastConfig3D* base_config) {
    BallCollisionConvexCastResult3D result;
    memset(&result, 0x5a, sizeof(result));
    ++summary->invalid_injections;
    if (!ball_collision_convex_cast_3d(NULL, &fixture_value->b, base_config,
            &result) && ball_collision_convex_cast_3d_result_validate(&result) &&
        result.failure_kind ==
            BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_ARGUMENT)
        ++summary->atomic_diagnostics;
    BallCollisionConvexCastConfig3D invalid_config = *base_config;
    invalid_config.target_tolerance_m = 0.0;
    memset(&result, 0x5a, sizeof(result));
    ++summary->invalid_injections;
    if (!ball_collision_convex_cast_3d(&fixture_value->a, &fixture_value->b,
            &invalid_config, &result) &&
        ball_collision_convex_cast_3d_result_validate(&result) &&
        result.failure_kind == BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_CONFIG)
        ++summary->atomic_diagnostics;
    BallCollisionConvexMotion3D invalid_motion = fixture_value->a;
    invalid_motion.end_shape.data.sphere_radius_m *= 2.0;
    memset(&result, 0x5a, sizeof(result));
    ++summary->invalid_injections;
    if (!ball_collision_convex_cast_3d(&invalid_motion, &fixture_value->b,
            base_config, &result) &&
        ball_collision_convex_cast_3d_result_validate(&result) &&
        result.failure_kind == BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_MOTION)
        ++summary->atomic_diagnostics;
    BallCollisionConvexMotion3D rotating = fixture_value->a;
    rotating.end_shape.orientation = (BallCollisionQuat3D){NAN, 0.0, 0.0, 1.0};
    memset(&result, 0x5a, sizeof(result));
    ++summary->invalid_injections;
    if (!ball_collision_convex_cast_3d(&rotating, &fixture_value->b,
            base_config, &result) &&
        ball_collision_convex_cast_3d_result_validate(&result) &&
        result.failure_kind ==
            BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_MOTION)
        ++summary->atomic_diagnostics;
    return summary->invalid_injections == summary->atomic_diagnostics;
}

static bool force_iteration_limit(BallRigid3DConvexCastAuditSummary* summary,
    const BallCollisionConvexCastConfig3D* base_config) {
    BallCollisionConvexMotion3D a = motion(
        ball_gjk_shape_3d_sphere(ball_collision_vec3(-3,0.49,0),0.25),
        ball_gjk_shape_3d_sphere(ball_collision_vec3(3,0.49,0),0.25));
    BallGjkShape3D b_shape = ball_gjk_shape_3d_sphere(
        ball_collision_vec3(0,0,0),0.25);
    BallCollisionConvexMotion3D b = motion(b_shape, b_shape);
    BallCollisionConvexCastConfig3D config = *base_config;
    config.cast_iteration_limit = 1;
    BallCollisionConvexCastResult3D result;
    if (ball_collision_convex_cast_3d(&a, &b, &config, &result) &&
        ball_collision_convex_cast_3d_result_validate(&result) &&
        result.kind == BALL_COLLISION_CONVEX_CAST_3D_ITERATION_LIMIT &&
        result.failure_kind ==
            BALL_COLLISION_CONVEX_CAST_FAILURE_3D_ITERATION_LIMIT) {
        ++summary->forced_iteration_limits;
        return true;
    }
    return false;
}

static bool force_distance_iteration_limit(
    BallRigid3DConvexCastAuditSummary* summary,
    const BallCollisionConvexCastConfig3D* base_config,
    const CastFixture3D* fixture_value) {
    BallCollisionConvexCastConfig3D config = *base_config;
    config.distance_config.iteration_limit = 1;
    BallCollisionConvexCastResult3D result;
    if (!ball_collision_convex_cast_3d(&fixture_value->a, &fixture_value->b,
            &config, &result) &&
        ball_collision_convex_cast_3d_result_validate(&result) &&
        result.failure_kind ==
            BALL_COLLISION_CONVEX_CAST_FAILURE_3D_DISTANCE_ITERATION_LIMIT) {
        ++summary->forced_distance_iteration_limits;
        return true;
    }
    return false;
}

const char* ball_rigid3d_convex_cast_audit_failure_stage_name(
    BallRigid3DConvexCastAuditFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_QUERY: return "query";
        case BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_KIND: return "kind";
        case BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_ORACLE: return "oracle";
        case BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_REVERSAL: return "reversal";
        case BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_TRANSLATION:
            return "translation";
        case BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_WITNESS: return "witness";
        case BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_DIAGNOSTIC:
            return "diagnostic";
    }
    return "unknown";
}

bool ball_rigid3d_convex_cast_audit_run(const char* profile_name,
    BallRigid3DConvexCastAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    BallRigid3DConvexCastAuditSummary summary = {
        .profile_name = profile_name,
        .first_failure_fixture = -1
    };
    if (profile_name == NULL || strcmp(profile_name,
            "translational_convex_cast_v1") != 0) {
        fail(&summary, BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_PROFILE, -1);
        *out_summary = summary;
        return true;
    }
    CastFixture3D fixtures[CAST_AUDIT_FIXTURE_COUNT];
    BallCollisionConvexHull3D wedge, beveled;
    if (!build_fixtures(fixtures, &wedge, &beveled)) {
        fail(&summary, BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_FIXTURE, -1);
        *out_summary = summary;
        return true;
    }
    summary.fixture_count = CAST_AUDIT_FIXTURE_COUNT;
    const BallCollisionConvexCastConfig3D config =
        ball_collision_convex_cast_3d_default_config();
    const BallCollisionVec3 offset = {1234.5,-678.25,91.75};
    for (int index = 0; index < CAST_AUDIT_FIXTURE_COUNT; ++index) {
        const CastFixture3D* current = &fixtures[index];
        const BallGjkShapeKind3D kinds[2] = {
            current->a.start_shape.kind, current->b.start_shape.kind};
        for (int side = 0; side < 2; ++side) {
            if (kinds[side] == BALL_GJK_SHAPE_3D_SPHERE) ++summary.sphere_cases;
            else if (kinds[side] == BALL_GJK_SHAPE_3D_BOX) ++summary.box_cases;
            else if (kinds[side] == BALL_GJK_SHAPE_3D_HULL) ++summary.hull_cases;
        }
        BallCollisionConvexCastResult3D forward, reversed, translated;
        if (!ball_collision_convex_cast_3d(&current->a, &current->b, &config,
                &forward) || !ball_collision_convex_cast_3d_result_validate(&forward)) {
            fail(&summary, BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_QUERY, index);
            continue;
        }
        count_result(&summary, &forward);
        if (!check_oracle(&summary, current, &forward))
            fail(&summary, BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_ORACLE, index);
        if (forward.kind == BALL_COLLISION_CONVEX_CAST_3D_HIT) {
            ++summary.witness_checks;
            if (forward.witness_distance_m > 2.0e-6 ||
                dot(subtract(current->a.end_shape.position_m,
                        current->a.start_shape.position_m),
                    forward.normal_from_a_to_b) -
                dot(subtract(current->b.end_shape.position_m,
                        current->b.start_shape.position_m),
                    forward.normal_from_a_to_b) <= 0.0)
                fail(&summary, BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_WITNESS,
                    index);
        }
        if (!ball_collision_convex_cast_3d(&current->b, &current->a, &config,
                &reversed) || !ball_collision_convex_cast_3d_result_validate(&reversed)) {
            fail(&summary, BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_QUERY, index);
            continue;
        }
        count_result(&summary, &reversed);
        ++summary.reversal_checks;
        if (reversed.kind != forward.kind ||
            fabs(reversed.toi_fraction - forward.toi_fraction) > 2.0e-7 ||
            (forward.kind == BALL_COLLISION_CONVEX_CAST_3D_HIT &&
             dot(forward.normal_from_a_to_b,
                 reversed.normal_from_a_to_b) > -0.99999))
            fail(&summary, BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_REVERSAL,index);
        CastFixture3D shifted = *current;
        shifted.a = translated_motion(shifted.a, offset);
        shifted.b = translated_motion(shifted.b, offset);
        if (!ball_collision_convex_cast_3d(&shifted.a, &shifted.b, &config,
                &translated) ||
            !ball_collision_convex_cast_3d_result_validate(&translated)) {
            fail(&summary, BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_QUERY, index);
            continue;
        }
        count_result(&summary, &translated);
        ++summary.translation_checks;
        if (translated.kind != forward.kind ||
            fabs(translated.toi_fraction - forward.toi_fraction) > 2.0e-7)
            fail(&summary, BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_TRANSLATION,
                index);
    }
    if (!run_invalid_injections(&summary, &fixtures[0], &config) ||
        !force_iteration_limit(&summary, &config) ||
        !force_distance_iteration_limit(&summary, &config, &fixtures[2]))
        fail(&summary, BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_DIAGNOSTIC, -1);
    *out_summary = summary;
    return true;
}

bool ball_rigid3d_convex_cast_audit_summary_validate(
    const BallRigid3DConvexCastAuditSummary* summary) {
    return summary != NULL && summary->profile_name != NULL &&
        strcmp(summary->profile_name, "translational_convex_cast_v1") == 0 &&
        summary->fixture_count == CAST_AUDIT_FIXTURE_COUNT &&
        summary->cast_queries == 33 && summary->hit_results == 21 &&
        summary->no_hit_results == 6 && summary->initial_touching_results == 3 &&
        summary->initial_overlap_results == 3 &&
        summary->oracle_comparisons == CAST_AUDIT_FIXTURE_COUNT &&
        summary->oracle_matches == CAST_AUDIT_FIXTURE_COUNT &&
        summary->reversal_checks == CAST_AUDIT_FIXTURE_COUNT &&
        summary->translation_checks == CAST_AUDIT_FIXTURE_COUNT &&
        summary->witness_checks == 7 && summary->sphere_cases == 9 &&
        summary->box_cases == 10 && summary->hull_cases == 3 &&
        summary->invalid_injections == 4 && summary->atomic_diagnostics == 4 &&
        summary->forced_iteration_limits == 1 &&
        summary->forced_distance_iteration_limits == 1 &&
        summary->total_distance_queries > summary->cast_queries &&
        summary->total_distance_iterations >= summary->total_distance_queries &&
        summary->maximum_cast_iterations > 0 &&
        summary->maximum_refinement_iterations > 0 &&
        isfinite(summary->maximum_toi_error) &&
        summary->maximum_toi_error <= 6.0e-5 &&
        isfinite(summary->maximum_witness_distance_m) &&
        summary->failures == 0 && summary->first_failure_stage ==
            BALL_RIGID3D_CONVEX_CAST_AUDIT_FAILURE_NONE &&
        summary->first_failure_fixture == -1;
}

bool ball_rigid3d_convex_cast_audit_summary_write(
    const BallRigid3DConvexCastAuditSummary* summary,
    char* buffer, size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_cast_audit profile=%s fixtures=%d cast_queries=%d hits=%d no_hits=%d initial_touching=%d initial_overlap=%d oracle=%d/%d reversal=%d translation=%d witness=%d sphere=%d box=%d hull=%d invalid_injections=%d atomic_diagnostics=%d forced_iteration_limits=%d forced_distance_iteration_limits=%d distance_queries=%d distance_iterations=%d max_cast_iterations=%d max_refinement_iterations=%d max_toi_error=%.12g max_witness_distance=%.12gm failures=%d first_stage=%s first_fixture=%d\n",
        summary->profile_name != NULL ? summary->profile_name : "none",
        summary->fixture_count, summary->cast_queries, summary->hit_results,
        summary->no_hit_results, summary->initial_touching_results,
        summary->initial_overlap_results, summary->oracle_matches,
        summary->oracle_comparisons, summary->reversal_checks,
        summary->translation_checks, summary->witness_checks,
        summary->sphere_cases, summary->box_cases, summary->hull_cases,
        summary->invalid_injections, summary->atomic_diagnostics,
        summary->forced_iteration_limits,
        summary->forced_distance_iteration_limits,
        summary->total_distance_queries,
        summary->total_distance_iterations, summary->maximum_cast_iterations,
        summary->maximum_refinement_iterations, summary->maximum_toi_error,
        summary->maximum_witness_distance_m, summary->failures,
        ball_rigid3d_convex_cast_audit_failure_stage_name(
            summary->first_failure_stage), summary->first_failure_fixture);
    return written >= 0 && (size_t)written < buffer_size;
}
