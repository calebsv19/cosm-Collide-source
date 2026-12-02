#include "physics/rigid3d/rigid_convex_degeneracy_audit_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum { DEGENERACY_CASE_COUNT = 9, DEGENERACY_TRANSLATION_COUNT = 3 };

typedef enum DegeneracyFixtureKind {
    DEGENERACY_BOX_GAP = 0,
    DEGENERACY_BOX_TOUCH,
    DEGENERACY_BOX_EPSILON_GAP,
    DEGENERACY_BOX_EPSILON_OVERLAP,
    DEGENERACY_BOX_OVERLAP,
    DEGENERACY_NEAR_PARALLEL,
    DEGENERACY_COINCIDENT_BOX,
    DEGENERACY_COINCIDENT_SPHERE,
    DEGENERACY_NEAR_PARALLEL_HULL
} DegeneracyFixtureKind;

typedef struct DegeneracyCase {
    DegeneracyFixtureKind kind;
    BallConvexPenetrationKind3D expected;
    bool unique_normal;
} DegeneracyCase;

typedef struct DegeneracyFixture {
    BallGjkShape3D a;
    BallGjkShape3D b;
} DegeneracyFixture;

static const DegeneracyCase CASES[DEGENERACY_CASE_COUNT] = {
    {DEGENERACY_BOX_GAP, BALL_CONVEX_PENETRATION_3D_SEPARATED, true},
    {DEGENERACY_BOX_TOUCH, BALL_CONVEX_PENETRATION_3D_TOUCHING, true},
    {DEGENERACY_BOX_EPSILON_GAP, BALL_CONVEX_PENETRATION_3D_TOUCHING, true},
    {DEGENERACY_BOX_EPSILON_OVERLAP, BALL_CONVEX_PENETRATION_3D_TOUCHING, true},
    {DEGENERACY_BOX_OVERLAP, BALL_CONVEX_PENETRATION_3D_OVERLAP, true},
    {DEGENERACY_NEAR_PARALLEL, BALL_CONVEX_PENETRATION_3D_OVERLAP, true},
    {DEGENERACY_COINCIDENT_BOX, BALL_CONVEX_PENETRATION_3D_OVERLAP, false},
    {DEGENERACY_COINCIDENT_SPHERE, BALL_CONVEX_PENETRATION_3D_OVERLAP, false},
    {DEGENERACY_NEAR_PARALLEL_HULL, BALL_CONVEX_PENETRATION_3D_OVERLAP, true},
};

static const BallCollisionVec3 TRANSLATIONS[DEGENERACY_TRANSLATION_COUNT] = {
    {0.0, 0.0, 0.0}, {1000.25, -2000.5, 3000.75},
    {100000.125, -200000.25, 300000.5}
};

static BallCollisionQuat3D z_rotation(double radians) {
    return (BallCollisionQuat3D){cos(0.5 * radians), 0.0, 0.0,
        sin(0.5 * radians)};
}

static void record_failure(BallRigid3DConvexDegeneracyAuditSummary* summary,
    BallRigid3DConvexDegeneracyAuditFailureStage stage, int case_index,
    int translation_index) {
    ++summary->failures;
    if (summary->first_failure_stage !=
            BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_NONE) return;
    summary->first_failure_stage = stage;
    summary->first_failure_case = case_index;
    summary->first_failure_translation = translation_index;
}

static void update_max(double* value, double candidate) {
    if (candidate > *value) *value = candidate;
}

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}

static bool make_fixture(const DegeneracyCase* spec, BallCollisionVec3 shift,
    const BallCollisionConvexHull3D* wedge,
    const BallCollisionConvexHull3D* beveled, DegeneracyFixture* out) {
    if (spec == NULL || out == NULL) return false;
    const BallCollisionVec3 half = {0.5, 0.5, 0.5};
    out->a = ball_gjk_shape_3d_box(shift, ball_collision_quat3d_identity(), half);
    out->b = ball_gjk_shape_3d_box(shift, ball_collision_quat3d_identity(), half);
    switch (spec->kind) {
        case DEGENERACY_BOX_GAP:
            out->b.position_m.x += 1.000001;
            break;
        case DEGENERACY_BOX_TOUCH:
            out->b.position_m.x += 1.0;
            break;
        case DEGENERACY_BOX_EPSILON_GAP:
            out->b.position_m.x += 1.0 + 5.0e-9;
            break;
        case DEGENERACY_BOX_EPSILON_OVERLAP:
            out->b.position_m.x += 1.0 - 5.0e-9;
            break;
        case DEGENERACY_BOX_OVERLAP:
            out->b.position_m.x += 0.999999;
            break;
        case DEGENERACY_NEAR_PARALLEL:
            out->b.position_m.x += 0.90;
            out->b.orientation = z_rotation(1.0e-7);
            break;
        case DEGENERACY_COINCIDENT_BOX:
            out->b.orientation = z_rotation(1.0e-7);
            break;
        case DEGENERACY_COINCIDENT_SPHERE:
            out->a = ball_gjk_shape_3d_sphere(shift, 0.5);
            out->b = ball_gjk_shape_3d_sphere(shift, 0.5);
            break;
        case DEGENERACY_NEAR_PARALLEL_HULL:
            if (wedge == NULL || beveled == NULL) return false;
            out->a = ball_gjk_shape_3d_hull(wedge, shift,
                ball_collision_quat3d_identity());
            out->b = ball_gjk_shape_3d_hull(beveled,
                add(shift, ball_collision_vec3(0.48, 0.0, 0.0)),
                z_rotation(1.0e-7));
            break;
    }
    return ball_gjk_shape_3d_validate(&out->a) &&
        ball_gjk_shape_3d_validate(&out->b);
}

static bool point_set_translation_error(
    const BallConvexSupportManifold3D* baseline,
    const BallConvexSupportManifold3D* translated, BallCollisionVec3 shift,
    double* out_error) {
    if (baseline == NULL || translated == NULL || out_error == NULL ||
        baseline->point_count != translated->point_count ||
        baseline->feature_kind != translated->feature_kind) return false;
    double maximum = 0.0;
    for (int i = 0; i < baseline->point_count; ++i) {
        const BallCollisionVec3 target = add(baseline->points[i].point_m, shift);
        double best = INFINITY;
        for (int j = 0; j < translated->point_count; ++j) {
            const double distance = ball_collision_geometry_vec3_length(
                ball_collision_geometry_vec3_sub(
                    target, translated->points[j].point_m));
            if (distance < best) best = distance;
        }
        if (!isfinite(best)) return false;
        update_max(&maximum, best);
    }
    *out_error = maximum;
    return true;
}

static bool run_matrix(BallRigid3DConvexDegeneracyAuditSummary* summary,
    const BallCollisionConvexHull3D* wedge,
    const BallCollisionConvexHull3D* beveled) {
    BallConvexPenetrationResult3D baseline_penetration[DEGENERACY_CASE_COUNT];
    BallConvexSupportManifold3D baseline_manifold[DEGENERACY_CASE_COUNT];
    bool baseline_has_manifold[DEGENERACY_CASE_COUNT] = {false};
    for (int translation = 0; translation < DEGENERACY_TRANSLATION_COUNT;
            ++translation) {
        for (int case_index = 0; case_index < DEGENERACY_CASE_COUNT;
                ++case_index) {
            DegeneracyFixture fixture;
            if (!make_fixture(&CASES[case_index], TRANSLATIONS[translation],
                    wedge, beveled, &fixture)) {
                record_failure(summary,
                    BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_FIXTURE,
                    case_index, translation);
                return false;
            }
            BallGjkResult3D gjk_ab, gjk_ba;
            if (!ball_gjk_intersect_3d(&fixture.a, &fixture.b, 0, &gjk_ab) ||
                !ball_gjk_intersect_3d(&fixture.b, &fixture.a, 0, &gjk_ba) ||
                !ball_gjk_result_3d_validate(&gjk_ab) ||
                !ball_gjk_result_3d_validate(&gjk_ba)) {
                record_failure(summary,
                    BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_GJK,
                    case_index, translation);
                return false;
            }
            summary->ordered_queries += 2;
            summary->gjk_checks += 2;
            if (gjk_ab.iterations > summary->maximum_gjk_iterations)
                summary->maximum_gjk_iterations = gjk_ab.iterations;
            if (gjk_ba.iterations > summary->maximum_gjk_iterations)
                summary->maximum_gjk_iterations = gjk_ba.iterations;
            BallConvexPenetrationResult3D ab, ba;
            if (!ball_convex_penetration_3d(&fixture.a, &fixture.b, 0, &ab) ||
                !ball_convex_penetration_3d(&fixture.b, &fixture.a, 0, &ba) ||
                !ball_convex_penetration_result_3d_validate(&ab) ||
                !ball_convex_penetration_result_3d_validate(&ba) ||
                ab.kind != CASES[case_index].expected || ba.kind != ab.kind ||
                ab.gjk_kind != gjk_ab.kind || ba.gjk_kind != gjk_ba.kind) {
                fprintf(stderr,
                    "degeneracy penetration mismatch case=%d translation=%d expected=%s ab=%s ba=%s gjk_ab=%s/%s gjk_ba=%s/%s directions=%d/%d depth=%.12g/%.12g\n",
                    case_index, translation,
                    ball_convex_penetration_kind_3d_name(CASES[case_index].expected),
                    ball_convex_penetration_kind_3d_name(ab.kind),
                    ball_convex_penetration_kind_3d_name(ba.kind),
                    ball_gjk_intersection_kind_3d_name(gjk_ab.kind),
                    ball_gjk_intersection_kind_3d_name(ab.gjk_kind),
                    ball_gjk_intersection_kind_3d_name(gjk_ba.kind),
                    ball_gjk_intersection_kind_3d_name(ba.gjk_kind),
                    ab.tested_direction_count, ba.tested_direction_count,
                    ab.penetration_depth_m, ba.penetration_depth_m);
                record_failure(summary,
                    BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_PENETRATION,
                    case_index, translation);
                return false;
            }
            summary->penetration_checks += 2;
            summary->swap_checks++;
            if (ab.tested_direction_count > summary->maximum_tested_directions)
                summary->maximum_tested_directions = ab.tested_direction_count;
            if (ba.tested_direction_count > summary->maximum_tested_directions)
                summary->maximum_tested_directions = ba.tested_direction_count;
            if (ab.kind == BALL_CONVEX_PENETRATION_3D_SEPARATED)
                summary->separated_checks += 2;
            else if (ab.kind == BALL_CONVEX_PENETRATION_3D_TOUCHING)
                summary->touching_checks += 2;
            else summary->overlap_checks += 2;
            if (CASES[case_index].kind == DEGENERACY_NEAR_PARALLEL ||
                CASES[case_index].kind == DEGENERACY_NEAR_PARALLEL_HULL)
                summary->near_parallel_checks += 2;
            if (CASES[case_index].kind == DEGENERACY_COINCIDENT_BOX ||
                CASES[case_index].kind == DEGENERACY_COINCIDENT_SPHERE)
                summary->coincident_center_checks += 2;
            if (CASES[case_index].kind == DEGENERACY_BOX_EPSILON_GAP ||
                CASES[case_index].kind == DEGENERACY_BOX_EPSILON_OVERLAP)
                summary->epsilon_band_checks += 2;
            if (ab.kind == BALL_CONVEX_PENETRATION_3D_OVERLAP) {
                const double depth_error = fabs(ab.penetration_depth_m -
                    ba.penetration_depth_m);
                update_max(&summary->maximum_depth_swap_error_m, depth_error);
                if (depth_error > 1.0e-6 ||
                    (CASES[case_index].unique_normal &&
                     ball_collision_geometry_vec3_dot(ab.normal_from_a_to_b,
                         ba.normal_from_a_to_b) > -0.95)) {
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_SWAP,
                        case_index, translation);
                    return false;
                }
                BallConvexSupportManifold3D manifold_ab, manifold_ba;
                if (!ball_convex_support_manifold_3d(&fixture.a, &fixture.b,
                        &ab, &manifold_ab) ||
                    !ball_convex_support_manifold_3d(&fixture.b, &fixture.a,
                        &ba, &manifold_ba) ||
                    !ball_convex_manifold_3d_validate(&manifold_ab) ||
                    !ball_convex_manifold_3d_validate(&manifold_ba)) {
                    record_failure(summary,
                        BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_MANIFOLD,
                        case_index, translation);
                    return false;
                }
                summary->manifold_checks += 2;
                if (translation == 0) {
                    baseline_penetration[case_index] = ab;
                    baseline_manifold[case_index] = manifold_ab;
                    baseline_has_manifold[case_index] = true;
                } else {
                    double point_error = 0.0;
                    const double translated_depth_error = fabs(
                        ab.penetration_depth_m -
                        baseline_penetration[case_index].penetration_depth_m);
                    if (!baseline_has_manifold[case_index]) {
                        record_failure(summary,
                            BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_TRANSLATION,
                            case_index, translation);
                        return false;
                    }
                    if (CASES[case_index].unique_normal &&
                        !point_set_translation_error(
                            &baseline_manifold[case_index], &manifold_ab,
                            TRANSLATIONS[translation], &point_error)) {
                        record_failure(summary,
                            BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_TRANSLATION,
                            case_index, translation);
                        return false;
                    }
                    update_max(&summary->maximum_depth_translation_error_m,
                        translated_depth_error);
                    update_max(&summary->maximum_point_translation_error_m,
                        point_error);
                    if (translated_depth_error > 1.0e-6 ||
                        (CASES[case_index].unique_normal && point_error > 1.0e-6)) {
                        record_failure(summary,
                            BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_TRANSLATION,
                            case_index, translation);
                        return false;
                    }
                }
            }
            if (translation > 0) ++summary->translation_checks;
        }
    }
    return true;
}

static bool run_fault_containment(BallRigid3DConvexDegeneracyAuditSummary* summary,
    const BallCollisionConvexHull3D* wedge) {
    BallGjkShape3D sphere = ball_gjk_shape_3d_sphere(
        ball_collision_vec3(-0.82, 0.0, 0.0), 0.3);
    const BallGjkShape3D hull = ball_gjk_shape_3d_hull(wedge,
        ball_collision_vec3(0.0, 0.0, 0.0), ball_collision_quat3d_identity());
    BallGjkResult3D limited, recovered, oversized;
    BallConvexPenetrationResult3D penetration;
    if (!ball_gjk_intersect_3d(&sphere, &hull, 1, &limited) ||
        limited.kind != BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT ||
        !ball_gjk_result_3d_validate(&limited)) {
        record_failure(summary,
            BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_ITERATION_RECOVERY,
            -1, -1);
        return false;
    }
    summary->iteration_limit_checks++;
    if (!ball_gjk_intersect_3d(&sphere, &hull, 0, &recovered) ||
        recovered.kind != BALL_GJK_INTERSECTION_3D_OVERLAP ||
        !ball_convex_penetration_3d(&sphere, &hull, 0, &penetration) ||
        penetration.kind != BALL_CONVEX_PENETRATION_3D_OVERLAP ||
        !ball_convex_penetration_result_3d_validate(&penetration)) {
        record_failure(summary,
            BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_ITERATION_RECOVERY,
            -1, -1);
        return false;
    }
    summary->recovery_checks += 2;
    if (!ball_gjk_intersect_3d(&sphere, &hull, 1000000, &oversized) ||
        oversized.iterations > BALL_GJK_3D_MAX_ITERATION_LIMIT ||
        !ball_gjk_result_3d_validate(&oversized)) {
        record_failure(summary,
            BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_ITERATION_RECOVERY,
            -1, -1);
        return false;
    }
    summary->oversized_budget_checks++;

    const BallGjkShape3D valid = ball_gjk_shape_3d_box(
        ball_collision_vec3(0.0, 0.0, 0.0), ball_collision_quat3d_identity(),
        ball_collision_vec3(0.5, 0.5, 0.5));
    BallGjkShape3D invalids[4] = {valid, valid, valid, valid};
    invalids[0].position_m.x = NAN;
    invalids[1].orientation = (BallCollisionQuat3D){0};
    invalids[2].data.box_half_extents_m.x = 0.0;
    invalids[3].kind = BALL_GJK_SHAPE_3D_INVALID;
    for (int i = 0; i < 4; ++i) {
        BallGjkResult3D gjk_sentinel = {
            .kind = BALL_GJK_INTERSECTION_3D_SEPARATED,
            .iterations = 7,
            .simplex_count = 1,
            .last_direction = {9.0, 8.0, 7.0},
            .analytic_recovery_used = false
        };
        const BallGjkResult3D gjk_before = gjk_sentinel;
        BallConvexPenetrationResult3D penetration_sentinel = {
            .kind = BALL_CONVEX_PENETRATION_3D_SEPARATED,
            .gjk_kind = BALL_GJK_INTERSECTION_3D_SEPARATED,
            .gjk_iterations = 7,
            .gjk_simplex_count = 1,
            .normal_from_a_to_b = {9.0, 8.0, 7.0}
        };
        const BallConvexPenetrationResult3D penetration_before = penetration_sentinel;
        if (ball_gjk_intersect_3d(&invalids[i], &valid, 0, &gjk_sentinel) ||
            memcmp(&gjk_sentinel, &gjk_before, sizeof(gjk_before)) != 0 ||
            ball_convex_penetration_3d(&invalids[i], &valid, 0,
                &penetration_sentinel) ||
            memcmp(&penetration_sentinel, &penetration_before,
                sizeof(penetration_before)) != 0) {
            record_failure(summary,
                BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_INVALID_INPUT,
                i, -1);
            return false;
        }
        ++summary->invalid_input_checks;
        summary->atomic_output_checks += 2;
    }
    BallGjkResult3D malformed_gjk = recovered;
    malformed_gjk.iterations = BALL_GJK_3D_MAX_ITERATION_LIMIT + 1;
    if (ball_gjk_result_3d_validate(&malformed_gjk)) {
        record_failure(summary,
            BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_RESULT_VALIDATION,
            0, -1);
        return false;
    }
    ++summary->malformed_result_checks;
    BallConvexPenetrationResult3D malformed_penetration = penetration;
    malformed_penetration.tested_direction_count = 129;
    if (ball_convex_penetration_result_3d_validate(&malformed_penetration)) {
        record_failure(summary,
            BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_RESULT_VALIDATION,
            1, -1);
        return false;
    }
    ++summary->malformed_result_checks;
    malformed_penetration = penetration;
    malformed_penetration.normal_from_a_to_b.x *= 2.0;
    if (ball_convex_penetration_result_3d_validate(&malformed_penetration)) {
        record_failure(summary,
            BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_RESULT_VALIDATION,
            2, -1);
        return false;
    }
    ++summary->malformed_result_checks;
    return true;
}

const char* ball_rigid3d_convex_degeneracy_audit_failure_stage_name(
    BallRigid3DConvexDegeneracyAuditFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_GJK: return "gjk";
        case BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_PENETRATION: return "penetration";
        case BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_MANIFOLD: return "manifold";
        case BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_SWAP: return "swap";
        case BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_TRANSLATION: return "translation";
        case BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_ITERATION_RECOVERY: return "iteration_recovery";
        case BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_INVALID_INPUT: return "invalid_input";
        case BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_RESULT_VALIDATION: return "result_validation";
    }
    return "unknown";
}

bool ball_rigid3d_convex_degeneracy_audit_summary_validate(
    const BallRigid3DConvexDegeneracyAuditSummary* s) {
    return s != NULL && s->profile_name != NULL && s->case_families == 9 &&
        s->translation_variants == 3 && s->ordered_queries == 54 &&
        s->gjk_checks == 54 && s->penetration_checks == 54 &&
        s->manifold_checks == 30 && s->separated_checks == 6 &&
        s->touching_checks == 18 && s->overlap_checks == 30 &&
        s->near_parallel_checks == 12 && s->coincident_center_checks == 12 &&
        s->epsilon_band_checks == 12 && s->swap_checks == 27 &&
        s->translation_checks == 18 && s->iteration_limit_checks == 1 &&
        s->recovery_checks == 2 && s->oversized_budget_checks == 1 &&
        s->invalid_input_checks == 4 && s->atomic_output_checks == 8 &&
        s->malformed_result_checks == 3 && s->maximum_gjk_iterations > 0 &&
        s->maximum_gjk_iterations <= BALL_GJK_3D_MAX_ITERATION_LIMIT &&
        s->maximum_tested_directions > 0 && s->failures == 0 &&
        s->first_failure_stage == BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_NONE &&
        isfinite(s->maximum_depth_swap_error_m) &&
        isfinite(s->maximum_depth_translation_error_m) &&
        isfinite(s->maximum_point_translation_error_m);
}

bool ball_rigid3d_convex_degeneracy_audit_run(const char* profile_name,
    BallRigid3DConvexDegeneracyAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->profile_name = profile_name;
    out_summary->first_failure_case = -1;
    out_summary->first_failure_translation = -1;
    if (profile_name == NULL ||
        strcmp(profile_name, "convex_degeneracy_diagnostics_v1") != 0) {
        record_failure(out_summary,
            BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_PROFILE, -1, -1);
        return true;
    }
    out_summary->case_families = DEGENERACY_CASE_COUNT;
    out_summary->translation_variants = DEGENERACY_TRANSLATION_COUNT;
    BallCollisionConvexHull3D wedge, beveled;
    if (!ball_collision_convex_hull_3d_wedge_fixture(&wedge) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(&beveled)) {
        record_failure(out_summary,
            BALL_RIGID3D_CONVEX_DEGENERACY_AUDIT_FAILURE_FIXTURE, -1, -1);
        return true;
    }
    if (!run_matrix(out_summary, &wedge, &beveled)) return true;
    (void)run_fault_containment(out_summary, &wedge);
    return true;
}

bool ball_rigid3d_convex_degeneracy_audit_summary_write(
    const BallRigid3DConvexDegeneracyAuditSummary* s,
    char* buffer, size_t buffer_size) {
    if (s == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_degeneracy_audit profile=%s cases=%d translations=%d ordered=%d gjk=%d penetration=%d manifolds=%d separated=%d touching=%d overlap=%d near_parallel=%d coincident=%d epsilon=%d swap=%d translation=%d iteration_limits=%d recoveries=%d oversized_budgets=%d invalid_inputs=%d atomic_outputs=%d malformed_results=%d max_gjk_iterations=%d max_directions=%d max_depth_swap_error=%.9fm max_depth_translation_error=%.9fm max_point_translation_error=%.9fm failures=%d first_stage=%s first_case=%d first_translation=%d\n",
        s->profile_name != NULL ? s->profile_name : "none", s->case_families,
        s->translation_variants, s->ordered_queries, s->gjk_checks,
        s->penetration_checks, s->manifold_checks, s->separated_checks,
        s->touching_checks, s->overlap_checks, s->near_parallel_checks,
        s->coincident_center_checks, s->epsilon_band_checks, s->swap_checks,
        s->translation_checks, s->iteration_limit_checks, s->recovery_checks,
        s->oversized_budget_checks, s->invalid_input_checks,
        s->atomic_output_checks, s->malformed_result_checks,
        s->maximum_gjk_iterations, s->maximum_tested_directions,
        s->maximum_depth_swap_error_m, s->maximum_depth_translation_error_m,
        s->maximum_point_translation_error_m, s->failures,
        ball_rigid3d_convex_degeneracy_audit_failure_stage_name(
            s->first_failure_stage),
        s->first_failure_case, s->first_failure_translation);
    return written > 0 && (size_t)written < buffer_size;
}
