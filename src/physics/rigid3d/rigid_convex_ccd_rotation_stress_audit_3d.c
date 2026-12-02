#include "physics/rigid3d/rigid_convex_ccd_rotation_stress_audit_3d.h"

#include "physics/collision3d/collision_convex_cast_3d.h"
#include "physics/collision3d/collision_convex_motion_sample_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_rotation_fixture_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    ROTATION_STRESS_ORACLE_STEPS = 4096,
    ROTATION_STRESS_ORACLE_REFINEMENT_STEPS = 32
};

typedef struct RotationStressOracle3D {
    bool hit;
    double toi_fraction;
    double distance_m;
    int queries;
} RotationStressOracle3D;

static bool query_distance(
    const BallCollisionConvexMotion3D* a,
    const BallCollisionConvexMotion3D* b,
    double fraction,
    const BallGjkDistanceConfig3D* config,
    BallGjkDistanceResult3D* out) {
    BallGjkShape3D shape_a, shape_b;
    return ball_collision_convex_motion_3d_sample_shape(a, fraction, &shape_a) &&
        ball_collision_convex_motion_3d_sample_shape(b, fraction, &shape_b) &&
        ball_gjk_distance_3d(&shape_a, &shape_b, config, out) &&
        ball_gjk_distance_result_3d_validate(out) &&
        out->kind != BALL_GJK_DISTANCE_3D_ITERATION_LIMIT;
}

static bool distance_is_contact(
    const BallGjkDistanceResult3D* distance, double tolerance_m) {
    return distance->kind == BALL_GJK_DISTANCE_3D_TOUCHING ||
        distance->kind == BALL_GJK_DISTANCE_3D_OVERLAP ||
        distance->distance_m <= tolerance_m;
}

static bool oracle_query(
    const BallRigid3DRotationFixture3D* fixture,
    double tolerance_m,
    RotationStressOracle3D* out) {
    if (fixture == NULL || out == NULL) return false;
    RotationStressOracle3D oracle = {0};
    BallGjkDistanceConfig3D config = ball_gjk_distance_3d_default_config();
    config.iteration_limit = BALL_GJK_DISTANCE_3D_MAX_ITERATION_LIMIT;
    BallGjkDistanceResult3D distance;
    if (!query_distance(&fixture->a, &fixture->b, 0.0, &config, &distance))
        return false;
    ++oracle.queries;
    if (distance_is_contact(&distance, tolerance_m)) {
        oracle.hit = true;
        oracle.distance_m = distance.distance_m;
        *out = oracle;
        return true;
    }
    double previous = 0.0;
    for (int sample = 1; sample <= ROTATION_STRESS_ORACLE_STEPS; ++sample) {
        const double fraction = (double)sample / ROTATION_STRESS_ORACLE_STEPS;
        if (!query_distance(&fixture->a, &fixture->b, fraction,
                &config, &distance)) return false;
        ++oracle.queries;
        if (distance_is_contact(&distance, tolerance_m)) {
            double low = previous;
            double high = fraction;
            for (int refine = 0;
                    refine < ROTATION_STRESS_ORACLE_REFINEMENT_STEPS; ++refine) {
                const double middle = 0.5*(low+high);
                BallGjkDistanceResult3D middle_distance;
                if (!query_distance(&fixture->a, &fixture->b, middle,
                        &config, &middle_distance)) return false;
                ++oracle.queries;
                if (distance_is_contact(&middle_distance, tolerance_m)) {
                    high = middle;
                    distance = middle_distance;
                } else {
                    low = middle;
                }
            }
            oracle.hit = true;
            oracle.toi_fraction = high;
            oracle.distance_m = distance.distance_m;
            *out = oracle;
            return true;
        }
        previous = fraction;
    }
    oracle.hit = false;
    oracle.toi_fraction = 1.0;
    oracle.distance_m = distance.distance_m;
    *out = oracle;
    return true;
}

static void fail(
    BallRigid3DRotationStressSummary* summary,
    BallRigid3DRotationStressFailureStage stage,
    int fixture,
    unsigned int seed) {
    ++summary->failures;
    if (summary->first_failure_stage == BALL_RIGID3D_ROTATION_STRESS_FAILURE_NONE) {
        summary->first_failure_stage = stage;
        summary->first_failure_fixture = fixture;
        summary->first_failure_seed = seed;
    }
}

static void count_shape(
    BallRigid3DRotationStressSummary* summary, BallGjkShapeKind3D kind) {
    if (kind == BALL_GJK_SHAPE_3D_SPHERE) ++summary->sphere_cases;
    else if (kind == BALL_GJK_SHAPE_3D_BOX) ++summary->box_cases;
    else if (kind == BALL_GJK_SHAPE_3D_HULL) ++summary->hull_cases;
}

static void count_cast(
    BallRigid3DRotationStressSummary* summary,
    const BallCollisionConvexCastResult3D* result) {
    ++summary->cast_queries;
    summary->total_cast_iterations += result->cast_iterations;
    summary->total_refinement_iterations += result->refinement_iterations;
    summary->total_distance_queries += result->distance_queries;
    summary->total_distance_iterations += result->total_distance_iterations;
    if (result->cast_iterations > summary->maximum_cast_iterations)
        summary->maximum_cast_iterations = result->cast_iterations;
    if (result->refinement_iterations > summary->maximum_refinement_iterations)
        summary->maximum_refinement_iterations = result->refinement_iterations;
    if (result->witness_distance_m > summary->maximum_witness_distance_m)
        summary->maximum_witness_distance_m = result->witness_distance_m;
    if (result->point_motion_bound_m > summary->maximum_point_motion_bound_m)
        summary->maximum_point_motion_bound_m = result->point_motion_bound_m;
}

static bool cast_is_oracle_match(
    const BallCollisionConvexCastResult3D* cast,
    const RotationStressOracle3D* oracle) {
    return oracle->hit
        ? cast->kind == BALL_COLLISION_CONVEX_CAST_3D_HIT ||
            cast->kind == BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING ||
            cast->kind == BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP
        : cast->kind == BALL_COLLISION_CONVEX_CAST_3D_NO_HIT;
}

static bool run_diagnostics(
    BallRigid3DRotationStressSummary* summary,
    const BallRigid3DRotationFixture3D* fixture,
    const BallCollisionConvexCastConfig3D* base_config) {
    BallCollisionConvexCastResult3D result;
    BallCollisionConvexMotion3D invalid_motion = fixture->a;
    invalid_motion.end_shape.orientation.w = NAN;
    memset(&result, 0x5a, sizeof(result));
    ++summary->invalid_injections;
    if (!ball_collision_convex_cast_3d(&invalid_motion, &fixture->b,
            base_config, &result) &&
        ball_collision_convex_cast_3d_result_validate(&result) &&
        result.failure_kind == BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_MOTION)
        ++summary->atomic_diagnostics;

    BallCollisionConvexCastConfig3D invalid_config = *base_config;
    invalid_config.time_tolerance_fraction = 0.0;
    memset(&result, 0x5a, sizeof(result));
    ++summary->invalid_injections;
    if (!ball_collision_convex_cast_3d(&fixture->a, &fixture->b,
            &invalid_config, &result) &&
        ball_collision_convex_cast_3d_result_validate(&result) &&
        result.failure_kind == BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_CONFIG)
        ++summary->atomic_diagnostics;

    BallCollisionConvexCastConfig3D limited = *base_config;
    limited.cast_iteration_limit = 1;
    if (ball_collision_convex_cast_3d(&fixture->a, &fixture->b,
            &limited, &result) &&
        ball_collision_convex_cast_3d_result_validate(&result) &&
        result.interval_rescue_used &&
        result.kind != BALL_COLLISION_CONVEX_CAST_3D_ITERATION_LIMIT &&
        result.failure_kind == BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE)
        ++summary->forced_cast_limit_rescues;

    limited = *base_config;
    limited.distance_config.iteration_limit = 1;
    if (!ball_collision_convex_cast_3d(&fixture->a, &fixture->b,
            &limited, &result) &&
        ball_collision_convex_cast_3d_result_validate(&result) &&
        result.failure_kind ==
            BALL_COLLISION_CONVEX_CAST_FAILURE_3D_DISTANCE_ITERATION_LIMIT)
        ++summary->forced_distance_iteration_limits;
    return summary->invalid_injections == summary->atomic_diagnostics &&
        summary->forced_cast_limit_rescues == 1 &&
        summary->forced_distance_iteration_limits == 1;
}

const char* ball_rigid3d_rotation_stress_failure_stage_name(
    BallRigid3DRotationStressFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_ROTATION_STRESS_FAILURE_NONE: return "none";
        case BALL_RIGID3D_ROTATION_STRESS_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_ROTATION_STRESS_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_ROTATION_STRESS_FAILURE_ORACLE: return "oracle";
        case BALL_RIGID3D_ROTATION_STRESS_FAILURE_CAST: return "cast";
        case BALL_RIGID3D_ROTATION_STRESS_FAILURE_DETERMINISM: return "determinism";
        case BALL_RIGID3D_ROTATION_STRESS_FAILURE_REVERSAL: return "reversal";
        case BALL_RIGID3D_ROTATION_STRESS_FAILURE_TRANSLATION: return "translation";
        case BALL_RIGID3D_ROTATION_STRESS_FAILURE_TOI: return "toi";
        case BALL_RIGID3D_ROTATION_STRESS_FAILURE_WITNESS: return "witness";
        case BALL_RIGID3D_ROTATION_STRESS_FAILURE_DIAGNOSTIC: return "diagnostic";
    }
    return "unknown";
}

bool ball_rigid3d_rotation_stress_audit_run(
    const char* profile_name,
    BallRigid3DRotationStressSummary* out_summary) {
    if (out_summary == NULL) return false;
    BallRigid3DRotationStressSummary summary = {
        .profile_name = profile_name,
        .seed = 6800,
        .first_failure_fixture = -1
    };
    if (profile_name == NULL || strcmp(profile_name,
            "rotational_ccd_stress_v1") != 0) {
        fail(&summary, BALL_RIGID3D_ROTATION_STRESS_FAILURE_PROFILE, -1, 0);
        *out_summary = summary;
        return true;
    }
    BallRigid3DRotationFixtureCorpus3D corpus;
    if (!ball_rigid3d_rotation_fixture_corpus_init(&corpus)) {
        fail(&summary, BALL_RIGID3D_ROTATION_STRESS_FAILURE_FIXTURE, -1, 0);
        *out_summary = summary;
        return true;
    }
    summary.fixture_count = BALL_RIGID3D_ROTATION_FIXTURE_COUNT;
    const BallCollisionConvexCastConfig3D config =
        ball_collision_convex_cast_3d_default_config();
    const BallCollisionVec3 common_offset = {917.25, -431.5, 73.125};
    for (int index = 0; index < BALL_RIGID3D_ROTATION_FIXTURE_COUNT; ++index) {
        const BallRigid3DRotationFixture3D* fixture = &corpus.fixtures[index];
        count_shape(&summary, fixture->a.start_shape.kind);
        count_shape(&summary, fixture->b.start_shape.kind);
        if (fixture->flags & BALL_RIGID3D_ROTATION_FIXTURE_MULTI_AXIS)
            ++summary.multi_axis_checks;
        if (fixture->flags & BALL_RIGID3D_ROTATION_FIXTURE_MIXED_SHAPE)
            ++summary.mixed_shape_checks;
        if (fixture->flags & BALL_RIGID3D_ROTATION_FIXTURE_COMBINED_MOTION)
            ++summary.combined_motion_checks;
        if (fixture->flags & BALL_RIGID3D_ROTATION_FIXTURE_DYNAMIC_PAIR)
            ++summary.dynamic_pair_checks;
        if (fixture->flags & BALL_RIGID3D_ROTATION_FIXTURE_NEAR_MISS)
            ++summary.near_miss_checks;
        if (fixture->flags & BALL_RIGID3D_ROTATION_FIXTURE_GRAZING)
            ++summary.grazing_checks;

        RotationStressOracle3D oracle;
        if (!oracle_query(fixture, config.target_tolerance_m, &oracle)) {
            fail(&summary, BALL_RIGID3D_ROTATION_STRESS_FAILURE_ORACLE,
                index, fixture->seed);
            continue;
        }
        summary.oracle_queries += oracle.queries;
        if (oracle.hit) ++summary.oracle_hits;
        else ++summary.oracle_no_hits;

        BallCollisionConvexCastResult3D forward, repeat, reversed, shifted;
        if (!ball_collision_convex_cast_3d(&fixture->a, &fixture->b,
                &config, &forward) ||
            !ball_collision_convex_cast_3d_result_validate(&forward)) {
            fail(&summary, BALL_RIGID3D_ROTATION_STRESS_FAILURE_CAST,
                index, fixture->seed);
            continue;
        }
        count_cast(&summary, &forward);
        if (!forward.rotational_motion_used ||
            !forward.conservative_advancement_used) {
            fail(&summary, BALL_RIGID3D_ROTATION_STRESS_FAILURE_CAST,
                index, fixture->seed);
        }
        if (cast_is_oracle_match(&forward, &oracle)) ++summary.oracle_matches;
        else fail(&summary, BALL_RIGID3D_ROTATION_STRESS_FAILURE_ORACLE,
            index, fixture->seed);

        if (!ball_collision_convex_cast_3d(&fixture->a, &fixture->b,
                &config, &repeat) || memcmp(&forward, &repeat, sizeof(forward)) != 0) {
            fail(&summary, BALL_RIGID3D_ROTATION_STRESS_FAILURE_DETERMINISM,
                index, fixture->seed);
        } else {
            ++summary.deterministic_repeats;
            count_cast(&summary, &repeat);
        }

        if (!ball_collision_convex_cast_3d(&fixture->b, &fixture->a,
                &config, &reversed) ||
            !ball_collision_convex_cast_3d_result_validate(&reversed)) {
            fail(&summary, BALL_RIGID3D_ROTATION_STRESS_FAILURE_REVERSAL,
                index, fixture->seed);
        } else {
            ++summary.reversal_checks;
            count_cast(&summary, &reversed);
            if (reversed.kind != forward.kind ||
                fabs(reversed.toi_fraction-forward.toi_fraction) > 2.0e-7)
                fail(&summary, BALL_RIGID3D_ROTATION_STRESS_FAILURE_REVERSAL,
                    index, fixture->seed);
        }

        BallRigid3DRotationFixture3D translated = *fixture;
        translated.a = ball_rigid3d_rotation_fixture_motion_translate(
            translated.a, common_offset);
        translated.b = ball_rigid3d_rotation_fixture_motion_translate(
            translated.b, common_offset);
        if (!ball_collision_convex_cast_3d(&translated.a, &translated.b,
                &config, &shifted) ||
            !ball_collision_convex_cast_3d_result_validate(&shifted)) {
            fail(&summary, BALL_RIGID3D_ROTATION_STRESS_FAILURE_TRANSLATION,
                index, fixture->seed);
        } else {
            ++summary.common_translation_checks;
            count_cast(&summary, &shifted);
            if (shifted.kind != forward.kind ||
                fabs(shifted.toi_fraction-forward.toi_fraction) > 2.0e-7)
                fail(&summary, BALL_RIGID3D_ROTATION_STRESS_FAILURE_TRANSLATION,
                    index, fixture->seed);
        }

        if (oracle.hit && forward.kind == BALL_COLLISION_CONVEX_CAST_3D_HIT) {
            const double error = fabs(forward.toi_fraction-oracle.toi_fraction);
            if (error > summary.maximum_toi_error) summary.maximum_toi_error = error;
            if (error > 4.0e-4 || forward.toi_fraction > oracle.toi_fraction+2.0e-7)
                fail(&summary, BALL_RIGID3D_ROTATION_STRESS_FAILURE_TOI,
                    index, fixture->seed);
            BallGjkDistanceResult3D at_toi;
            BallGjkDistanceConfig3D distance_config =
                ball_gjk_distance_3d_default_config();
            if (!query_distance(&fixture->a, &fixture->b,
                    forward.toi_fraction, &distance_config, &at_toi) ||
                at_toi.distance_m > 2.0*config.target_tolerance_m) {
                fail(&summary, BALL_RIGID3D_ROTATION_STRESS_FAILURE_WITNESS,
                    index, fixture->seed);
            }
            BallGjkDistanceResult3D start, end;
            if (query_distance(&fixture->a, &fixture->b, 0.0,
                    &distance_config, &start) &&
                query_distance(&fixture->a, &fixture->b, 1.0,
                    &distance_config, &end) &&
                !distance_is_contact(&start, config.target_tolerance_m) &&
                !distance_is_contact(&end, config.target_tolerance_m))
                ++summary.endpoint_miss_checks;
        }
    }
    if (!run_diagnostics(&summary, &corpus.fixtures[0], &config))
        fail(&summary, BALL_RIGID3D_ROTATION_STRESS_FAILURE_DIAGNOSTIC,
            -1, summary.seed);
    *out_summary = summary;
    return true;
}

bool ball_rigid3d_rotation_stress_summary_validate(
    const BallRigid3DRotationStressSummary* summary) {
    return summary != NULL && summary->profile_name != NULL &&
        strcmp(summary->profile_name, "rotational_ccd_stress_v1") == 0 &&
        summary->seed == 6800 &&
        summary->fixture_count == BALL_RIGID3D_ROTATION_FIXTURE_COUNT &&
        summary->cast_queries == 4*BALL_RIGID3D_ROTATION_FIXTURE_COUNT &&
        summary->oracle_queries > summary->fixture_count &&
        summary->oracle_hits > 0 && summary->oracle_no_hits > 0 &&
        summary->oracle_matches == BALL_RIGID3D_ROTATION_FIXTURE_COUNT &&
        summary->deterministic_repeats == BALL_RIGID3D_ROTATION_FIXTURE_COUNT &&
        summary->reversal_checks == BALL_RIGID3D_ROTATION_FIXTURE_COUNT &&
        summary->common_translation_checks == BALL_RIGID3D_ROTATION_FIXTURE_COUNT &&
        summary->multi_axis_checks >= 6 && summary->mixed_shape_checks >= 8 &&
        summary->combined_motion_checks >= 4 && summary->dynamic_pair_checks >= 3 &&
        summary->endpoint_miss_checks >= 3 && summary->near_miss_checks == 2 &&
        summary->grazing_checks == 1 && summary->box_cases > 0 &&
        summary->hull_cases > 0 && summary->sphere_cases > 0 &&
        summary->invalid_injections == 2 && summary->atomic_diagnostics == 2 &&
        summary->forced_cast_limit_rescues == 1 &&
        summary->forced_distance_iteration_limits == 1 &&
        summary->total_cast_iterations > 0 &&
        summary->total_distance_queries >= summary->cast_queries &&
        summary->total_distance_iterations >= summary->total_distance_queries &&
        summary->maximum_cast_iterations > 0 &&
        isfinite(summary->maximum_toi_error) &&
        summary->maximum_toi_error <= 4.0e-4 &&
        isfinite(summary->maximum_witness_distance_m) &&
        isfinite(summary->maximum_point_motion_bound_m) &&
        summary->maximum_point_motion_bound_m > 0.0 &&
        summary->failures == 0 &&
        summary->first_failure_stage == BALL_RIGID3D_ROTATION_STRESS_FAILURE_NONE &&
        summary->first_failure_fixture == -1 && summary->first_failure_seed == 0;
}

bool ball_rigid3d_rotation_stress_summary_write(
    const BallRigid3DRotationStressSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_rotation_stress profile=%s seed=%u fixtures=%d casts=%d oracle_queries=%d oracle_hits=%d oracle_no_hits=%d oracle_matches=%d deterministic=%d reversal=%d translation=%d multi_axis=%d mixed_shape=%d combined_motion=%d dynamic_pair=%d endpoint_miss=%d near_miss=%d grazing=%d shapes=sphere:%d,box:%d,hull:%d invalid=%d atomic=%d cast_limit_rescues=%d distance_limits=%d cast_iterations=%d refinement_iterations=%d distance_queries=%d distance_iterations=%d max_cast_iterations=%d max_refinement_iterations=%d max_toi_error=%.12g max_witness_distance=%.12gm max_point_motion_bound=%.12gm failures=%d first_stage=%s first_fixture=%d first_seed=%u\n",
        summary->profile_name != NULL ? summary->profile_name : "none",
        summary->seed, summary->fixture_count, summary->cast_queries,
        summary->oracle_queries, summary->oracle_hits, summary->oracle_no_hits,
        summary->oracle_matches, summary->deterministic_repeats,
        summary->reversal_checks, summary->common_translation_checks,
        summary->multi_axis_checks, summary->mixed_shape_checks,
        summary->combined_motion_checks, summary->dynamic_pair_checks,
        summary->endpoint_miss_checks, summary->near_miss_checks,
        summary->grazing_checks, summary->sphere_cases, summary->box_cases,
        summary->hull_cases, summary->invalid_injections,
        summary->atomic_diagnostics, summary->forced_cast_limit_rescues,
        summary->forced_distance_iteration_limits, summary->total_cast_iterations,
        summary->total_refinement_iterations, summary->total_distance_queries,
        summary->total_distance_iterations, summary->maximum_cast_iterations,
        summary->maximum_refinement_iterations, summary->maximum_toi_error,
        summary->maximum_witness_distance_m,
        summary->maximum_point_motion_bound_m, summary->failures,
        ball_rigid3d_rotation_stress_failure_stage_name(
            summary->first_failure_stage), summary->first_failure_fixture,
        summary->first_failure_seed);
    return written >= 0 && (size_t)written < buffer_size;
}
