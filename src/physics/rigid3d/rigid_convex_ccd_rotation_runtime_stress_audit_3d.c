#include "physics/rigid3d/rigid_convex_ccd_rotation_runtime_stress_audit_3d.h"

#include "physics/collision3d/collision_convex_cast_3d.h"
#include "physics/collision3d/collision_convex_penetration_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_convex_body_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_rotation_fixture_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_runtime_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    ROTATION_RUNTIME_FRAMES_PER_VARIANT = 16,
    ROTATION_RUNTIME_VARIANTS_PER_FIXTURE = 3
};

static const double ROTATION_RUNTIME_FIXTURE_INTERVAL_S = 0.1;
static const double ROTATION_RUNTIME_STEP_DT_S = 0.025;

typedef struct RuntimeFixtureBodies3D {
    BallRigidBody3D bodies[2];
    const BallCollisionConvexHull3D* hulls[2];
    bool moving[2];
} RuntimeFixtureBodies3D;

typedef struct RuntimeVariantResult3D {
    BallRigidBody3D bodies[2];
    BallCollisionVec3 initial_angular_velocity[2];
    BallCollisionVec3 initial_momentum_kg_mps;
    BallCollisionVec3 final_momentum_kg_mps;
    bool both_dynamic;
    BallRigid3DConvexCcdRuntimeKind first_kind;
    int first_recovered;
    int committed_frames;
    int source_interval_committed_frames;
    int guard_frames;
} RuntimeVariantResult3D;

static void fail(
    BallRigid3DRotationRuntimeStressSummary* summary,
    BallRigid3DRotationRuntimeStressFailureStage stage,
    int fixture,
    int frame,
    unsigned int seed) {
    ++summary->failures;
    if (summary->first_failure_stage ==
            BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_NONE) {
        summary->first_failure_stage = stage;
        summary->first_failure_fixture = fixture;
        summary->first_failure_frame = frame;
        summary->first_failure_seed = seed;
    }
}

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}

static BallCollisionVec3 subtract(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static BallCollisionVec3 scale(BallCollisionVec3 value, double amount) {
    return ball_collision_geometry_vec3_scale(value, amount);
}

static double length(BallCollisionVec3 value) {
    return ball_collision_geometry_vec3_length(value);
}

static double quat_error(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    const double direct = fabs(a.w-b.w)+fabs(a.x-b.x)+
        fabs(a.y-b.y)+fabs(a.z-b.z);
    const double negated = fabs(a.w+b.w)+fabs(a.x+b.x)+
        fabs(a.y+b.y)+fabs(a.z+b.z);
    return fmin(direct, negated);
}

static double quat_norm_error(BallCollisionQuat3D value) {
    return fabs(sqrt(value.w*value.w + value.x*value.x +
        value.y*value.y + value.z*value.z)-1.0);
}

static double body_error(
    const BallRigidBody3D* a,
    const BallRigidBody3D* b,
    BallCollisionVec3 position_offset) {
    return fmax(length(subtract(subtract(a->position_m, position_offset),
                         b->position_m)),
        fmax(length(subtract(a->velocity_mps, b->velocity_mps)),
        fmax(length(subtract(a->angular_velocity_radps,
                         b->angular_velocity_radps)),
             quat_error(a->orientation, b->orientation))));
}

static BallCollisionVec3 momentum(
    const BallRigidBody3D bodies[2]) {
    BallCollisionVec3 result = {0.0,0.0,0.0};
    for (int i = 0; i < 2; ++i)
        if (!bodies[i].is_static)
            result = add(result, scale(bodies[i].velocity_mps,
                bodies[i].mass_kg));
    return result;
}

static bool shape_motion_is_dynamic(
    const BallCollisionConvexMotion3D* motion,
    BallCollisionVec3* out_start_center,
    BallCollisionVec3* out_end_center,
    BallCollisionVec3* out_angular_velocity,
    double dt_s) {
    if (!ball_rigid3d_rotation_fixture_shape_center_of_mass(
            &motion->start_shape, out_start_center) ||
        !ball_rigid3d_rotation_fixture_shape_center_of_mass(
            &motion->end_shape, out_end_center) ||
        !ball_rigid3d_rotation_fixture_angular_velocity(
            motion->start_shape.orientation, motion->end_shape.orientation,
            dt_s, out_angular_velocity)) return false;
    return length(subtract(*out_end_center, *out_start_center)) > 1.0e-12 ||
        length(*out_angular_velocity) > 1.0e-12;
}

static bool initialize_body(
    const BallCollisionConvexMotion3D* motion,
    int id,
    double dt_s,
    BallRigidBody3D* out_body,
    const BallCollisionConvexHull3D** out_hull,
    bool* out_moving) {
    BallCollisionVec3 start_center, end_center, angular_velocity;
    const bool moving = shape_motion_is_dynamic(motion, &start_center,
        &end_center, &angular_velocity, dt_s);
    const BallCollisionVec3 velocity = scale(
        subtract(end_center, start_center), 1.0/dt_s);
    const BallRigidBodyMaterial3D material =
        ball_rigid_body_material_3d(0.1, 0.15);
    const BallGjkShape3D* shape = &motion->start_shape;
    bool ok = false;
    *out_hull = shape->kind == BALL_GJK_SHAPE_3D_HULL
        ? shape->data.hull : NULL;
    if (shape->kind == BALL_GJK_SHAPE_3D_HULL) {
        BallRigid3DConvexBody convex;
        ok = moving
            ? ball_rigid3d_convex_body_init_dynamic(&convex, id,
                shape->data.hull, start_center, velocity, 2.0, material)
            : ball_rigid3d_convex_body_init_static(&convex, id,
                shape->data.hull, start_center, shape->orientation, material);
        if (ok) *out_body = convex.body;
    } else {
        const BallCollisionShape3D body_shape =
            shape->kind == BALL_GJK_SHAPE_3D_SPHERE
            ? ball_collision_shape_3d_sphere(shape->data.sphere_radius_m)
            : ball_collision_shape_3d_box(shape->data.box_half_extents_m);
        ok = moving
            ? ball_rigid_body_init_dynamic_3d(out_body, id, body_shape,
                start_center, velocity, 2.0, material)
            : ball_rigid_body_init_static_3d(out_body, id, body_shape,
                start_center, shape->orientation, material);
    }
    if (!ok) return false;
    if (moving) {
        out_body->orientation = shape->orientation;
        out_body->angular_velocity_radps = angular_velocity;
    }
    *out_moving = moving;
    return ball_rigid_body_validate_3d(out_body);
}

static bool initialize_fixture_bodies(
    const BallRigid3DRotationFixture3D* fixture,
    double dt_s,
    RuntimeFixtureBodies3D* out) {
    memset(out, 0, sizeof(*out));
    return initialize_body(&fixture->a, (int)(fixture->seed*10u+1u), dt_s,
            &out->bodies[0], &out->hulls[0], &out->moving[0]) &&
        initialize_body(&fixture->b, (int)(fixture->seed*10u+2u), dt_s,
            &out->bodies[1], &out->hulls[1], &out->moving[1]) &&
        (out->moving[0] || out->moving[1]);
}

static BallRigid3DConvexCcdRuntimeConfig runtime_config(void) {
    BallRigid3DConvexCcdRuntimeConfig config =
        ball_rigid3d_convex_ccd_runtime_default_config();
    config.enable_gravity = false;
    config.maximum_angular_step_rad = 1.5;
    config.maximum_collision_energy_growth_j = 1.0e-5;
    config.response.maximum_kinetic_energy_growth_j = 1.0e-5;
    config.discrete_world.combine_body_materials = true;
    return config;
}

static void aggregate(
    BallRigid3DRotationRuntimeStressSummary* summary,
    const BallRigid3DConvexCcdRuntimeResult* result) {
    ++summary->frames;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_CCD_COMMITTED)
        ++summary->ccd_committed_frames;
    else if (result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_NO_ACTION)
        ++summary->discrete_no_action_frames;
    else if (result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_FALLBACK)
        ++summary->discrete_fallback_frames;
    else if (result->kind ==
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_ROTATION_GUARD)
        ++summary->rotation_guard_frames;
    summary->subevents += result->ccd_subevents;
    summary->interval_rescue_count += result->interval_rescue_count;
    summary->interval_rescue_intervals += result->interval_rescue_intervals;
    summary->interval_rescue_queries += result->interval_rescue_queries;
    summary->endpoint_misses_recovered += result->endpoint_misses_recovered;
    summary->reentry_queries += result->reentry_queries;
    summary->reentry_contacts += result->reentry_contacts;
    summary->reentry_sampled_contact_recoveries +=
        result->reentry_sampled_contact_recoveries;
    summary->reentry_no_separation += result->reentry_no_separation;
    summary->reentry_no_contact += result->reentry_no_contact;
    summary->reentry_fallbacks += result->reentry_fallbacks;
    summary->reentry_separation_samples += result->reentry_separation_samples;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_FALLBACK) {
        if (result->fallback_kind ==
                BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_CAST_ITERATION_LIMIT)
            ++summary->cast_iteration_fallback_frames;
        else
            ++summary->other_fallback_frames;
    }
    if (result->ccd_committed)
        summary->orientation_integrations +=
            result->response.orientation_integrations;
    summary->constraints += result->discrete_constraints;
    summary->warm_started_points += result->warm_started_points;
    ++summary->containment_checks;
    ++summary->energy_checks;
    if (result->maximum_penetration_depth_m >
            summary->maximum_pre_solve_penetration_depth_m)
        summary->maximum_pre_solve_penetration_depth_m =
            result->maximum_penetration_depth_m;
    if (result->collision_energy_delta_j >
            summary->maximum_collision_energy_growth_j)
        summary->maximum_collision_energy_growth_j =
            result->collision_energy_delta_j;
}

static bool residual_penetration(
    const RuntimeFixtureBodies3D* state,
    double* out_depth_m) {
    BallGjkShape3D shape_a, shape_b;
    BallConvexPenetrationResult3D penetration;
    if (state == NULL || out_depth_m == NULL ||
        !ball_rigid3d_body_gjk_shape(
            &state->bodies[0], state->hulls[0], &shape_a) ||
        !ball_rigid3d_body_gjk_shape(
            &state->bodies[1], state->hulls[1], &shape_b) ||
        !ball_convex_penetration_3d(
            &shape_a, &shape_b, 40, &penetration) ||
        !ball_convex_penetration_result_3d_validate(&penetration) ||
        penetration.kind == BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT)
        return false;
    *out_depth_m = penetration.kind == BALL_CONVEX_PENETRATION_3D_OVERLAP
        ? penetration.penetration_depth_m : 0.0;
    return true;
}

static bool run_variant(
    const BallRigid3DRotationFixture3D* source,
    int fixture_index,
    int variant_index,
    bool reversed,
    BallCollisionVec3 offset,
    BallRigid3DRotationRuntimeStressSummary* summary,
    RuntimeVariantResult3D* out) {
    BallRigid3DRotationFixture3D fixture = *source;
    fixture.a = ball_rigid3d_rotation_fixture_motion_translate(fixture.a, offset);
    fixture.b = ball_rigid3d_rotation_fixture_motion_translate(fixture.b, offset);
    RuntimeFixtureBodies3D state;
    if (!initialize_fixture_bodies(&fixture,
            ROTATION_RUNTIME_FIXTURE_INTERVAL_S, &state)) return false;
    RuntimeVariantResult3D result = {
        .initial_angular_velocity = {
            state.bodies[0].angular_velocity_radps,
            state.bodies[1].angular_velocity_radps},
        .initial_momentum_kg_mps = momentum(state.bodies),
        .both_dynamic = !state.bodies[0].is_static && !state.bodies[1].is_static
    };
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&state.bodies[0], state.hulls[0]},
        {&state.bodies[1], state.hulls[1]}
    };
    if (reversed) {
        refs[0] = (BallRigid3DConvexCcdResponseBodyRef){
            &state.bodies[1], state.hulls[1]};
        refs[1] = (BallRigid3DConvexCcdResponseBodyRef){
            &state.bodies[0], state.hulls[0]};
    }
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    const BallRigid3DConvexCcdRuntimeConfig config = runtime_config();
    for (int frame = 1; frame <= ROTATION_RUNTIME_FRAMES_PER_VARIANT; ++frame) {
        BallRigid3DConvexCcdRuntimeResult frame_result;
        if (!ball_rigid3d_convex_ccd_runtime_step(refs, 2, &cache,
                (unsigned long)frame, ROTATION_RUNTIME_STEP_DT_S,
                &config, &frame_result) ||
            !ball_rigid3d_convex_ccd_runtime_result_validate(&frame_result)) {
            if (summary->first_runtime_failure_kind ==
                    BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_NONE) {
                summary->first_runtime_failure_variant = variant_index;
                summary->first_runtime_failure_kind = frame_result.failure_kind;
                summary->first_response_failure_kind =
                    frame_result.response_failure_kind;
                summary->first_reentry_failure_kind =
                    frame_result.reentry_failure_kind;
            }
            fail(summary, BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_RUNTIME,
                fixture_index, frame, source->seed);
            return false;
        }
        double residual_depth_m = 0.0;
        if (!residual_penetration(&state, &residual_depth_m)) return false;
        if (residual_depth_m >
                summary->maximum_residual_penetration_depth_m) {
            summary->maximum_residual_penetration_depth_m = residual_depth_m;
            summary->maximum_residual_penetration_fixture =
                (int)(source->seed-6801u);
            summary->maximum_residual_penetration_frame = frame;
            summary->maximum_residual_penetration_seed = source->seed;
        }
        if (residual_depth_m > 1.0e-5)
            ++summary->residual_containment_violations;
        const double expected_residual_m = fmax(0.0,
            frame_result.maximum_penetration_depth_m -
            frame_result.discrete.total_position_correction_m);
        const double containment_excess_m = fmax(0.0,
            residual_depth_m - expected_residual_m);
        if (containment_excess_m >
                summary->maximum_containment_budget_excess_m)
            summary->maximum_containment_budget_excess_m =
                containment_excess_m;
        if (containment_excess_m > 1.0e-7)
            ++summary->containment_budget_violations;
        if (frame == 1) {
            result.first_kind = frame_result.kind;
            result.first_recovered = frame_result.endpoint_misses_recovered;
        }
        if (frame_result.ccd_committed) ++result.committed_frames;
        if (frame_result.reentry_queries > 0 &&
            summary->first_reentry_fixture < 0) {
            summary->first_reentry_fixture = fixture_index;
            summary->first_reentry_frame = frame;
            summary->first_reentry_seed = source->seed;
            summary->first_reentry_variant = variant_index;
        }
        if (frame_result.reentry_contacts > 0 &&
            summary->first_reentry_contact_fixture < 0) {
            summary->first_reentry_contact_fixture = fixture_index;
            summary->first_reentry_contact_frame = frame;
            summary->first_reentry_contact_seed = source->seed;
            summary->first_reentry_contact_variant = variant_index;
        }
        if (frame_result.ccd_committed &&
            frame * ROTATION_RUNTIME_STEP_DT_S <=
                ROTATION_RUNTIME_FIXTURE_INTERVAL_S + 1.0e-12)
            ++result.source_interval_committed_frames;
        if (frame_result.kind ==
                BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_ROTATION_GUARD)
            ++result.guard_frames;
        aggregate(summary, &frame_result);
    }
    result.final_momentum_kg_mps = momentum(state.bodies);
    result.bodies[0] = state.bodies[0];
    result.bodies[1] = state.bodies[1];
    *out = result;
    return true;
}

static bool cast_has_contact(BallCollisionConvexCastKind3D kind) {
    return kind == BALL_COLLISION_CONVEX_CAST_3D_HIT ||
        kind == BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING ||
        kind == BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP;
}

static bool motion_endpoint_is_contact(
    const BallCollisionConvexMotion3D* a,
    const BallCollisionConvexMotion3D* b,
    bool end,
    double tolerance_m,
    bool* out_contact) {
    BallGjkDistanceResult3D distance;
    const BallGjkDistanceConfig3D config =
        ball_gjk_distance_3d_default_config();
    const BallGjkShape3D* shape_a = end ? &a->end_shape : &a->start_shape;
    const BallGjkShape3D* shape_b = end ? &b->end_shape : &b->start_shape;
    if (out_contact == NULL ||
        !ball_gjk_distance_3d(shape_a, shape_b, &config, &distance) ||
        !ball_gjk_distance_result_3d_validate(&distance) ||
        distance.kind == BALL_GJK_DISTANCE_3D_ITERATION_LIMIT)
        return false;
    *out_contact = distance.kind == BALL_GJK_DISTANCE_3D_TOUCHING ||
        distance.kind == BALL_GJK_DISTANCE_3D_OVERLAP ||
        distance.distance_m <= tolerance_m;
    return true;
}

static bool run_corpus(
    BallRigid3DRotationFixtureCorpus3D* corpus,
    BallRigid3DRotationRuntimeStressSummary* summary) {
    const BallCollisionVec3 offset = {127.5,-63.25,18.75};
    const BallCollisionConvexCastConfig3D cast_config =
        ball_collision_convex_cast_3d_default_config();
    for (int index = 0; index < BALL_RIGID3D_ROTATION_FIXTURE_COUNT; ++index) {
        const BallRigid3DRotationFixture3D* fixture = &corpus->fixtures[index];
        BallCollisionConvexCastResult3D cast;
        if (!ball_collision_convex_cast_3d(&fixture->a, &fixture->b,
                &cast_config, &cast) ||
            !ball_collision_convex_cast_3d_result_validate(&cast)) {
            fail(summary,
                BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_CAST_CLASSIFY,
                index, -1, fixture->seed);
            continue;
        }
        const bool expected_contact = cast_has_contact(cast.kind);
        bool start_contact = false;
        bool end_contact = false;
        if (!motion_endpoint_is_contact(&fixture->a, &fixture->b, false,
                cast_config.target_tolerance_m, &start_contact) ||
            !motion_endpoint_is_contact(&fixture->a, &fixture->b, true,
                cast_config.target_tolerance_m, &end_contact)) {
            fail(summary,
                BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_CAST_CLASSIFY,
                index, -1, fixture->seed);
            continue;
        }
        const bool full_sweep_endpoint_miss =
            cast.kind == BALL_COLLISION_CONVEX_CAST_3D_HIT &&
            !start_contact && !end_contact;
        if (full_sweep_endpoint_miss)
            ++summary->full_sweep_endpoint_miss_fixtures;
        if (expected_contact) ++summary->expected_contacts;
        else if (cast.kind == BALL_COLLISION_CONVEX_CAST_3D_NO_HIT)
            ++summary->expected_no_hits;
        else {
            fail(summary,
                BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_CAST_CLASSIFY,
                index, -1, fixture->seed);
            continue;
        }
        RuntimeVariantResult3D forward, reversed, translated;
        const bool forward_ok = run_variant(fixture, index, 0, false,
            (BallCollisionVec3){0,0,0}, summary, &forward);
        const bool reversed_ok = run_variant(fixture, index, 1, true,
            (BallCollisionVec3){0,0,0}, summary, &reversed);
        const bool translated_ok = run_variant(fixture, index, 2, false,
            offset, summary, &translated);
        if (!forward_ok || !reversed_ok || !translated_ok) {
            continue;
        }
        summary->fixture_variants += ROTATION_RUNTIME_VARIANTS_PER_FIXTURE;
        if (forward.guard_frames != 0 || reversed.guard_frames != 0 ||
            translated.guard_frames != 0) {
            fail(summary, BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_RESULT,
                index, -1, fixture->seed);
        }
        if (expected_contact && cast.kind == BALL_COLLISION_CONVEX_CAST_3D_HIT &&
            forward.source_interval_committed_frames == 0) {
            fail(summary,
                BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_EXPECTATION,
                index, 1, fixture->seed);
        }
        if (full_sweep_endpoint_miss && forward.committed_frames > 0)
            ++summary->substep_endpoint_miss_contact_fixtures;
        if (!expected_contact) {
            ++summary->near_miss_runtime_checks;
            if (forward.source_interval_committed_frames != 0)
                fail(summary,
                    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_EXPECTATION,
                    index, 1, fixture->seed);
            if (forward.committed_frames > 0)
                ++summary->post_source_interval_contact_fixtures;
        }
        for (int side = 0; side < 2; ++side) {
            const double order_error = body_error(&forward.bodies[side],
                &reversed.bodies[side], (BallCollisionVec3){0,0,0});
            const double translation_error = body_error(&translated.bodies[side],
                &forward.bodies[side], offset);
            summary->maximum_order_state_error = fmax(
                summary->maximum_order_state_error, order_error);
            summary->maximum_translation_state_error = fmax(
                summary->maximum_translation_state_error, translation_error);
            summary->maximum_orientation_norm_error = fmax(
                summary->maximum_orientation_norm_error,
                quat_norm_error(forward.bodies[side].orientation));
            if (order_error > 1.0e-8)
                fail(summary, BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_ORDER,
                    index, ROTATION_RUNTIME_FRAMES_PER_VARIANT, fixture->seed);
            if (translation_error > 1.0e-8)
                fail(summary,
                    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_TRANSLATION,
                    index, ROTATION_RUNTIME_FRAMES_PER_VARIANT, fixture->seed);
        }
        ++summary->order_checks;
        ++summary->common_translation_checks;
        if (forward.both_dynamic) {
            const double momentum_error = length(subtract(
                forward.final_momentum_kg_mps,
                forward.initial_momentum_kg_mps));
            summary->maximum_dynamic_momentum_error_kg_mps = fmax(
                summary->maximum_dynamic_momentum_error_kg_mps,
                momentum_error);
            ++summary->dynamic_momentum_checks;
            if (momentum_error > 1.0e-8)
                fail(summary,
                    BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_MOMENTUM,
                    index, ROTATION_RUNTIME_FRAMES_PER_VARIANT, fixture->seed);
        }
        bool angular_changed = false;
        for (int side = 0; side < 2; ++side)
            if (length(subtract(forward.bodies[side].angular_velocity_radps,
                    forward.initial_angular_velocity[side])) > 1.0e-5)
                angular_changed = true;
        if (expected_contact && angular_changed) ++summary->angular_state_checks;
        if (forward.first_recovered > 0 && !angular_changed)
            fail(summary,
                BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_ANGULAR_STATE,
                index, 1, fixture->seed);
        ++summary->fixture_count;
    }
    return true;
}

static bool run_fallback_atomicity(
    const BallRigid3DRotationFixture3D* fixture,
    BallRigid3DRotationRuntimeStressSummary* summary) {
    RuntimeFixtureBodies3D state;
    if (!initialize_fixture_bodies(fixture, 0.1, &state)) return false;
    const RuntimeFixtureBodies3D before = state;
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&state.bodies[0], state.hulls[0]},
        {&state.bodies[1], state.hulls[1]}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    const BallRigid3DContactCache cache_before = cache;
    BallRigid3DConvexCcdRuntimeConfig config = runtime_config();
    config.maximum_angular_step_rad = 0.25;
    config.fallback_to_endpoint_discrete = false;
    BallRigid3DConvexCcdRuntimeResult result;
    if (ball_rigid3d_convex_ccd_runtime_step(
            refs, 2, &cache, 1, 0.1, &config, &result) ||
        result.failure_kind !=
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_UNHANDLED_FALLBACK ||
        memcmp(&before, &state, sizeof(state)) != 0 ||
        memcmp(&cache_before, &cache, sizeof(cache)) != 0 ||
        !ball_rigid3d_convex_ccd_runtime_result_validate(&result)) return false;
    ++summary->fallback_atomicity_checks;
    ++summary->atomic_diagnostics;
    return true;
}

static bool run_subevent_atomicity(
    BallRigid3DRotationRuntimeStressSummary* summary) {
    BallRigidBody3D bodies[3];
    const BallRigidBodyMaterial3D material =
        ball_rigid_body_material_3d(1.0, 0.0);
    const BallCollisionShape3D wall = ball_collision_shape_3d_box(
        (BallCollisionVec3){0.05,2.0,2.0});
    if (!ball_rigid_body_init_dynamic_3d(&bodies[0], 69901,
            ball_collision_shape_3d_sphere(0.10),
            (BallCollisionVec3){0,0,0}, (BallCollisionVec3){4,0,0}, 1.0,
            material) ||
        !ball_rigid_body_init_static_3d(&bodies[1], 69902, wall,
            (BallCollisionVec3){-1,0,0}, ball_collision_quat3d_identity(),
            material) ||
        !ball_rigid_body_init_static_3d(&bodies[2], 69903, wall,
            (BallCollisionVec3){1,0,0}, ball_collision_quat3d_identity(),
            material)) return false;
    const BallRigidBody3D before[3] = {bodies[0],bodies[1],bodies[2]};
    BallRigid3DConvexCcdResponseBodyRef refs[3] = {
        {&bodies[0],NULL},{&bodies[1],NULL},{&bodies[2],NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    const BallRigid3DContactCache cache_before = cache;
    BallRigid3DConvexCcdRuntimeConfig config = runtime_config();
    config.response.maximum_subevents = 1;
    config.response.solver.restitution = 1.0;
    config.response.solver.restitution_velocity_threshold_mps = 0.0;
    BallRigid3DConvexCcdRuntimeResult result;
    if (ball_rigid3d_convex_ccd_runtime_step(
            refs, 3, &cache, 1, 1.0, &config, &result) ||
        result.failure_kind != BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_CCD_RESPONSE ||
        result.response_failure_kind !=
            BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SUBEVENT_LIMIT ||
        memcmp(before, bodies, sizeof(bodies)) != 0 ||
        memcmp(&cache_before, &cache, sizeof(cache)) != 0 ||
        !ball_rigid3d_convex_ccd_runtime_result_validate(&result)) return false;
    ++summary->subevent_atomicity_checks;
    ++summary->atomic_diagnostics;
    return true;
}

const char* ball_rigid3d_rotation_runtime_stress_failure_stage_name(
    BallRigid3DRotationRuntimeStressFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_NONE: return "none";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_CORPUS: return "corpus";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_BODY_BUILD: return "body_build";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_CAST_CLASSIFY: return "cast_classify";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_RUNTIME: return "runtime";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_RESULT: return "result";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_EXPECTATION: return "expectation";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_CONTAINMENT: return "containment";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_ENERGY: return "energy";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_MOMENTUM: return "momentum";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_ORDER: return "order";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_TRANSLATION: return "translation";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_ANGULAR_STATE: return "angular_state";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_FALLBACK_ATOMICITY: return "fallback_atomicity";
        case BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_SUBEVENT_ATOMICITY: return "subevent_atomicity";
    }
    return "unknown";
}

bool ball_rigid3d_rotation_runtime_stress_audit_run(
    const char* profile_name,
    BallRigid3DRotationRuntimeStressSummary* out_summary) {
    if (out_summary == NULL) return false;
    BallRigid3DRotationRuntimeStressSummary summary = {
        .profile_name = profile_name,
        .seed = 6900,
        .maximum_residual_penetration_fixture = -1,
        .maximum_residual_penetration_frame = -1,
        .first_failure_fixture = -1,
        .first_failure_frame = -1,
        .first_reentry_fixture = -1,
        .first_reentry_frame = -1,
        .first_reentry_variant = -1,
        .first_reentry_contact_fixture = -1,
        .first_reentry_contact_frame = -1,
        .first_reentry_contact_variant = -1,
        .first_runtime_failure_variant = -1
    };
    if (profile_name == NULL || strcmp(profile_name,
            "rotational_ccd_runtime_stress_v1") != 0) {
        fail(&summary, BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_PROFILE,
            -1, -1, 0);
        *out_summary = summary;
        return true;
    }
    BallRigid3DRotationFixtureCorpus3D corpus;
    if (!ball_rigid3d_rotation_fixture_corpus_init(&corpus)) {
        fail(&summary, BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_CORPUS,
            -1, -1, 0);
        *out_summary = summary;
        return true;
    }
    run_corpus(&corpus, &summary);
    if (!run_fallback_atomicity(&corpus.fixtures[0], &summary))
        fail(&summary,
            BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_FALLBACK_ATOMICITY,
            -1, 1, 69900);
    if (!run_subevent_atomicity(&summary))
        fail(&summary,
            BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_SUBEVENT_ATOMICITY,
            -1, 1, 69901);
    *out_summary = summary;
    return true;
}

bool ball_rigid3d_rotation_runtime_stress_summary_validate(
    const BallRigid3DRotationRuntimeStressSummary* summary) {
    return summary != NULL && summary->profile_name != NULL &&
        strcmp(summary->profile_name, "rotational_ccd_runtime_stress_v1") == 0 &&
        summary->seed == 6900 &&
        summary->fixture_count == BALL_RIGID3D_ROTATION_FIXTURE_COUNT &&
        summary->fixture_variants == BALL_RIGID3D_ROTATION_FIXTURE_COUNT *
            ROTATION_RUNTIME_VARIANTS_PER_FIXTURE &&
        summary->frames == BALL_RIGID3D_ROTATION_FIXTURE_COUNT *
            ROTATION_RUNTIME_VARIANTS_PER_FIXTURE *
            ROTATION_RUNTIME_FRAMES_PER_VARIANT &&
        summary->expected_contacts == 9 && summary->expected_no_hits == 5 &&
        summary->ccd_committed_frames == 42 &&
        summary->discrete_no_action_frames == 630 &&
        summary->discrete_fallback_frames == 0 &&
        summary->rotation_guard_frames == 0 && summary->subevents == 60 &&
        summary->interval_rescue_count == 63 &&
        summary->interval_rescue_intervals == 16134 &&
        summary->interval_rescue_queries == 9225 &&
        summary->endpoint_misses_recovered == 3 &&
        summary->reentry_queries == 69 && summary->reentry_contacts == 18 &&
        summary->reentry_sampled_contact_recoveries == 0 &&
        summary->reentry_no_separation == 18 &&
        summary->reentry_no_contact == 33 &&
        summary->reentry_fallbacks == 0 &&
        summary->reentry_separation_samples == 2868 &&
        summary->first_reentry_fixture == 0 &&
        summary->first_reentry_frame == 2 &&
        summary->first_reentry_seed == 6801 &&
        summary->first_reentry_variant == 0 &&
        summary->first_reentry_contact_fixture == 2 &&
        summary->first_reentry_contact_frame == 2 &&
        summary->first_reentry_contact_seed == 6803 &&
        summary->first_reentry_contact_variant == 0 &&
        summary->full_sweep_endpoint_miss_fixtures == 6 &&
        summary->substep_endpoint_miss_contact_fixtures == 6 &&
        summary->orientation_integrations == 138 &&
        summary->constraints == 21 &&
        summary->containment_checks == summary->frames &&
        summary->residual_containment_violations == 21 &&
        summary->containment_budget_violations == 0 &&
        summary->energy_checks == summary->frames &&
        summary->dynamic_momentum_checks == 5 &&
        summary->order_checks == BALL_RIGID3D_ROTATION_FIXTURE_COUNT &&
        summary->common_translation_checks == BALL_RIGID3D_ROTATION_FIXTURE_COUNT &&
        summary->angular_state_checks >= 3 &&
        summary->near_miss_runtime_checks == 5 &&
        summary->post_source_interval_contact_fixtures == 1 &&
        summary->fallback_atomicity_checks == 1 &&
        summary->subevent_atomicity_checks == 1 &&
        summary->atomic_diagnostics == 2 &&
        summary->cast_iteration_fallback_frames == 0 &&
        summary->other_fallback_frames == 0 &&
        summary->maximum_pre_solve_penetration_depth_m <= 0.025 &&
        summary->maximum_residual_penetration_depth_m <= 0.0045 &&
        summary->maximum_containment_budget_excess_m <= 1.0e-12 &&
        summary->maximum_residual_penetration_fixture == 5 &&
        summary->maximum_residual_penetration_frame == 2 &&
        summary->maximum_residual_penetration_seed == 6806 &&
        summary->maximum_collision_energy_growth_j <= 1.0e-5 &&
        summary->maximum_dynamic_momentum_error_kg_mps <= 1.0e-8 &&
        summary->maximum_order_state_error <= 1.0e-8 &&
        summary->maximum_translation_state_error <= 1.0e-8 &&
        summary->maximum_orientation_norm_error <= 1.0e-12 &&
        summary->failures == 0 &&
        summary->first_failure_stage ==
            BALL_RIGID3D_ROTATION_RUNTIME_STRESS_FAILURE_NONE &&
        summary->first_failure_fixture == -1 &&
        summary->first_failure_frame == -1 &&
        summary->first_failure_seed == 0 &&
        summary->first_runtime_failure_variant == -1 &&
        summary->first_runtime_failure_kind ==
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_NONE &&
        summary->first_response_failure_kind ==
            BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_NONE &&
        summary->first_reentry_failure_kind ==
            BALL_RIGID3D_CONVEX_CCD_REENTRY_FAILURE_NONE;
}

bool ball_rigid3d_rotation_runtime_stress_summary_write(
    const BallRigid3DRotationRuntimeStressSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_rotation_runtime_stress profile=%s seed=%u fixtures=%d variants=%d frames=%d expected_contacts=%d expected_no_hits=%d ccd_committed=%d discrete_no_action=%d discrete_fallback=%d rotation_guard=%d subevents=%d interval_rescues=%d rescue_intervals=%d rescue_queries=%d recovered=%d reentry_queries=%d reentry_contacts=%d reentry_sampled_recoveries=%d reentry_no_separation=%d reentry_no_contact=%d reentry_fallbacks=%d reentry_samples=%d first_reentry_fixture=%d first_reentry_frame=%d first_reentry_seed=%u first_reentry_variant=%d first_reentry_contact_fixture=%d first_reentry_contact_frame=%d first_reentry_contact_seed=%u first_reentry_contact_variant=%d full_sweep_endpoint_miss=%d substep_endpoint_miss_contacts=%d orientation_integrations=%d constraints=%d warm=%d containment=%d residual_overlaps=%d containment_budget_violations=%d energy=%d dynamic_momentum=%d order=%d translation=%d angular_state=%d near_miss=%d post_interval_contacts=%d fallback_atomicity=%d subevent_atomicity=%d atomic=%d cast_iteration_fallback=%d other_fallback=%d max_pre_solve_penetration=%.12gm max_residual_penetration=%.12gm max_containment_budget_excess=%.12gm max_residual_fixture=%d max_residual_frame=%d max_residual_seed=%u max_energy_growth=%.12gJ max_momentum_error=%.12gkg_mps max_order_error=%.12g max_translation_error=%.12g max_orientation_norm_error=%.12g failures=%d first_stage=%s first_fixture=%d first_frame=%d first_seed=%u runtime_variant=%d runtime_failure=%s response_failure=%s reentry_failure=%s\n",
        summary->profile_name != NULL ? summary->profile_name : "none",
        summary->seed, summary->fixture_count, summary->fixture_variants,
        summary->frames, summary->expected_contacts,
        summary->expected_no_hits, summary->ccd_committed_frames,
        summary->discrete_no_action_frames, summary->discrete_fallback_frames,
        summary->rotation_guard_frames, summary->subevents,
        summary->interval_rescue_count, summary->interval_rescue_intervals,
        summary->interval_rescue_queries,
        summary->endpoint_misses_recovered,
        summary->reentry_queries, summary->reentry_contacts,
        summary->reentry_sampled_contact_recoveries,
        summary->reentry_no_separation, summary->reentry_no_contact,
        summary->reentry_fallbacks, summary->reentry_separation_samples,
        summary->first_reentry_fixture, summary->first_reentry_frame,
        summary->first_reentry_seed, summary->first_reentry_variant,
        summary->first_reentry_contact_fixture,
        summary->first_reentry_contact_frame,
        summary->first_reentry_contact_seed,
        summary->first_reentry_contact_variant,
        summary->full_sweep_endpoint_miss_fixtures,
        summary->substep_endpoint_miss_contact_fixtures,
        summary->orientation_integrations, summary->constraints,
        summary->warm_started_points, summary->containment_checks,
        summary->residual_containment_violations,
        summary->containment_budget_violations,
        summary->energy_checks, summary->dynamic_momentum_checks,
        summary->order_checks, summary->common_translation_checks,
        summary->angular_state_checks, summary->near_miss_runtime_checks,
        summary->post_source_interval_contact_fixtures,
        summary->fallback_atomicity_checks, summary->subevent_atomicity_checks,
        summary->atomic_diagnostics,
        summary->cast_iteration_fallback_frames,
        summary->other_fallback_frames,
        summary->maximum_pre_solve_penetration_depth_m,
        summary->maximum_residual_penetration_depth_m,
        summary->maximum_containment_budget_excess_m,
        summary->maximum_residual_penetration_fixture,
        summary->maximum_residual_penetration_frame,
        summary->maximum_residual_penetration_seed,
        summary->maximum_collision_energy_growth_j,
        summary->maximum_dynamic_momentum_error_kg_mps,
        summary->maximum_order_state_error,
        summary->maximum_translation_state_error,
        summary->maximum_orientation_norm_error, summary->failures,
        ball_rigid3d_rotation_runtime_stress_failure_stage_name(
            summary->first_failure_stage), summary->first_failure_fixture,
        summary->first_failure_frame, summary->first_failure_seed,
        summary->first_runtime_failure_variant,
        ball_rigid3d_convex_ccd_runtime_failure_name(
            summary->first_runtime_failure_kind),
        ball_rigid3d_convex_ccd_response_failure_name(
            summary->first_response_failure_kind),
        ball_rigid3d_convex_ccd_reentry_failure_name(
            summary->first_reentry_failure_kind));
    return written >= 0 && (size_t)written < buffer_size;
}
