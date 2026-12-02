#include "physics/rigid3d/rigid_convex_ccd_response_audit_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_response_3d.h"
#include "physics/rigid3d/rigid_convex_body_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    FIXTURE_CENTRAL_WALL = 0,
    FIXTURE_BOX_WALL,
    FIXTURE_HULL_WALL,
    FIXTURE_DYNAMIC_PAIR,
    FIXTURE_MULTI_EVENT,
    FIXTURE_NO_ACTION,
    FIXTURE_FALLBACK,
    FIXTURE_SUBEVENT_LIMIT,
    FIXTURE_INVALID
};

static bool profile_supported(const char* profile) {
    return profile != NULL && strcmp(profile, "convex_ccd_response_v1") == 0;
}

static void fail_summary(BallRigid3DConvexCcdResponseAuditSummary* summary,
    const char* stage, int fixture) {
    ++summary->failures;
    if (summary->first_fixture < 0) {
        summary->first_failure_stage = stage;
        summary->first_fixture = fixture;
    }
}

static BallRigidBodyMaterial3D material(double restitution) {
    return ball_rigid_body_material_3d(restitution, 0.0);
}

static bool dynamic_sphere(BallRigidBody3D* body, int id, double x,
    double velocity_x, double radius, double mass) {
    return ball_rigid_body_init_dynamic_3d(body, id,
        ball_collision_shape_3d_sphere(radius),
        ball_collision_vec3(x, 0.0, 0.0),
        ball_collision_vec3(velocity_x, 0.0, 0.0), mass, material(1.0));
}

static bool static_wall(BallRigidBody3D* body, int id, double x) {
    return ball_rigid_body_init_static_3d(body, id,
        ball_collision_shape_3d_box(ball_collision_vec3(0.05, 2.0, 2.0)),
        ball_collision_vec3(x, 0.0, 0.0), ball_collision_quat3d_identity(),
        material(1.0));
}

static double vec_error(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_length(
        ball_collision_geometry_vec3_sub(a, b));
}

static double body_state_error(const BallRigidBody3D* a, const BallRigidBody3D* b) {
    double error = vec_error(a->position_m, b->position_m);
    error = fmax(error, vec_error(a->velocity_mps, b->velocity_mps));
    error = fmax(error, vec_error(a->angular_velocity_radps, b->angular_velocity_radps));
    error = fmax(error, fabs(a->orientation.w - b->orientation.w));
    error = fmax(error, fabs(a->orientation.x - b->orientation.x));
    error = fmax(error, fabs(a->orientation.y - b->orientation.y));
    error = fmax(error, fabs(a->orientation.z - b->orientation.z));
    return error;
}

static const BallRigidBody3D* body_by_id(
    const BallRigidBody3D* bodies, int count, int id) {
    for (int i = 0; i < count; ++i) if (bodies[i].id == id) return &bodies[i];
    return NULL;
}

static void aggregate(BallRigid3DConvexCcdResponseAuditSummary* summary,
    const BallRigid3DConvexCcdResponseResult* result) {
    ++summary->runs;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_RESPONSE_COMMITTED)
        ++summary->committed_runs;
    summary->total_subevents += result->subevents_processed;
    summary->total_shadow_queries += result->shadow_world_queries;
    summary->total_pair_queries += result->shadow_pair_queries;
    summary->endpoint_misses_recovered += result->endpoint_misses_recovered;
    summary->nonclosing_initial_skips += result->nonclosing_initial_contacts_skipped;
    summary->orientation_integrations += result->orientation_integrations;
    summary->orientation_integrations_deferred +=
        result->orientation_integrations_deferred;
    if (result->kinetic_energy_delta_j > summary->maximum_energy_growth_j)
        summary->maximum_energy_growth_j = result->kinetic_energy_delta_j;
}

static bool run_central_wall(BallRigid3DConvexCcdResponseAuditSummary* summary) {
    BallRigidBody3D bodies[2];
    if (!dynamic_sphere(&bodies[0], 2001, -2.0, 4.0, 0.25, 1.0) ||
        !static_wall(&bodies[1], 2002, 0.0)) return false;
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&bodies[0], NULL}, {&bodies[1], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexCcdResponseConfig config =
        ball_rigid3d_convex_ccd_response_default_config();
    config.solver.restitution = 0.0;
    config.solver.restitution_velocity_threshold_mps = 0.0;
    BallRigid3DConvexCcdResponseResult result;
    if (!ball_rigid3d_convex_ccd_response_step(
            refs, 2, &cache, 1, 1.0, &config, &result)) return false;
    aggregate(summary, &result);
    const double penetration = fmax(0.0, bodies[0].position_m.x + 0.25 - (-0.05));
    if (penetration > summary->maximum_boundary_penetration_m)
        summary->maximum_boundary_penetration_m = penetration;
    if (result.kind != BALL_RIGID3D_CONVEX_CCD_RESPONSE_COMMITTED ||
        result.subevents_processed != 1 || result.endpoint_misses_recovered < 1 ||
        fabs(bodies[0].velocity_mps.x) > 1.0e-8 || penetration > 1.0e-5)
        return false;
    ++summary->central_impact_checks;
    return true;
}

static bool run_box_wall(BallRigid3DConvexCcdResponseAuditSummary* summary) {
    BallRigidBody3D bodies[2];
    if (!ball_rigid_body_init_dynamic_3d(&bodies[0], 2051,
            ball_collision_shape_3d_box(ball_collision_vec3(0.25, 0.30, 0.20)),
            ball_collision_vec3(-2.0, 0.0, 0.0),
            ball_collision_vec3(4.0, 0.0, 0.0), 1.0, material(0.0)) ||
        !static_wall(&bodies[1], 2052, 0.0)) return false;
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&bodies[0], NULL}, {&bodies[1], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexCcdResponseConfig config =
        ball_rigid3d_convex_ccd_response_default_config();
    config.solver.restitution = 0.0;
    config.solver.restitution_velocity_threshold_mps = 0.0;
    BallRigid3DConvexCcdResponseResult result;
    if (!ball_rigid3d_convex_ccd_response_step(
            refs, 2, &cache, 11, 1.0, &config, &result)) return false;
    aggregate(summary, &result);
    if (result.kind != BALL_RIGID3D_CONVEX_CCD_RESPONSE_COMMITTED ||
        result.subevents_processed != 1 || result.manifold_points_solved < 2 ||
        fabs(bodies[0].velocity_mps.x) > 1.0e-7 ||
        bodies[0].position_m.x > -0.29999) return false;
    ++summary->box_impact_checks;
    return true;
}

static bool run_hull_wall(BallRigid3DConvexCcdResponseAuditSummary* summary) {
    BallCollisionConvexHull3D hull;
    BallRigid3DConvexBody convex;
    BallRigidBody3D wall;
    if (!ball_collision_convex_hull_3d_beveled_box_fixture(&hull) ||
        !ball_rigid3d_convex_body_init_dynamic(&convex, 2061, &hull,
            ball_collision_vec3(-2.0, 0.0, 0.0),
            ball_collision_vec3(4.0, 0.0, 0.0), 1.0, material(0.0)) ||
        !static_wall(&wall, 2062, 0.0)) return false;
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&convex.body, &hull}, {&wall, NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexCcdResponseConfig config =
        ball_rigid3d_convex_ccd_response_default_config();
    config.solver.restitution = 0.0;
    config.solver.restitution_velocity_threshold_mps = 0.0;
    BallRigid3DConvexCcdResponseResult result;
    if (!ball_rigid3d_convex_ccd_response_step(
            refs, 2, &cache, 12, 1.0, &config, &result)) return false;
    aggregate(summary, &result);
    BallGjkShape3D hull_shape, wall_shape;
    BallConvexPenetrationResult3D final_penetration;
    if (!ball_rigid3d_body_gjk_shape(&convex.body, &hull, &hull_shape) ||
        !ball_rigid3d_body_gjk_shape(&wall, NULL, &wall_shape) ||
        !ball_convex_penetration_3d(
            &hull_shape, &wall_shape, 40, &final_penetration) ||
        !ball_convex_penetration_result_3d_validate(&final_penetration) ||
        final_penetration.kind == BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT)
        return false;
    const double penetration = final_penetration.kind ==
            BALL_CONVEX_PENETRATION_3D_OVERLAP
        ? final_penetration.penetration_depth_m : 0.0;
    if (penetration > summary->maximum_boundary_penetration_m)
        summary->maximum_boundary_penetration_m = penetration;
    if (result.kind != BALL_RIGID3D_CONVEX_CCD_RESPONSE_COMMITTED ||
        result.subevents_processed < 1 ||
        result.subevents_processed > config.maximum_subevents ||
        result.manifold_points_solved < result.subevents_processed ||
        result.response_constraints != result.subevents_processed ||
        result.reentry_queries < 1 || result.reentry_contacts < 1 ||
        result.reentry_fallbacks != 0 || penetration > 1.0e-5 ||
        !ball_rigid3d_convex_body_validate(&convex)) {
        fprintf(stderr,
            "ccd_response_audit hull_wall kind=%s failure=%s subevents=%d points=%d constraints=%d reentry_queries=%d reentry_contacts=%d reentry_no_separation=%d reentry_no_contact=%d reentry_fallbacks=%d penetration=%.12g body_valid=%d\n",
            ball_rigid3d_convex_ccd_response_kind_name(result.kind),
            ball_rigid3d_convex_ccd_response_failure_name(result.failure_kind),
            result.subevents_processed, result.manifold_points_solved,
            result.response_constraints, result.reentry_queries,
            result.reentry_contacts, result.reentry_no_separation,
            result.reentry_no_contact, result.reentry_fallbacks,
            penetration,
            ball_rigid3d_convex_body_validate(&convex) ? 1 : 0);
        return false;
    }
    ++summary->hull_impact_checks;
    return true;
}

static bool run_dynamic_pair_once(BallRigidBody3D* output,
    BallRigid3DConvexCcdResponseResult* out_result, bool reversed) {
    BallRigidBody3D bodies[2];
    if (!dynamic_sphere(&bodies[0], 2101, -1.0, 2.0, 0.25, 1.0) ||
        !dynamic_sphere(&bodies[1], 2102, 1.0, -2.0, 0.25, 1.0)) return false;
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&bodies[reversed ? 1 : 0], NULL},
        {&bodies[reversed ? 0 : 1], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexCcdResponseConfig config =
        ball_rigid3d_convex_ccd_response_default_config();
    config.solver.restitution = 1.0;
    config.solver.restitution_velocity_threshold_mps = 0.0;
    config.maximum_kinetic_energy_growth_j = 1.0e-6;
    if (!ball_rigid3d_convex_ccd_response_step(
            refs, 2, &cache, 2, 1.0, &config, out_result)) return false;
    output[0] = bodies[0];
    output[1] = bodies[1];
    return true;
}

static bool run_dynamic_pair(BallRigid3DConvexCcdResponseAuditSummary* summary) {
    BallRigidBody3D forward[2], reversed[2];
    BallRigid3DConvexCcdResponseResult a, b;
    if (!run_dynamic_pair_once(forward, &a, false) ||
        !run_dynamic_pair_once(reversed, &b, true)) return false;
    aggregate(summary, &a);
    aggregate(summary, &b);
    const double momentum_error = vec_error(
        a.initial_linear_momentum_kg_mps, a.final_linear_momentum_kg_mps);
    if (momentum_error > summary->maximum_dynamic_pair_momentum_error_kg_mps)
        summary->maximum_dynamic_pair_momentum_error_kg_mps = momentum_error;
    double order_error = 0.0;
    for (int id = 2101; id <= 2102; ++id) {
        const BallRigidBody3D* first = body_by_id(forward, 2, id);
        const BallRigidBody3D* second = body_by_id(reversed, 2, id);
        if (first == NULL || second == NULL) return false;
        order_error = fmax(order_error, body_state_error(first, second));
    }
    if (order_error > summary->maximum_order_state_error)
        summary->maximum_order_state_error = order_error;
    if (a.kind != BALL_RIGID3D_CONVEX_CCD_RESPONSE_COMMITTED ||
        b.kind != BALL_RIGID3D_CONVEX_CCD_RESPONSE_COMMITTED ||
        momentum_error > 1.0e-9 || order_error > 1.0e-9 ||
        fabs(forward[0].velocity_mps.x + 2.0) > 1.0e-6 ||
        fabs(forward[1].velocity_mps.x - 2.0) > 1.0e-6) return false;
    ++summary->dynamic_pair_checks;
    ++summary->registration_order_checks;
    return true;
}

static bool init_multi_event(BallRigidBody3D* bodies) {
    return dynamic_sphere(&bodies[0], 2201, 0.0, 4.0, 0.10, 1.0) &&
        static_wall(&bodies[1], 2202, -1.0) &&
        static_wall(&bodies[2], 2203, 1.0);
}

static bool run_multi_event(BallRigid3DConvexCcdResponseAuditSummary* summary) {
    BallRigidBody3D bodies[3];
    if (!init_multi_event(bodies)) return false;
    BallRigid3DConvexCcdResponseBodyRef refs[3] = {
        {&bodies[0], NULL}, {&bodies[1], NULL}, {&bodies[2], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexCcdResponseConfig config =
        ball_rigid3d_convex_ccd_response_default_config();
    config.solver.restitution = 1.0;
    config.solver.restitution_velocity_threshold_mps = 0.0;
    config.maximum_kinetic_energy_growth_j = 1.0e-6;
    BallRigid3DConvexCcdResponseResult result;
    if (!ball_rigid3d_convex_ccd_response_step(
            refs, 3, &cache, 3, 1.0, &config, &result)) return false;
    aggregate(summary, &result);
    const double right_penetration = fmax(0.0, bodies[0].position_m.x + 0.10 - 0.95);
    const double left_penetration = fmax(0.0, -0.95 - (bodies[0].position_m.x - 0.10));
    const double penetration = fmax(left_penetration, right_penetration);
    if (penetration > summary->maximum_boundary_penetration_m)
        summary->maximum_boundary_penetration_m = penetration;
    if (result.kind != BALL_RIGID3D_CONVEX_CCD_RESPONSE_COMMITTED ||
        result.subevents_processed != 2 || result.shadow_world_queries < 3 ||
        result.nonclosing_initial_contacts_skipped < 1 || penetration > 1.0e-5)
        return false;
    ++summary->multievent_checks;
    return true;
}

static bool run_no_action(BallRigid3DConvexCcdResponseAuditSummary* summary) {
    BallRigidBody3D bodies[2];
    if (!dynamic_sphere(&bodies[0], 2301, -2.0, 0.5, 0.25, 1.0) ||
        !static_wall(&bodies[1], 2302, 0.0)) return false;
    const BallRigidBody3D before[2] = {bodies[0], bodies[1]};
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {{&bodies[0], NULL}, {&bodies[1], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    const BallRigid3DContactCache cache_before = cache;
    const BallRigid3DConvexCcdResponseConfig config =
        ball_rigid3d_convex_ccd_response_default_config();
    BallRigid3DConvexCcdResponseResult result;
    if (!ball_rigid3d_convex_ccd_response_step(
            refs, 2, &cache, 4, 1.0, &config, &result)) return false;
    aggregate(summary, &result);
    if (result.kind != BALL_RIGID3D_CONVEX_CCD_RESPONSE_NO_ACTION ||
        memcmp(before, bodies, sizeof(bodies)) != 0 ||
        memcmp(&cache_before, &cache, sizeof(cache)) != 0) return false;
    ++summary->no_action_checks;
    return true;
}

static bool run_fallback(BallRigid3DConvexCcdResponseAuditSummary* summary) {
    BallRigidBody3D bodies[2];
    if (!dynamic_sphere(&bodies[0], 2351, -2.0, 4.0, 0.25, 1.0) ||
        !static_wall(&bodies[1], 2352, 0.0)) return false;
    const BallRigidBody3D before[2] = {bodies[0], bodies[1]};
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&bodies[0], NULL}, {&bodies[1], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    const BallRigid3DContactCache cache_before = cache;
    BallRigid3DConvexCcdResponseConfig config =
        ball_rigid3d_convex_ccd_response_default_config();
    config.shadow.pair.initial_manifold_probe_fraction = 1.0e-15;
    config.shadow.pair.maximum_manifold_probe_fraction = 1.0e-15;
    BallRigid3DConvexCcdResponseResult result;
    if (!ball_rigid3d_convex_ccd_response_step(
            refs, 2, &cache, 13, 1.0, &config, &result)) return false;
    aggregate(summary, &result);
    if (result.kind != BALL_RIGID3D_CONVEX_CCD_RESPONSE_FALLBACK ||
        result.fallback_kind !=
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_EXHAUSTED ||
        result.shadow_world_queries != 1 || result.shadow_pair_queries != 1 ||
        memcmp(before, bodies, sizeof(bodies)) != 0 ||
        memcmp(&cache_before, &cache, sizeof(cache)) != 0) return false;
    ++summary->fallback_checks;
    ++summary->atomic_diagnostics;
    return true;
}

static bool run_subevent_limit(BallRigid3DConvexCcdResponseAuditSummary* summary) {
    BallRigidBody3D bodies[3];
    if (!init_multi_event(bodies)) return false;
    const BallRigidBody3D before[3] = {bodies[0], bodies[1], bodies[2]};
    BallRigid3DConvexCcdResponseBodyRef refs[3] = {
        {&bodies[0], NULL}, {&bodies[1], NULL}, {&bodies[2], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    const BallRigid3DContactCache cache_before = cache;
    BallRigid3DConvexCcdResponseConfig config =
        ball_rigid3d_convex_ccd_response_default_config();
    config.solver.restitution = 1.0;
    config.solver.restitution_velocity_threshold_mps = 0.0;
    config.maximum_subevents = 1;
    config.maximum_kinetic_energy_growth_j = 1.0e-6;
    BallRigid3DConvexCcdResponseResult result;
    if (ball_rigid3d_convex_ccd_response_step(
            refs, 3, &cache, 5, 1.0, &config, &result) ||
        result.failure_kind != BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_SUBEVENT_LIMIT ||
        result.failed_body_a_id != 2201 || result.failed_body_b_id != 2202 ||
        !ball_rigid3d_convex_ccd_response_result_validate(&result) ||
        memcmp(before, bodies, sizeof(bodies)) != 0 ||
        memcmp(&cache_before, &cache, sizeof(cache)) != 0) return false;
    ++summary->subevent_limit_checks;
    ++summary->atomic_diagnostics;
    return true;
}

static bool invalid_case_ok(BallRigid3DConvexCcdResponseResult* result,
    BallRigid3DConvexCcdResponseFailure expected) {
    return result->failure_kind == expected &&
        ball_rigid3d_convex_ccd_response_result_validate(result);
}

static bool run_invalids(BallRigid3DConvexCcdResponseAuditSummary* summary) {
    BallRigidBody3D bodies[2];
    if (!dynamic_sphere(&bodies[0], 2401, -2.0, 4.0, 0.25, 1.0) ||
        !static_wall(&bodies[1], 2402, 0.0)) return false;
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {{&bodies[0], NULL}, {&bodies[1], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexCcdResponseConfig config =
        ball_rigid3d_convex_ccd_response_default_config();
    BallRigid3DConvexCcdResponseResult result;
    int passed = 0;
    if (!ball_rigid3d_convex_ccd_response_step(NULL, 2, &cache, 6, 1.0, &config, &result) &&
        invalid_case_ok(&result, BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_INVALID_ARGUMENT)) ++passed;
    if (!ball_rigid3d_convex_ccd_response_step(refs, 2, &cache, 6, 0.0, &config, &result) &&
        invalid_case_ok(&result, BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_INVALID_ARGUMENT)) ++passed;
    if (!ball_rigid3d_convex_ccd_response_step(refs, 1, &cache, 6, 1.0, &config, &result) &&
        invalid_case_ok(&result, BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_BODY_COUNT)) ++passed;
    BallRigid3DConvexCcdResponseBodyRef duplicate[2] = {{&bodies[0], NULL}, {&bodies[0], NULL}};
    if (!ball_rigid3d_convex_ccd_response_step(duplicate, 2, &cache, 6, 1.0, &config, &result) &&
        invalid_case_ok(&result, BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_DUPLICATE_BODY_ID)) ++passed;
    BallRigid3DConvexCcdResponseConfig bad_config = config;
    bad_config.maximum_subevents = 0;
    if (!ball_rigid3d_convex_ccd_response_step(refs, 2, &cache, 6, 1.0, &bad_config, &result) &&
        invalid_case_ok(&result, BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_INVALID_CONFIG)) ++passed;
    BallRigid3DContactCache bad_cache = cache;
    bad_cache.ttl_frames = 0;
    if (!ball_rigid3d_convex_ccd_response_step(refs, 2, &bad_cache, 6, 1.0, &config, &result) &&
        invalid_case_ok(&result, BALL_RIGID3D_CONVEX_CCD_RESPONSE_FAILURE_CACHE)) ++passed;
    summary->invalid_injections += passed;
    summary->atomic_diagnostics += passed;
    return passed == 6;
}

bool ball_rigid3d_convex_ccd_response_audit_run(
    const char* profile_name,
    BallRigid3DConvexCcdResponseAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    BallRigid3DConvexCcdResponseAuditSummary summary = {
        .profile_name = profile_name,
        .first_failure_stage = "none",
        .first_fixture = -1,
    };
    if (!profile_supported(profile_name)) {
        fail_summary(&summary, "profile", -1);
        *out_summary = summary;
        return true;
    }
    if (!run_central_wall(&summary)) fail_summary(&summary, "central_wall", FIXTURE_CENTRAL_WALL);
    if (!run_box_wall(&summary)) fail_summary(&summary, "box_wall", FIXTURE_BOX_WALL);
    if (!run_hull_wall(&summary)) fail_summary(&summary, "hull_wall", FIXTURE_HULL_WALL);
    if (!run_dynamic_pair(&summary)) fail_summary(&summary, "dynamic_pair", FIXTURE_DYNAMIC_PAIR);
    if (!run_multi_event(&summary)) fail_summary(&summary, "multi_event", FIXTURE_MULTI_EVENT);
    if (!run_no_action(&summary)) fail_summary(&summary, "no_action", FIXTURE_NO_ACTION);
    if (!run_fallback(&summary)) fail_summary(&summary, "fallback", FIXTURE_FALLBACK);
    if (!run_subevent_limit(&summary)) fail_summary(&summary, "subevent_limit", FIXTURE_SUBEVENT_LIMIT);
    if (!run_invalids(&summary)) fail_summary(&summary, "invalid", FIXTURE_INVALID);
    *out_summary = summary;
    return true;
}

bool ball_rigid3d_convex_ccd_response_audit_summary_validate(
    const BallRigid3DConvexCcdResponseAuditSummary* summary) {
    return summary != NULL && profile_supported(summary->profile_name) &&
        summary->runs == 8 && summary->committed_runs == 6 &&
        summary->central_impact_checks == 1 && summary->dynamic_pair_checks == 1 &&
        summary->box_impact_checks == 1 && summary->hull_impact_checks == 1 &&
        summary->registration_order_checks == 1 && summary->multievent_checks == 1 &&
        summary->no_action_checks == 1 && summary->fallback_checks == 1 &&
        summary->subevent_limit_checks == 1 && summary->invalid_injections == 6 &&
        summary->atomic_diagnostics == 8 &&
        summary->total_subevents == 11 && summary->total_shadow_queries == 19 &&
        summary->total_pair_queries == 22 &&
        summary->endpoint_misses_recovered == 7 &&
        summary->nonclosing_initial_skips == 6 &&
        summary->orientation_integrations == 3 &&
        summary->orientation_integrations_deferred == 0 &&
        isfinite(summary->maximum_energy_growth_j) &&
        summary->maximum_energy_growth_j <= 1.0e-6 &&
        isfinite(summary->maximum_dynamic_pair_momentum_error_kg_mps) &&
        summary->maximum_dynamic_pair_momentum_error_kg_mps <= 1.0e-9 &&
        isfinite(summary->maximum_order_state_error) &&
        summary->maximum_order_state_error <= 1.0e-9 &&
        isfinite(summary->maximum_boundary_penetration_m) &&
        summary->maximum_boundary_penetration_m <= 1.0e-5 &&
        summary->failures == 0 && summary->first_fixture == -1 &&
        strcmp(summary->first_failure_stage, "none") == 0;
}

bool ball_rigid3d_convex_ccd_response_audit_summary_write(
    const BallRigid3DConvexCcdResponseAuditSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_ccd_response profile=%s runs=%d committed=%d central=%d box=%d hull=%d dynamic_pair=%d order=%d multievent=%d no_action=%d fallback=%d subevent_limit=%d invalid=%d atomic=%d subevents=%d shadow_queries=%d pair_queries=%d recovered=%d nonclosing_skips=%d orientation_integrations=%d orientation_deferred=%d max_energy_growth=%.12gJ max_momentum_error=%.12gkg_mps max_order_error=%.12g max_boundary_penetration=%.12gm failures=%d first_stage=%s first_fixture=%d\n",
        summary->profile_name != NULL ? summary->profile_name : "null",
        summary->runs, summary->committed_runs, summary->central_impact_checks,
        summary->box_impact_checks, summary->hull_impact_checks,
        summary->dynamic_pair_checks, summary->registration_order_checks,
        summary->multievent_checks, summary->no_action_checks,
        summary->fallback_checks,
        summary->subevent_limit_checks, summary->invalid_injections,
        summary->atomic_diagnostics, summary->total_subevents,
        summary->total_shadow_queries, summary->total_pair_queries,
        summary->endpoint_misses_recovered, summary->nonclosing_initial_skips,
        summary->orientation_integrations,
        summary->orientation_integrations_deferred,
        summary->maximum_energy_growth_j,
        summary->maximum_dynamic_pair_momentum_error_kg_mps,
        summary->maximum_order_state_error, summary->maximum_boundary_penetration_m,
        summary->failures,
        summary->first_failure_stage != NULL ? summary->first_failure_stage : "null",
        summary->first_fixture);
    return written >= 0 && (size_t)written < buffer_size;
}
