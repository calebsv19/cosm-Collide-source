#include "physics/rigid3d/rigid_convex_ccd_runtime_audit_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_convex_body_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_runtime_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    FIXTURE_HIGH_SPEED_WALL = 0,
    FIXTURE_WEDGE,
    FIXTURE_MULTI_EVENT,
    FIXTURE_GRAVITY_RESTING,
    FIXTURE_ORDER,
    FIXTURE_FALLBACK,
    FIXTURE_ROTATIONAL_SWEEP,
    FIXTURE_ROTATION_GUARD,
    FIXTURE_FRAME_ORDER,
    FIXTURE_INVALID
};

static bool supported_profile(const char* profile) {
    return profile != NULL && (strcmp(profile, "convex_ccd_runtime_v1") == 0 ||
        strcmp(profile, "convex_ccd_runtime_z_up_v2") == 0);
}

static BallCollisionVec3 map_vec(BallCollisionVec3 value) {
    return ball_collision_vec3(value.x, -value.z, value.y);
}

static BallCollisionVec3 map_half(BallCollisionVec3 value) {
    return ball_collision_vec3(value.x, value.z, value.y);
}

static bool map_hull(BallCollisionConvexHull3D* hull) {
    BallCollisionVec3 vertices[BALL_COLLISION_CONVEX_HULL_3D_MAX_VERTICES];
    BallCollisionConvexHullFace3D faces[BALL_COLLISION_CONVEX_HULL_3D_MAX_FACES];
    for (int i = 0; i < hull->vertex_count; ++i)
        vertices[i] = map_vec(hull->local_vertices[i]);
    for (int i = 0; i < hull->face_count; ++i) {
        faces[i] = hull->faces[i];
        faces[i].outward_normal = map_vec(faces[i].outward_normal);
    }
    BallCollisionConvexHull3D mapped;
    if (!ball_collision_convex_hull_3d_init(&mapped, hull->name, vertices,
            hull->vertex_count, faces, hull->face_count)) return false;
    *hull = mapped;
    return true;
}

static void fail_summary(
    BallRigid3DConvexCcdRuntimeAuditSummary* summary,
    const char* stage,
    int fixture,
    int frame) {
    ++summary->failures;
    if (summary->first_fixture < 0) {
        summary->first_failure_stage = stage;
        summary->first_fixture = fixture;
        summary->first_frame = frame;
    }
}

static BallRigidBodyMaterial3D material(double restitution, double friction) {
    return ball_rigid_body_material_3d(restitution, friction);
}

static bool dynamic_sphere(
    BallRigidBody3D* body,
    int id,
    BallCollisionVec3 position,
    BallCollisionVec3 velocity,
    double radius,
    double restitution,
    bool z_up) {
    if (z_up) {
        position = map_vec(position);
        velocity = map_vec(velocity);
    }
    return ball_rigid_body_init_dynamic_3d(body, id,
        ball_collision_shape_3d_sphere(radius), position, velocity, 1.0,
        material(restitution, 0.35));
}

static bool static_wall(BallRigidBody3D* body, int id, double x, bool z_up) {
    BallCollisionVec3 half = ball_collision_vec3(0.05, 2.0, 2.0);
    BallCollisionVec3 position = ball_collision_vec3(x, 0.0, 0.0);
    if (z_up) {
        half = map_half(half);
        position = map_vec(position);
    }
    return ball_rigid_body_init_static_3d(body, id,
        ball_collision_shape_3d_box(half), position, ball_collision_quat3d_identity(),
        material(1.0, 0.4));
}

static bool static_floor(BallRigidBody3D* body, int id, bool z_up) {
    BallCollisionVec3 half = ball_collision_vec3(2.0, 0.05, 2.0);
    BallCollisionVec3 position = ball_collision_vec3(0.0, -0.05, 0.0);
    if (z_up) {
        half = map_half(half);
        position = map_vec(position);
    }
    return ball_rigid_body_init_static_3d(body, id,
        ball_collision_shape_3d_box(half), position, ball_collision_quat3d_identity(),
        material(0.0, 0.7));
}

static double vec_error(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_length(
        ball_collision_geometry_vec3_sub(a, b));
}

static double body_error(const BallRigidBody3D* a, const BallRigidBody3D* b) {
    double result = vec_error(a->position_m, b->position_m);
    result = fmax(result, vec_error(a->velocity_mps, b->velocity_mps));
    result = fmax(result, vec_error(
        a->angular_velocity_radps, b->angular_velocity_radps));
    result = fmax(result, fabs(a->orientation.w - b->orientation.w));
    result = fmax(result, fabs(a->orientation.x - b->orientation.x));
    result = fmax(result, fabs(a->orientation.y - b->orientation.y));
    result = fmax(result, fabs(a->orientation.z - b->orientation.z));
    return result;
}

static const BallRigidBody3D* body_with_id(
    const BallRigidBody3D* bodies, int count, int id) {
    for (int i = 0; i < count; ++i)
        if (bodies[i].id == id) return &bodies[i];
    return NULL;
}

static void aggregate(
    BallRigid3DConvexCcdRuntimeAuditSummary* summary,
    const BallRigid3DConvexCcdRuntimeResult* result) {
    ++summary->frames;
    if (result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_CCD_COMMITTED)
        ++summary->ccd_committed_frames;
    else if (result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_NO_ACTION)
        ++summary->discrete_no_action_frames;
    else if (result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_FALLBACK)
        ++summary->discrete_fallback_frames;
    else if (result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_ROTATION_GUARD)
        ++summary->discrete_rotation_guard_frames;
    else if (result->kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_DISABLED)
        ++summary->discrete_disabled_frames;
    summary->ccd_subevents += result->ccd_subevents;
    summary->reentry_sampled_contact_recoveries +=
        result->reentry_sampled_contact_recoveries;
    summary->endpoint_misses_recovered += result->endpoint_misses_recovered;
    summary->orientation_integrations += result->orientation_body_count;
    summary->discrete_constraints += result->discrete_constraints;
    summary->warm_started_points += result->warm_started_points;
    if (result->collision_energy_delta_j >
        summary->maximum_collision_energy_growth_j)
        summary->maximum_collision_energy_growth_j =
            result->collision_energy_delta_j;
}

static BallRigid3DConvexCcdRuntimeConfig no_gravity_config(void) {
    BallRigid3DConvexCcdRuntimeConfig config =
        ball_rigid3d_convex_ccd_runtime_default_config();
    config.enable_gravity = false;
    config.response.solver.restitution_velocity_threshold_mps = 0.0;
    config.maximum_collision_energy_growth_j = 1.0e-5;
    config.response.maximum_kinetic_energy_growth_j = 1.0e-5;
    return config;
}

static bool run_high_speed_wall(
    BallRigid3DConvexCcdRuntimeAuditSummary* summary, bool z_up) {
    BallRigidBody3D ccd_bodies[2];
    BallRigidBody3D discrete_bodies[2];
    if (!dynamic_sphere(&ccd_bodies[0], 3101,
            ball_collision_vec3(-2.0, 0.0, 0.0),
            ball_collision_vec3(30.0, 0.0, 0.0), 0.20, 1.0, z_up) ||
        !static_wall(&ccd_bodies[1], 3102, 0.0, z_up)) return false;
    discrete_bodies[0] = ccd_bodies[0];
    discrete_bodies[1] = ccd_bodies[1];
    BallRigid3DConvexCcdResponseBodyRef ccd_refs[2] = {
        {&ccd_bodies[0], NULL}, {&ccd_bodies[1], NULL}};
    BallRigid3DConvexCcdResponseBodyRef discrete_refs[2] = {
        {&discrete_bodies[0], NULL}, {&discrete_bodies[1], NULL}};
    BallRigid3DContactCache ccd_cache;
    BallRigid3DContactCache discrete_cache;
    ball_rigid3d_contact_cache_init(&ccd_cache);
    ball_rigid3d_contact_cache_init(&discrete_cache);
    BallRigid3DConvexCcdRuntimeConfig ccd_config = no_gravity_config();
    BallRigid3DConvexCcdRuntimeConfig discrete_config = ccd_config;
    discrete_config.enable_ccd = false;
    bool ccd_hit = false;
    for (int frame = 1; frame <= 12; ++frame) {
        BallRigid3DConvexCcdRuntimeResult result;
        if (!ball_rigid3d_convex_ccd_runtime_step(
                ccd_refs, 2, &ccd_cache, (unsigned long)frame, 0.1,
                &ccd_config, &result)) return false;
        aggregate(summary, &result);
        if (result.kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_CCD_COMMITTED) {
            ccd_hit = true;
            const double penetration = fmax(
                0.0, ccd_bodies[0].position_m.x + 0.20 - (-0.05));
            if (penetration > summary->maximum_ccd_boundary_penetration_m)
                summary->maximum_ccd_boundary_penetration_m = penetration;
        }
    }
    BallRigid3DConvexCcdRuntimeResult control;
    if (!ball_rigid3d_convex_ccd_runtime_step(
            discrete_refs, 2, &discrete_cache, 1, 0.1,
            &discrete_config, &control)) return false;
    aggregate(summary, &control);
    if (!ccd_hit || ccd_bodies[0].position_m.x >= -0.25 ||
        discrete_bodies[0].position_m.x <= 0.25 ||
        summary->maximum_ccd_boundary_penetration_m > 1.0e-5 ||
        control.kind != BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_DISABLED)
        return false;
    ++summary->high_speed_wall_checks;
    ++summary->endpoint_tunneling_controls;
    ++summary->fixture_runs;
    return true;
}

static bool run_wedge(BallRigid3DConvexCcdRuntimeAuditSummary* summary,
    bool z_up) {
    BallCollisionConvexHull3D wedge_hull;
    BallRigid3DConvexBody wedge;
    BallRigidBody3D box;
    if (!ball_collision_convex_hull_3d_wedge_fixture(&wedge_hull) ||
        (z_up && !map_hull(&wedge_hull)) ||
        !ball_rigid3d_convex_body_init_static(&wedge, 3201, &wedge_hull,
            z_up ? map_vec(ball_collision_vec3(0.15, 0.72, 0.0)) :
                ball_collision_vec3(0.15, 0.72, 0.0),
            ball_collision_quat3d_identity(), material(0.0, 0.45)) ||
        !ball_rigid_body_init_dynamic_3d(&box, 3202,
            ball_collision_shape_3d_box(z_up
                ? map_half(ball_collision_vec3(0.32, 0.22, 0.26))
                : ball_collision_vec3(0.32, 0.22, 0.26)),
            z_up ? map_vec(ball_collision_vec3(0.66, 1.95, 0.08)) :
                ball_collision_vec3(0.66, 1.95, 0.08),
            z_up ? map_vec(ball_collision_vec3(-2.5, -4.0, -0.15)) :
                ball_collision_vec3(-2.5, -4.0, -0.15), 1.8,
            material(0.0, 0.35))) return false;
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&wedge.body, &wedge_hull}, {&box, NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexCcdRuntimeConfig config = no_gravity_config();
    config.enable_gravity = true;
    config.gravity_mps2 = z_up ? ball_collision_vec3(0.0, 0.0, -3.5) :
        ball_collision_vec3(0.0, -3.5, 0.0);
    bool angular_response = false;
    bool ccd_contact = false;
    for (int frame = 1; frame <= 12; ++frame) {
        BallRigid3DConvexCcdRuntimeResult result;
        if (!ball_rigid3d_convex_ccd_runtime_step(
                refs, 2, &cache, (unsigned long)frame, 0.1,
                &config, &result)) {
            fprintf(stderr, "wedge step failure frame=%d runtime=%s response=%s "
                "shadow=%s fallback=%s rescue=%d/%d/%d pair=%d/%d\n", frame,
                ball_rigid3d_convex_ccd_runtime_failure_name(result.failure_kind),
                ball_rigid3d_convex_ccd_response_failure_name(
                    result.response_failure_kind),
                ball_rigid3d_convex_ccd_shadow_world_failure_name(
                    result.shadow_failure_kind),
                ball_rigid3d_convex_ccd_shadow_fallback_name(result.fallback_kind),
                result.interval_rescue_count,
                result.interval_rescue_intervals,
                result.interval_rescue_queries,
                result.failed_body_a_id, result.failed_body_b_id);
            return false;
        }
        aggregate(summary, &result);
        if (result.kind == BALL_RIGID3D_CONVEX_CCD_RUNTIME_CCD_COMMITTED)
            ccd_contact = true;
        if (ball_collision_geometry_vec3_length(box.angular_velocity_radps) > 1.0e-5)
            angular_response = true;
    }
    if (!ccd_contact || !angular_response ||
        fabs(box.orientation.x) + fabs(box.orientation.y) +
            fabs(box.orientation.z) <= 1.0e-6) {
        fprintf(stderr, "wedge debug contact=%d angular=%d pos=(%.9f,%.9f,%.9f) "
            "vel=(%.9f,%.9f,%.9f) omega=(%.9f,%.9f,%.9f) q=(%.9f,%.9f,%.9f,%.9f)\n",
            ccd_contact ? 1 : 0, angular_response ? 1 : 0,
            box.position_m.x, box.position_m.y, box.position_m.z,
            box.velocity_mps.x, box.velocity_mps.y, box.velocity_mps.z,
            box.angular_velocity_radps.x, box.angular_velocity_radps.y,
            box.angular_velocity_radps.z, box.orientation.w,
            box.orientation.x, box.orientation.y, box.orientation.z);
        return false;
    }
    ++summary->wedge_angular_checks;
    ++summary->fixture_runs;
    return true;
}

static bool run_multi_event(
    BallRigid3DConvexCcdRuntimeAuditSummary* summary, bool z_up) {
    BallRigidBody3D bodies[3];
    if (!dynamic_sphere(&bodies[0], 3301,
            ball_collision_vec3(0.0, 0.0, 0.0),
            ball_collision_vec3(4.0, 0.0, 0.0), 0.10, 1.0, z_up) ||
        !static_wall(&bodies[1], 3302, -1.0, z_up) ||
        !static_wall(&bodies[2], 3303, 1.0, z_up)) return false;
    BallRigid3DConvexCcdResponseBodyRef refs[3] = {
        {&bodies[0], NULL}, {&bodies[1], NULL}, {&bodies[2], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexCcdRuntimeConfig config = no_gravity_config();
    BallRigid3DConvexCcdRuntimeResult result;
    if (!ball_rigid3d_convex_ccd_runtime_step(
            refs, 3, &cache, 1, 1.0, &config, &result)) return false;
    aggregate(summary, &result);
    const double right = fmax(0.0, bodies[0].position_m.x + 0.10 - 0.95);
    const double left = fmax(0.0, -0.95 - (bodies[0].position_m.x - 0.10));
    const double penetration = fmax(left, right);
    if (penetration > summary->maximum_ccd_boundary_penetration_m)
        summary->maximum_ccd_boundary_penetration_m = penetration;
    if (result.kind != BALL_RIGID3D_CONVEX_CCD_RUNTIME_CCD_COMMITTED ||
        result.ccd_subevents != 2 || penetration > 1.0e-5) return false;
    ++summary->multi_event_checks;
    ++summary->fixture_runs;
    return true;
}

static bool run_gravity_resting(
    BallRigid3DConvexCcdRuntimeAuditSummary* summary, bool z_up) {
    BallRigidBody3D bodies[2];
    if (!dynamic_sphere(&bodies[0], 3401,
            ball_collision_vec3(0.0, 1.5, 0.0),
            ball_collision_vec3(0.0, 0.0, 0.0), 0.25, 0.0, z_up) ||
        !static_floor(&bodies[1], 3402, z_up)) return false;
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&bodies[0], NULL}, {&bodies[1], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexCcdRuntimeConfig config =
        ball_rigid3d_convex_ccd_runtime_default_config();
    config.maximum_collision_energy_growth_j = 1.0e-5;
    config.response.maximum_kinetic_energy_growth_j = 1.0e-5;
    config.gravity_mps2 = z_up ? ball_collision_vec3(0.0, 0.0, -9.81) :
        ball_collision_vec3(0.0, -9.81, 0.0);
    for (int frame = 1; frame <= 360; ++frame) {
        BallRigid3DConvexCcdRuntimeResult result;
        if (!ball_rigid3d_convex_ccd_runtime_step(
                refs, 2, &cache, (unsigned long)frame, 1.0/120.0,
                &config, &result)) return false;
        aggregate(summary, &result);
        if (frame > 240) {
            const double height = z_up ? bodies[0].position_m.z : bodies[0].position_m.y;
            const double up_speed = z_up ? bodies[0].velocity_mps.z : bodies[0].velocity_mps.y;
            const double height_error = fabs(height - 0.25);
            const double speed = fabs(up_speed);
            if (height_error > summary->maximum_resting_height_error_m)
                summary->maximum_resting_height_error_m = height_error;
            if (speed > summary->maximum_resting_speed_mps)
                summary->maximum_resting_speed_mps = speed;
        }
        if ((z_up ? bodies[0].position_m.z : bodies[0].position_m.y) < 0.20)
            return false;
    }
    if (summary->maximum_resting_height_error_m > 0.015 ||
        summary->maximum_resting_speed_mps > 0.15) return false;
    ++summary->gravity_resting_checks;
    ++summary->fixture_runs;
    return true;
}

static bool run_order_once(
    bool reversed,
    BallRigidBody3D* out_bodies,
    BallRigid3DConvexCcdRuntimeAuditSummary* summary,
    bool z_up) {
    BallRigidBody3D bodies[2];
    if (!dynamic_sphere(&bodies[0], 3501,
            ball_collision_vec3(-1.0, 0.0, 0.0),
            ball_collision_vec3(8.0, 0.0, 0.0), 0.20, 1.0, z_up) ||
        !dynamic_sphere(&bodies[1], 3502,
            ball_collision_vec3(1.0, 0.0, 0.0),
            ball_collision_vec3(-8.0, 0.0, 0.0), 0.20, 1.0, z_up)) return false;
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&bodies[reversed ? 1 : 0], NULL},
        {&bodies[reversed ? 0 : 1], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexCcdRuntimeConfig config = no_gravity_config();
    for (int frame = 1; frame <= 10; ++frame) {
        BallRigid3DConvexCcdRuntimeResult result;
        if (!ball_rigid3d_convex_ccd_runtime_step(
                refs, 2, &cache, (unsigned long)frame, 0.05,
                &config, &result)) return false;
        aggregate(summary, &result);
    }
    out_bodies[0] = bodies[0];
    out_bodies[1] = bodies[1];
    return true;
}

static bool run_order(BallRigid3DConvexCcdRuntimeAuditSummary* summary,
    bool z_up) {
    BallRigidBody3D forward[2];
    BallRigidBody3D reversed[2];
    if (!run_order_once(false, forward, summary, z_up) ||
        !run_order_once(true, reversed, summary, z_up)) return false;
    double maximum = 0.0;
    for (int id = 3501; id <= 3502; ++id) {
        const BallRigidBody3D* a = body_with_id(forward, 2, id);
        const BallRigidBody3D* b = body_with_id(reversed, 2, id);
        if (a == NULL || b == NULL) return false;
        maximum = fmax(maximum, body_error(a, b));
    }
    if (maximum > summary->maximum_order_state_error)
        summary->maximum_order_state_error = maximum;
    if (maximum > 1.0e-9) return false;
    ++summary->registration_order_checks;
    ++summary->fixture_runs;
    return true;
}

static bool run_fallback(BallRigid3DConvexCcdRuntimeAuditSummary* summary,
    bool z_up) {
    BallRigidBody3D bodies[2];
    if (!dynamic_sphere(&bodies[0], 3601,
            ball_collision_vec3(-2.0, 0.0, 0.0),
            ball_collision_vec3(4.0, 0.0, 0.0), 0.25, 0.0, z_up) ||
        !static_wall(&bodies[1], 3602, 0.0, z_up)) return false;
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&bodies[0], NULL}, {&bodies[1], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexCcdRuntimeConfig config = no_gravity_config();
    config.response.shadow.pair.initial_manifold_probe_fraction = 1.0e-15;
    config.response.shadow.pair.maximum_manifold_probe_fraction = 1.0e-15;
    BallRigid3DConvexCcdRuntimeResult result;
    if (!ball_rigid3d_convex_ccd_runtime_step(
            refs, 2, &cache, 1, 1.0, &config, &result)) return false;
    aggregate(summary, &result);
    if (result.kind != BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_FALLBACK ||
        result.fallback_kind !=
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_EXHAUSTED ||
        !result.endpoint_advanced || !result.discrete_finalized ||
        fabs(bodies[0].position_m.x - 2.0) > 1.0e-9) return false;
    ++summary->fallback_handoff_checks;

    BallRigidBody3D rejected[2];
    if (!dynamic_sphere(&rejected[0], 3611,
            ball_collision_vec3(-2.0, 0.0, 0.0),
            ball_collision_vec3(4.0, 0.0, 0.0), 0.25, 0.0, z_up) ||
        !static_wall(&rejected[1], 3612, 0.0, z_up)) return false;
    const BallRigidBody3D rejected_before[2] = {rejected[0], rejected[1]};
    BallRigid3DConvexCcdResponseBodyRef rejected_refs[2] = {
        {&rejected[0], NULL}, {&rejected[1], NULL}};
    BallRigid3DContactCache rejected_cache;
    ball_rigid3d_contact_cache_init(&rejected_cache);
    const BallRigid3DContactCache rejected_cache_before = rejected_cache;
    config.fallback_to_endpoint_discrete = false;
    if (ball_rigid3d_convex_ccd_runtime_step(
            rejected_refs, 2, &rejected_cache, 1, 1.0, &config, &result) ||
        result.failure_kind !=
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_UNHANDLED_FALLBACK ||
        !result.ccd_attempted ||
        result.fallback_kind !=
            BALL_RIGID3D_CONVEX_CCD_SHADOW_FALLBACK_PROBE_EXHAUSTED ||
        result.failed_body_a_id != 3611 || result.failed_body_b_id != 3612 ||
        !ball_rigid3d_convex_ccd_runtime_result_validate(&result) ||
        memcmp(rejected_before, rejected, sizeof(rejected)) != 0 ||
        memcmp(&rejected_cache_before, &rejected_cache,
            sizeof(rejected_cache)) != 0) return false;
    ++summary->unhandled_fallback_checks;
    ++summary->atomic_diagnostics;
    ++summary->fixture_runs;
    return true;
}

static bool run_rotation_guard(
    BallRigid3DConvexCcdRuntimeAuditSummary* summary, bool z_up) {
    BallRigidBody3D bodies[2];
    if (!ball_rigid_body_init_dynamic_3d(&bodies[0], 3701,
            ball_collision_shape_3d_box(z_up
                ? map_half(ball_collision_vec3(0.2, 0.3, 0.2))
                : ball_collision_vec3(0.2, 0.3, 0.2)),
            z_up ? map_vec(ball_collision_vec3(-1.5, 0.0, 0.0)) :
                ball_collision_vec3(-1.5, 0.0, 0.0),
            z_up ? map_vec(ball_collision_vec3(1.0, 0.0, 0.0)) :
                ball_collision_vec3(1.0, 0.0, 0.0), 1.0,
            material(0.0, 0.0)) ||
        !static_wall(&bodies[1], 3702, 0.0, z_up)) return false;
    bodies[0].angular_velocity_radps = z_up
        ? map_vec(ball_collision_vec3(0.0, 0.0, 10.0))
        : ball_collision_vec3(0.0, 0.0, 10.0);
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&bodies[0], NULL}, {&bodies[1], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexCcdRuntimeConfig config = no_gravity_config();
    BallRigid3DConvexCcdRuntimeResult result;
    if (!ball_rigid3d_convex_ccd_runtime_step(
            refs, 2, &cache, 1, 0.1, &config, &result)) return false;
    aggregate(summary, &result);
    if (result.kind !=
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_DISCRETE_ROTATION_GUARD ||
        result.ccd_attempted || !result.endpoint_advanced ||
        !result.orientation_integrated || result.orientation_body_count != 1)
        return false;
    ++summary->rotation_guard_checks;
    ++summary->fixture_runs;
    return true;
}

static bool run_rotational_sweep(
    BallRigid3DConvexCcdRuntimeAuditSummary* summary, bool z_up) {
    BallRigidBody3D bodies[2];
    BallCollisionVec3 target_position = ball_collision_vec3(
        1.2*cos(0.6), 1.2*sin(0.6), 0.0);
    if (z_up) target_position = map_vec(target_position);
    if (!ball_rigid_body_init_dynamic_3d(&bodies[0], 3651,
            ball_collision_shape_3d_box(
                z_up ? map_half(ball_collision_vec3(1.35, 0.10, 0.12)) :
                    ball_collision_vec3(1.35, 0.10, 0.12)),
            ball_collision_vec3(0.0, 0.0, 0.0),
            ball_collision_vec3(0.0, 0.0, 0.0), 2.0,
            material(0.1, 0.0)) ||
        !ball_rigid_body_init_static_3d(&bodies[1], 3652,
            ball_collision_shape_3d_sphere(0.18), target_position,
            ball_collision_quat3d_identity(), material(0.1, 0.0))) return false;
    bodies[0].angular_velocity_radps = z_up
        ? map_vec(ball_collision_vec3(0.0, 0.0, 12.0))
        : ball_collision_vec3(0.0, 0.0, 12.0);
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&bodies[0], NULL}, {&bodies[1], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexCcdRuntimeConfig config = no_gravity_config();
    config.maximum_angular_step_rad = 1.3;
    BallRigid3DConvexCcdRuntimeResult result;
    if (!ball_rigid3d_convex_ccd_runtime_step(
            refs, 2, &cache, 1, 0.1, &config, &result)) return false;
    aggregate(summary, &result);
    summary->rotational_toi_fraction =
        result.response.earliest_toi_fraction;
    summary->rotational_final_angular_speed_radps =
        ball_collision_geometry_vec3_length(bodies[0].angular_velocity_radps);
    if (result.kind != BALL_RIGID3D_CONVEX_CCD_RUNTIME_CCD_COMMITTED ||
        !result.ccd_committed || result.endpoint_misses_recovered < 1 ||
        result.response.orientation_integrations < 1 ||
        result.response.orientation_integrations_deferred != 0 ||
        result.orientation_body_count != 1 ||
        !(summary->rotational_toi_fraction > 0.0) ||
        !(summary->rotational_toi_fraction < 1.0) ||
        fabs(z_up ? bodies[0].orientation.y : bodies[0].orientation.z) <= 1.0e-3 ||
        fabs((z_up ? -bodies[0].angular_velocity_radps.y :
            bodies[0].angular_velocity_radps.z)-12.0) <= 1.0e-4)
        return false;
    ++summary->rotational_sweep_checks;
    ++summary->rotational_endpoint_miss_checks;
    ++summary->fixture_runs;
    return true;
}

static bool run_frame_order(
    BallRigid3DConvexCcdRuntimeAuditSummary* summary, bool z_up) {
    BallRigidBody3D bodies[2];
    if (!dynamic_sphere(&bodies[0], 3801,
            ball_collision_vec3(-1.0, 0.0, 0.0),
            ball_collision_vec3(0.1, 0.0, 0.0), 0.2, 0.0, z_up) ||
        !static_wall(&bodies[1], 3802, 0.0, z_up)) return false;
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&bodies[0], NULL}, {&bodies[1], NULL}};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    BallRigid3DConvexCcdRuntimeConfig config = no_gravity_config();
    BallRigid3DConvexCcdRuntimeResult first;
    if (!ball_rigid3d_convex_ccd_runtime_step(
            refs, 2, &cache, 5, 0.1, &config, &first)) return false;
    aggregate(summary, &first);
    const BallRigidBody3D before[2] = {bodies[0], bodies[1]};
    const BallRigid3DContactCache cache_before = cache;
    BallRigid3DConvexCcdRuntimeResult failure;
    if (ball_rigid3d_convex_ccd_runtime_step(
            refs, 2, &cache, 5, 0.1, &config, &failure) ||
        failure.failure_kind !=
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_FRAME_ORDER ||
        memcmp(before, bodies, sizeof(bodies)) != 0 ||
        memcmp(&cache_before, &cache, sizeof(cache)) != 0)
        return false;
    ++summary->frame_order_checks;
    ++summary->atomic_diagnostics;
    ++summary->fixture_runs;
    return true;
}

static bool invalid_case_ok(
    bool call_result,
    BallRigid3DConvexCcdRuntimeFailure expected,
    const BallRigid3DConvexCcdRuntimeResult* result,
    const BallRigidBody3D* before,
    const BallRigidBody3D* after,
    int body_count,
    const BallRigid3DContactCache* cache_before,
    const BallRigid3DContactCache* cache_after) {
    return !call_result && result->failure_kind == expected &&
        ball_rigid3d_convex_ccd_runtime_result_validate(result) &&
        memcmp(before, after, (size_t)body_count * sizeof(*before)) == 0 &&
        memcmp(cache_before, cache_after, sizeof(*cache_before)) == 0;
}

static bool run_invalid(BallRigid3DConvexCcdRuntimeAuditSummary* summary,
    bool z_up) {
    BallRigidBody3D bodies[2];
    if (!dynamic_sphere(&bodies[0], 3901,
            ball_collision_vec3(-1.0, 0.0, 0.0),
            ball_collision_vec3(0.1, 0.0, 0.0), 0.2, 0.0, z_up) ||
        !static_wall(&bodies[1], 3902, 0.0, z_up)) return false;
    BallRigid3DConvexCcdResponseBodyRef refs[2] = {
        {&bodies[0], NULL}, {&bodies[1], NULL}};
    const BallRigidBody3D before[2] = {bodies[0], bodies[1]};
    BallRigid3DContactCache cache;
    ball_rigid3d_contact_cache_init(&cache);
    const BallRigid3DContactCache cache_before = cache;
    BallRigid3DConvexCcdRuntimeConfig config = no_gravity_config();
    BallRigid3DConvexCcdRuntimeResult result;
    if (!invalid_case_ok(ball_rigid3d_convex_ccd_runtime_step(
            NULL, 2, &cache, 1, 0.1, &config, &result),
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_INVALID_ARGUMENT,
            &result, before, bodies, 2, &cache_before, &cache)) return false;
    ++summary->invalid_injections; ++summary->atomic_diagnostics;
    if (!invalid_case_ok(ball_rigid3d_convex_ccd_runtime_step(
            refs, 1, &cache, 1, 0.1, &config, &result),
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_BODY_COUNT,
            &result, before, bodies, 2, &cache_before, &cache)) return false;
    ++summary->invalid_injections; ++summary->atomic_diagnostics;
    BallRigid3DConvexCcdResponseBodyRef duplicate[2] = {
        {&bodies[0], NULL}, {&bodies[0], NULL}};
    if (!invalid_case_ok(ball_rigid3d_convex_ccd_runtime_step(
            duplicate, 2, &cache, 1, 0.1, &config, &result),
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_DUPLICATE_BODY,
            &result, before, bodies, 2, &cache_before, &cache)) return false;
    ++summary->invalid_injections; ++summary->atomic_diagnostics;
    BallRigid3DConvexCcdRuntimeConfig bad_config = config;
    bad_config.maximum_angular_step_rad = 0.0;
    if (!invalid_case_ok(ball_rigid3d_convex_ccd_runtime_step(
            refs, 2, &cache, 1, 0.1, &bad_config, &result),
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_INVALID_CONFIG,
            &result, before, bodies, 2, &cache_before, &cache)) return false;
    ++summary->invalid_injections; ++summary->atomic_diagnostics;
    BallRigid3DContactCache bad_cache = cache;
    bad_cache.exact_anchor_tolerance_m = NAN;
    const BallRigid3DContactCache bad_cache_before = bad_cache;
    if (!invalid_case_ok(ball_rigid3d_convex_ccd_runtime_step(
            refs, 2, &bad_cache, 1, 0.1, &config, &result),
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_CACHE,
            &result, before, bodies, 2, &bad_cache_before, &bad_cache)) return false;
    ++summary->invalid_injections; ++summary->atomic_diagnostics;
    BallRigidBody3D invalid_bodies[2] = {bodies[0], bodies[1]};
    invalid_bodies[0].velocity_mps.x = NAN;
    BallRigid3DConvexCcdResponseBodyRef invalid_refs[2] = {
        {&invalid_bodies[0], NULL}, {&invalid_bodies[1], NULL}};
    const BallRigidBody3D invalid_before[2] = {invalid_bodies[0], invalid_bodies[1]};
    if (!invalid_case_ok(ball_rigid3d_convex_ccd_runtime_step(
            invalid_refs, 2, &cache, 1, 0.1, &config, &result),
            BALL_RIGID3D_CONVEX_CCD_RUNTIME_FAILURE_BODY_REF,
            &result, invalid_before, invalid_bodies, 2, &cache_before, &cache))
        return false;
    ++summary->invalid_injections; ++summary->atomic_diagnostics;
    ++summary->fixture_runs;
    return true;
}

bool ball_rigid3d_convex_ccd_runtime_audit_run(
    const char* profile_name,
    BallRigid3DConvexCcdRuntimeAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->profile_name = profile_name;
    const bool z_up = profile_name != NULL &&
        strcmp(profile_name, "convex_ccd_runtime_z_up_v2") == 0;
    out_summary->coordinate_system = z_up ? "right_handed_z_up_meters" :
        "right_handed_y_up_meters";
    out_summary->first_failure_stage = "none";
    out_summary->first_fixture = -1;
    out_summary->first_frame = -1;
    if (!supported_profile(profile_name)) {
        fail_summary(out_summary, "profile", -1, -1);
        return true;
    }
    if (!run_high_speed_wall(out_summary, z_up))
        fail_summary(out_summary, "high_speed_wall", FIXTURE_HIGH_SPEED_WALL, -1);
    if (!run_wedge(out_summary, z_up))
        fail_summary(out_summary, "wedge", FIXTURE_WEDGE, -1);
    if (!run_multi_event(out_summary, z_up))
        fail_summary(out_summary, "multi_event", FIXTURE_MULTI_EVENT, -1);
    if (!run_gravity_resting(out_summary, z_up))
        fail_summary(out_summary, "gravity_resting", FIXTURE_GRAVITY_RESTING, -1);
    if (!run_order(out_summary, z_up))
        fail_summary(out_summary, "order", FIXTURE_ORDER, -1);
    if (!run_fallback(out_summary, z_up))
        fail_summary(out_summary, "fallback", FIXTURE_FALLBACK, -1);
    if (!run_rotational_sweep(out_summary, z_up))
        fail_summary(out_summary, "rotational_sweep", FIXTURE_ROTATIONAL_SWEEP, -1);
    if (!run_rotation_guard(out_summary, z_up))
        fail_summary(out_summary, "rotation_guard", FIXTURE_ROTATION_GUARD, -1);
    if (!run_frame_order(out_summary, z_up))
        fail_summary(out_summary, "frame_order", FIXTURE_FRAME_ORDER, -1);
    if (!run_invalid(out_summary, z_up))
        fail_summary(out_summary, "invalid", FIXTURE_INVALID, -1);
    return true;
}

bool ball_rigid3d_convex_ccd_runtime_audit_summary_validate(
    const BallRigid3DConvexCcdRuntimeAuditSummary* summary) {
    return summary != NULL && supported_profile(summary->profile_name) &&
        summary->coordinate_system != NULL &&
        summary->fixture_runs == 10 && summary->frames > 400 &&
        summary->ccd_committed_frames > 0 &&
        summary->discrete_no_action_frames > 0 &&
        summary->discrete_fallback_frames >= 1 &&
        summary->discrete_rotation_guard_frames >= 1 &&
        summary->discrete_disabled_frames == 1 &&
        summary->ccd_subevents >= 3 &&
        summary->reentry_sampled_contact_recoveries >= 1 &&
        summary->endpoint_misses_recovered >= 2 &&
        summary->orientation_integrations > 0 &&
        summary->high_speed_wall_checks == 1 &&
        summary->endpoint_tunneling_controls == 1 &&
        summary->wedge_angular_checks == 1 &&
        summary->multi_event_checks == 1 &&
        summary->gravity_resting_checks == 1 &&
        summary->registration_order_checks == 1 &&
        summary->fallback_handoff_checks == 1 &&
        summary->unhandled_fallback_checks == 1 &&
        summary->rotational_sweep_checks == 1 &&
        summary->rotational_endpoint_miss_checks == 1 &&
        summary->rotation_guard_checks == 1 &&
        summary->frame_order_checks == 1 &&
        summary->invalid_injections == 6 &&
        summary->atomic_diagnostics == 8 &&
        summary->maximum_ccd_boundary_penetration_m <= 1.0e-5 &&
        summary->maximum_resting_height_error_m <= 0.015 &&
        summary->maximum_resting_speed_mps <= 0.15 &&
        summary->maximum_order_state_error <= 1.0e-9 &&
        summary->maximum_collision_energy_growth_j <= 1.0e-5 &&
        summary->rotational_toi_fraction > 0.0 &&
        summary->rotational_toi_fraction < 1.0 &&
        summary->rotational_final_angular_speed_radps > 0.0 &&
        summary->failures == 0 && summary->first_fixture == -1 &&
        summary->first_frame == -1 &&
        strcmp(summary->first_failure_stage, "none") == 0;
}

bool ball_rigid3d_convex_ccd_runtime_audit_summary_write(
    const BallRigid3DConvexCcdRuntimeAuditSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_ccd_runtime profile=%s coordinate_system=%s fixtures=%d frames=%d ccd_committed=%d discrete_no_action=%d discrete_fallback=%d rotation_guard=%d ccd_disabled=%d subevents=%d sampled_recoveries=%d recovered=%d orientation=%d constraints=%d warm=%d wall=%d tunneling_control=%d wedge=%d multievent=%d resting=%d order=%d fallback=%d unhandled=%d rotational_sweep=%d rotational_endpoint_miss=%d rotation_guard_check=%d rotational_toi=%.12g rotational_final_angular=%.12gradps frame_order=%d invalid=%d atomic=%d max_boundary_penetration=%.12gm max_resting_height_error=%.12gm max_resting_speed=%.12gmps max_order_error=%.12g max_collision_energy_growth=%.12gJ failures=%d first_stage=%s first_fixture=%d first_frame=%d\n",
        summary->profile_name != NULL ? summary->profile_name : "(null)",
        summary->coordinate_system != NULL ? summary->coordinate_system : "(null)",
        summary->fixture_runs, summary->frames,
        summary->ccd_committed_frames, summary->discrete_no_action_frames,
        summary->discrete_fallback_frames,
        summary->discrete_rotation_guard_frames,
        summary->discrete_disabled_frames, summary->ccd_subevents,
        summary->reentry_sampled_contact_recoveries,
        summary->endpoint_misses_recovered,
        summary->orientation_integrations, summary->discrete_constraints,
        summary->warm_started_points, summary->high_speed_wall_checks,
        summary->endpoint_tunneling_controls, summary->wedge_angular_checks,
        summary->multi_event_checks, summary->gravity_resting_checks,
        summary->registration_order_checks, summary->fallback_handoff_checks,
        summary->unhandled_fallback_checks, summary->rotational_sweep_checks,
        summary->rotational_endpoint_miss_checks,
        summary->rotation_guard_checks, summary->rotational_toi_fraction,
        summary->rotational_final_angular_speed_radps,
        summary->frame_order_checks,
        summary->invalid_injections, summary->atomic_diagnostics,
        summary->maximum_ccd_boundary_penetration_m,
        summary->maximum_resting_height_error_m,
        summary->maximum_resting_speed_mps,
        summary->maximum_order_state_error,
        summary->maximum_collision_energy_growth_j,
        summary->failures,
        summary->first_failure_stage != NULL
            ? summary->first_failure_stage : "(null)",
        summary->first_fixture, summary->first_frame);
    return written >= 0 && (size_t)written < buffer_size;
}
