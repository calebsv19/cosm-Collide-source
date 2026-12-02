#include "physics/rigid3d/rigid_convex_contact_churn_audit_3d.h"

#include <stdio.h>
#include <string.h>

enum { CHURN_BODY_COUNT = BALL_RIGID3D_CONVEX_WORLD_MAX_BODIES };

typedef struct ChurnRunResult {
    BallRigidBody3D bodies[CHURN_BODY_COUNT];
    BallRigid3DContactCacheDiagnostics diagnostics;
    int maximum_constraints;
    bool passed;
} ChurnRunResult;

static void fail(BallRigid3DConvexContactChurnAuditSummary* summary,
    BallRigid3DConvexContactChurnAuditFailureStage stage,
    BallRigid3DConvexWorldFailureKind world_failure, int order, int frame) {
    ++summary->failures;
    if (summary->first_failure_stage !=
            BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_NONE) return;
    summary->first_failure_stage = stage;
    summary->first_world_failure = world_failure;
    summary->first_failure_order = order;
    summary->first_failure_frame = frame;
}

static bool init_fixture(BallRigid3DConvexConstraintWorld* world,
    BallRigidBody3D bodies[CHURN_BODY_COUNT], bool reverse) {
    ball_rigid3d_convex_constraint_world_init(world);
    for (int i = 0; i < CHURN_BODY_COUNT; ++i) {
        if (!ball_rigid_body_init_dynamic_3d(&bodies[i], 4801 + i,
                ball_collision_shape_3d_box(ball_collision_vec3(0.5, 0.5, 0.5)),
                ball_collision_vec3(0.05 * i, 0.0, 0.0),
                ball_collision_vec3(0.0, 0.0, 0.0), 1.0,
                ball_rigid_body_material_3d(0.0, 0.0))) return false;
    }
    for (int n = 0; n < CHURN_BODY_COUNT; ++n) {
        const int i = reverse ? CHURN_BODY_COUNT - 1 - n : n;
        if (!ball_rigid3d_convex_constraint_world_add_body(world, &bodies[i], NULL))
            return false;
    }
    return ball_rigid3d_convex_constraint_world_validate(world);
}

static void set_dense(BallRigidBody3D bodies[CHURN_BODY_COUNT]) {
    for (int i = 0; i < CHURN_BODY_COUNT; ++i) {
        bodies[i].position_m = ball_collision_vec3(0.05 * i, 0.0, 0.0);
        bodies[i].velocity_mps = ball_collision_vec3(0.0, 0.0, 0.0);
        bodies[i].angular_velocity_radps = ball_collision_vec3(0.0, 0.0, 0.0);
        bodies[i].orientation = ball_collision_quat3d_identity();
    }
}

static void set_sparse(BallRigidBody3D bodies[CHURN_BODY_COUNT]) {
    for (int i = 0; i < CHURN_BODY_COUNT; ++i) {
        bodies[i].position_m = ball_collision_vec3(3.0 * i, 0.0, 0.0);
        bodies[i].velocity_mps = ball_collision_vec3(0.0, 0.0, 0.0);
        bodies[i].angular_velocity_radps = ball_collision_vec3(0.0, 0.0, 0.0);
        bodies[i].orientation = ball_collision_quat3d_identity();
    }
}

static int active_pairs(const BallRigid3DContactCache* cache) {
    int count = 0;
    for (int i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS; ++i)
        if (cache->pairs[i].active) ++count;
    return count;
}

static bool step_expect(BallRigid3DConvexConstraintWorld* world,
    unsigned long frame, const BallRigid3DConvexWorldConfig* config,
    int expected_constraints, BallRigid3DConvexWorldResult* out_result) {
    if (!ball_rigid3d_convex_constraint_world_prepare(world, frame, config)) return false;
    if (world->constraint_count != expected_constraints ||
        world->last_result.constraints_prepared != expected_constraints) return false;
    return ball_rigid3d_convex_constraint_world_solve_prepared(world, out_result) &&
        out_result->constraints_solved == expected_constraints;
}

static bool run_order(int order, ChurnRunResult* out,
    BallRigid3DConvexContactChurnAuditSummary* summary) {
    BallRigid3DConvexConstraintWorld world;
    BallRigidBody3D bodies[CHURN_BODY_COUNT];
    if (!init_fixture(&world, bodies, order != 0)) {
        fail(summary, BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_FIXTURE,
            world.last_result.failure_kind, order, -1);
        return false;
    }
    const BallRigid3DConvexWorldConfig config =
        ball_rigid3d_convex_constraint_world_default_config();
    BallRigid3DConvexWorldResult result;

    set_dense(bodies);
    if (!ball_rigid3d_convex_constraint_world_prepare(&world, 0, &config) ||
        world.constraint_count != BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS) {
        fail(summary, BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_DENSE,
            world.last_result.failure_kind, order, 0);
        return false;
    }
    BallRigid3DContactCacheBinding stale = world.constraints[0].prepared_solver.binding;
    if (!ball_rigid3d_convex_constraint_world_solve_prepared(&world, &result)) {
        fail(summary, BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_DENSE,
            world.last_result.failure_kind, order, 0);
        return false;
    }
    summary->world_steps++; summary->dense_steps++; summary->full_capacity_steps++;
    summary->maximum_constraints = BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS;

    set_dense(bodies);
    if (!step_expect(&world, 1, &config,
            BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS, &result) ||
        result.exact_cache_matches + result.anchor_cache_matches == 0) {
        fail(summary, BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_DENSE,
            world.last_result.failure_kind, order, 1);
        return false;
    }
    summary->world_steps++; summary->dense_steps++; summary->full_capacity_steps++;

    set_sparse(bodies);
    if (!step_expect(&world, 2, &config, 0, &result)) {
        fail(summary, BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_SPARSE,
            world.last_result.failure_kind, order, 2);
        return false;
    }
    summary->world_steps++; summary->sparse_steps++; summary->zero_constraint_steps++;

    BallRigid3DContactCache before_failure = world.contact_cache;
    bodies[0].position_m = ball_collision_vec3(0.0, 0.0, 0.0);
    bodies[1].position_m = ball_collision_vec3(0.05, 0.0, 0.0);
    bodies[2].position_m = ball_collision_vec3(0.10, 0.0, 0.0);
    BallRigid3DConvexWorldConfig limited = config;
    limited.broadphase_pair_capacity = 1;
    if (ball_rigid3d_convex_constraint_world_prepare(&world, 3, &limited) ||
        world.last_result.failure_kind !=
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_BROADPHASE_CAPACITY ||
        memcmp(&before_failure, &world.contact_cache, sizeof(before_failure)) != 0 ||
        world.prepared || world.constraint_count != 0) {
        fail(summary,
            BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_ATOMIC_RECOVERY,
            world.last_result.failure_kind, order, 3);
        return false;
    }
    summary->atomic_failure_checks++;
    set_sparse(bodies);
    if (!step_expect(&world, 3, &config, 0, &result)) {
        fail(summary,
            BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_ATOMIC_RECOVERY,
            world.last_result.failure_kind, order, 3);
        return false;
    }
    summary->world_steps++; summary->sparse_steps++; summary->zero_constraint_steps++;
    summary->same_frame_recoveries++;

    if (!step_expect(&world, 4, &config, 0, &result) ||
        active_pairs(&world.contact_cache) != 0 ||
        world.contact_cache.diagnostics.pair_evictions !=
            BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS) {
        fail(summary, BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_RETIREMENT,
            world.last_result.failure_kind, order, 4);
        return false;
    }
    summary->world_steps++; summary->sparse_steps++; summary->zero_constraint_steps++;
    summary->retirement_checks++;

    set_dense(bodies);
    if (!ball_rigid3d_convex_constraint_world_prepare(&world, 5, &config) ||
        world.constraint_count != BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS) {
        fail(summary, BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_REENTRY,
            world.last_result.failure_kind, order, 5);
        return false;
    }
    for (int i = 0; i < world.constraint_count; ++i) {
        const BallRigid3DContactCacheBinding* binding =
            &world.constraints[i].prepared_solver.binding;
        if (binding->exact_matches != 0 || binding->anchor_matches != 0 ||
            binding->new_points <= 0) {
            fail(summary, BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_REENTRY,
                world.last_result.failure_kind, order, 5);
            return false;
        }
    }
    double impulse = 0.0;
    if (ball_rigid3d_contact_cache_read_impulse(
            &world.contact_cache, &stale, 0, &impulse) ||
        ball_rigid3d_contact_cache_write_impulse(
            &world.contact_cache, &stale, 0, 123.0)) {
        fail(summary, BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_STALE_BINDING,
            world.last_result.failure_kind, order, 5);
        return false;
    }
    summary->stale_binding_rejections += 2;
    if (!ball_rigid3d_convex_constraint_world_solve_prepared(&world, &result) ||
        result.exact_cache_matches != 0 || result.anchor_cache_matches != 0 ||
        result.new_cache_points == 0) {
        fail(summary, BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_REENTRY,
            world.last_result.failure_kind, order, 5);
        return false;
    }
    summary->world_steps++; summary->dense_steps++; summary->full_capacity_steps++;
    summary->reentry_checks++;

    set_dense(bodies);
    if (!step_expect(&world, 6, &config,
            BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS, &result) ||
        result.exact_cache_matches + result.anchor_cache_matches == 0 ||
        active_pairs(&world.contact_cache) != BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS) {
        fail(summary, BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_REENTRY,
            world.last_result.failure_kind, order, 6);
        return false;
    }
    summary->world_steps++; summary->dense_steps++; summary->full_capacity_steps++;
    summary->reentry_checks++;

    memcpy(out->bodies, bodies, sizeof(out->bodies));
    out->diagnostics = world.contact_cache.diagnostics;
    out->maximum_constraints = BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS;
    out->passed = true;
    return true;
}

const char* ball_rigid3d_convex_contact_churn_audit_failure_stage_name(
    BallRigid3DConvexContactChurnAuditFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_DENSE: return "dense";
        case BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_SPARSE: return "sparse";
        case BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_ATOMIC_RECOVERY: return "atomic_recovery";
        case BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_RETIREMENT: return "retirement";
        case BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_REENTRY: return "reentry";
        case BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_STALE_BINDING: return "stale_binding";
        case BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_ORDER_PARITY: return "order_parity";
    }
    return "unknown";
}

bool ball_rigid3d_convex_contact_churn_audit_summary_validate(
    const BallRigid3DConvexContactChurnAuditSummary* s) {
    return s != NULL && s->profile_name != NULL && s->order_variants == 2 &&
        s->runs == 2 && s->world_steps == 14 && s->dense_steps == 8 &&
        s->sparse_steps == 6 && s->full_capacity_steps == 8 &&
        s->zero_constraint_steps == 6 && s->retirement_checks == 2 &&
        s->reentry_checks == 4 && s->stale_binding_rejections == 4 &&
        s->atomic_failure_checks == 2 && s->same_frame_recoveries == 2 &&
        s->order_parity_checks == CHURN_BODY_COUNT &&
        s->maximum_constraints == BALL_RIGID3D_CONVEX_WORLD_MAX_CONSTRAINTS &&
        s->failures == 0 &&
        s->first_failure_stage == BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_NONE &&
        s->first_world_failure == BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE;
}

bool ball_rigid3d_convex_contact_churn_audit_run(const char* profile_name,
    BallRigid3DConvexContactChurnAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->profile_name = profile_name;
    out_summary->first_failure_order = -1;
    out_summary->first_failure_frame = -1;
    if (profile_name == NULL || strcmp(profile_name, "convex_contact_churn_v1") != 0) {
        fail(out_summary, BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_PROFILE,
            BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE, -1, -1);
        return true;
    }
    out_summary->order_variants = 2;
    ChurnRunResult runs[2] = {0};
    for (int order = 0; order < 2; ++order) {
        ++out_summary->runs;
        if (!run_order(order, &runs[order], out_summary)) return true;
    }
    for (int i = 0; i < CHURN_BODY_COUNT; ++i) {
        const BallRigidBody3D* a = &runs[0].bodies[i];
        const BallRigidBody3D* b = &runs[1].bodies[i];
        if (memcmp(a, b, sizeof(*a)) != 0) {
            fail(out_summary, BALL_RIGID3D_CONVEX_CONTACT_CHURN_AUDIT_FAILURE_ORDER_PARITY,
                BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE, 1, 6);
            return true;
        }
        ++out_summary->order_parity_checks;
    }
    const BallRigid3DContactCacheDiagnostics* d = &runs[0].diagnostics;
    out_summary->pair_hits = d->pair_hits;
    out_summary->pair_misses = d->pair_misses;
    out_summary->pair_evictions = d->pair_evictions;
    out_summary->point_retirements = d->point_retirements;
    out_summary->new_points = d->new_points;
    return true;
}

bool ball_rigid3d_convex_contact_churn_audit_summary_write(
    const BallRigid3DConvexContactChurnAuditSummary* s,
    char* buffer, size_t buffer_size) {
    if (s == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_convex_contact_churn_audit profile=%s orders=%d runs=%d steps=%d dense=%d sparse=%d full_capacity=%d zero_constraints=%d retirements=%d reentries=%d stale_rejections=%d atomic_failures=%d same_frame_recoveries=%d order_checks=%d max_constraints=%d pair_hits=%lu pair_misses=%lu pair_evictions=%lu point_retirements=%lu new_points=%lu failures=%d first_stage=%s first_order=%d first_frame=%d first_world=%s\n",
        s->profile_name != NULL ? s->profile_name : "none", s->order_variants,
        s->runs, s->world_steps, s->dense_steps, s->sparse_steps,
        s->full_capacity_steps, s->zero_constraint_steps, s->retirement_checks,
        s->reentry_checks, s->stale_binding_rejections, s->atomic_failure_checks,
        s->same_frame_recoveries, s->order_parity_checks, s->maximum_constraints,
        s->pair_hits, s->pair_misses, s->pair_evictions, s->point_retirements,
        s->new_points, s->failures,
        ball_rigid3d_convex_contact_churn_audit_failure_stage_name(
            s->first_failure_stage),
        s->first_failure_order, s->first_failure_frame,
        ball_rigid3d_convex_constraint_world_failure_name(s->first_world_failure));
    return written > 0 && (size_t)written < buffer_size;
}
