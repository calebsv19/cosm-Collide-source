#include "physics/rigid3d/rigid_convex_persistence_stress_audit_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/rigid3d/rigid_convex_constraint_world_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

enum {
    STRESS_PAIR_COUNT = 3,
    STRESS_BODY_COUNT = STRESS_PAIR_COUNT * 2,
    STRESS_ORDER_COUNT = 2,
    STRESS_FRAME_COUNT = 1440,
    STRESS_EXPIRY_BEGIN_FRAME = 480,
    STRESS_EXPIRY_CONFIRMED_FRAME = 482,
    STRESS_REENTRY_FRAME = 485,
    STRESS_SCALE_RESET_FRAME = 960
};

static const double STRESS_DT = 1.0 / 120.0;
static const double STRESS_SCALES[STRESS_PAIR_COUNT] = {0.25, 1.0, 4.0};
static const double STRESS_CENTERS_X[STRESS_PAIR_COUNT] = {-8.0, 0.0, 30.0};

typedef struct StressWorld {
    bool z_up;
    BallRigid3DConvexConstraintWorld world;
    BallRigidBody3D floors[STRESS_PAIR_COUNT];
    BallRigidBody3D dynamics[STRESS_PAIR_COUNT];
    BallRigid3DContactCacheBinding expiry_binding;
    BallRigid3DContactCacheBinding scale_binding;
    unsigned long expiry_pair_generation;
    unsigned long expiry_control_generations[2];
    unsigned long scale_control_generations[2];
} StressWorld;

typedef struct StressFrameSnapshot {
    int constraint_count;
    bool pair_present[STRESS_PAIR_COUNT];
    BallRigid3DConvexManifoldSolverResult pair_result[STRESS_PAIR_COUNT];
    double normalized_penetration[STRESS_PAIR_COUNT];
} StressFrameSnapshot;

static BallCollisionVec3 scaled(BallCollisionVec3 value, double factor) {
    return ball_collision_geometry_vec3_scale(value, factor);
}

static BallCollisionVec3 map_vec(BallCollisionVec3 value) {
    return ball_collision_vec3(value.x, -value.z, value.y);
}

static BallCollisionVec3 map_half(BallCollisionVec3 value) {
    return ball_collision_vec3(value.x, value.z, value.y);
}

static double length(BallCollisionVec3 value) {
    return ball_collision_geometry_vec3_length(value);
}

static void update_max(double* value, double candidate) {
    if (candidate > *value) *value = candidate;
}

static BallCollisionQuat3D yaw(double angle) {
    return (BallCollisionQuat3D){cos(0.5 * angle), 0.0, sin(0.5 * angle), 0.0};
}

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a,
    BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static BallCollisionQuat3D map_quat(BallCollisionQuat3D q) {
    const double h = 0.70710678118654752440;
    const BallCollisionQuat3D basis = {h, h, 0.0, 0.0};
    const BallCollisionQuat3D inverse = {h, -h, 0.0, 0.0};
    return quat_mul(quat_mul(basis, q), inverse);
}

static bool integrate_orientation(BallRigidBody3D* body, double dt) {
    const double speed = length(body->angular_velocity_radps);
    if (!(speed > 0.0)) return true;
    const double half = 0.5 * speed * dt;
    const double factor = sin(half) / speed;
    const BallCollisionQuat3D delta = {cos(half),
        body->angular_velocity_radps.x * factor,
        body->angular_velocity_radps.y * factor,
        body->angular_velocity_radps.z * factor};
    const BallCollisionQuat3D q = quat_mul(delta, body->orientation);
    const double norm = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (!isfinite(norm) || !(norm > 0.0)) return false;
    body->orientation = (BallCollisionQuat3D){
        q.w/norm, q.x/norm, q.y/norm, q.z/norm};
    return true;
}

static bool init_world(StressWorld* state, bool reverse_registration,
    bool z_up) {
    memset(state, 0, sizeof(*state));
    state->z_up = z_up;
    ball_rigid3d_convex_constraint_world_init(&state->world);
    for (int pair = 0; pair < STRESS_PAIR_COUNT; ++pair) {
        const double scale = STRESS_SCALES[pair];
        const double floor_half_height = 0.50 * scale;
        BallCollisionVec3 floor_half =
            ball_collision_vec3(3.0 * scale, floor_half_height, 3.0 * scale);
        BallCollisionVec3 dynamic_half =
            scaled(ball_collision_vec3(0.70, 0.30, 0.45), scale);
        BallCollisionVec3 floor_position = ball_collision_vec3(
            STRESS_CENTERS_X[pair], -floor_half_height, 0.0);
        BallCollisionVec3 dynamic_position = ball_collision_vec3(
            STRESS_CENTERS_X[pair], 0.30 * scale - 0.002 * scale, 0.0);
        if (z_up) {
            floor_half = map_half(floor_half);
            dynamic_half = map_half(dynamic_half);
            floor_position = map_vec(floor_position);
            dynamic_position = map_vec(dynamic_position);
        }
        if (!ball_rigid_body_init_static_3d(&state->floors[pair], 5800 + pair*2,
                ball_collision_shape_3d_box(floor_half),
                floor_position,
                ball_collision_quat3d_identity(),
                ball_rigid_body_material_3d(0.0, 0.0)) ||
            !ball_rigid_body_init_dynamic_3d(&state->dynamics[pair], 5801 + pair*2,
                ball_collision_shape_3d_box(dynamic_half),
                dynamic_position,
                ball_collision_vec3(0.0, 0.0, 0.0),
                1.0 + 0.5 * (double)pair,
                ball_rigid_body_material_3d(0.0, 0.0))) return false;
        const BallCollisionQuat3D orientation = yaw(0.17 + 0.19 * (double)pair);
        state->dynamics[pair].orientation = z_up ? map_quat(orientation) : orientation;
    }
    if (reverse_registration) {
        for (int pair = STRESS_PAIR_COUNT - 1; pair >= 0; --pair) {
            if (!ball_rigid3d_convex_constraint_world_add_body(
                    &state->world, &state->dynamics[pair], NULL) ||
                !ball_rigid3d_convex_constraint_world_add_body(
                    &state->world, &state->floors[pair], NULL)) return false;
        }
    } else {
        for (int pair = 0; pair < STRESS_PAIR_COUNT; ++pair) {
            if (!ball_rigid3d_convex_constraint_world_add_body(
                    &state->world, &state->floors[pair], NULL) ||
                !ball_rigid3d_convex_constraint_world_add_body(
                    &state->world, &state->dynamics[pair], NULL)) return false;
        }
    }
    return ball_rigid3d_convex_constraint_world_validate(&state->world);
}

static BallRigid3DContactCachePair* find_cache_pair(StressWorld* state,
    int pair_index) {
    const int low = state->floors[pair_index].id;
    const int high = state->dynamics[pair_index].id;
    for (int i = 0; i < BALL_RIGID3D_CONTACT_CACHE_MAX_PAIRS; ++i) {
        BallRigid3DContactCachePair* pair = &state->world.contact_cache.pairs[i];
        if (pair->active && pair->body_id_low == low && pair->body_id_high == high)
            return pair;
    }
    return NULL;
}

static BallRigid3DConvexWorldConstraint* find_constraint(StressWorld* state,
    int pair_index) {
    const int low = state->floors[pair_index].id;
    const int high = state->dynamics[pair_index].id;
    for (int i = 0; i < state->world.constraint_count; ++i) {
        BallRigid3DConvexWorldConstraint* constraint = &state->world.constraints[i];
        const int id_a = state->world.bodies[constraint->body_a_index].body->id;
        const int id_b = state->world.bodies[constraint->body_b_index].body->id;
        if ((id_a == low && id_b == high) || (id_a == high && id_b == low))
            return constraint;
    }
    return NULL;
}

static bool pair_generation(StressWorld* state, int pair_index,
    unsigned long* out_generation) {
    BallRigid3DContactCachePair* pair = find_cache_pair(state, pair_index);
    if (pair == NULL || out_generation == NULL) return false;
    *out_generation = pair->generation;
    return true;
}

static bool script_frame(StressWorld* state, int frame) {
    if (frame == STRESS_SCALE_RESET_FRAME) {
        const double half_height = 0.20 * STRESS_SCALES[1];
        BallCollisionVec3 half = ball_collision_vec3(
            3.0 * STRESS_SCALES[1], half_height, 3.0 * STRESS_SCALES[1]);
        if (state->z_up) half = map_half(half);
        state->floors[1].shape = ball_collision_shape_3d_box(half);
        if (state->z_up) state->floors[1].position_m.z = -half_height;
        else state->floors[1].position_m.y = -half_height;
    }
    for (int pair = 0; pair < STRESS_PAIR_COUNT; ++pair) {
        BallRigidBody3D* body = &state->dynamics[pair];
        const double scale = STRESS_SCALES[pair];
        const double phase = 0.011 * (double)frame + 0.7 * (double)pair;
        const double amplitude = 0.018 * scale;
        body->position_m.x = STRESS_CENTERS_X[pair] + amplitude * sin(phase);
        const double transverse_position = amplitude * cos(phase * 0.83);
        if (state->z_up) body->position_m.y = -transverse_position;
        else body->position_m.z = transverse_position;
        body->velocity_mps.x = amplitude * 0.011 * 120.0 * cos(phase);
        const double transverse_velocity = -amplitude * 0.011 * 120.0 * 0.83 *
            sin(phase * 0.83);
        if (state->z_up) body->velocity_mps.y = -transverse_velocity;
        else body->velocity_mps.z = transverse_velocity;
        if (pair == 0 && frame >= STRESS_EXPIRY_BEGIN_FRAME &&
            frame < STRESS_REENTRY_FRAME) {
            if (state->z_up) {
                body->position_m.z = 10.0 * scale;
                body->velocity_mps.z = 0.0;
            } else {
                body->position_m.y = 10.0 * scale;
                body->velocity_mps.y = 0.0;
            }
            continue;
        }
        if (pair == 0 && frame == STRESS_REENTRY_FRAME) {
            if (state->z_up) {
                body->position_m.z = body->shape.data.box.half_extents_m.z -
                    0.002 * scale;
                body->velocity_mps.z = 0.0;
            } else {
                body->position_m.y = body->shape.data.box.half_extents_m.y -
                    0.002 * scale;
                body->velocity_mps.y = 0.0;
            }
        }
        if (state->z_up) {
            body->velocity_mps.z -= 9.81 * STRESS_DT;
            body->position_m.z += body->velocity_mps.z * STRESS_DT;
        } else {
            body->velocity_mps.y -= 9.81 * STRESS_DT;
            body->position_m.y += body->velocity_mps.y * STRESS_DT;
        }
        if (!integrate_orientation(body, STRESS_DT)) return false;
    }
    return true;
}

static bool body_finite(const BallRigidBody3D* body) {
    const double values[] = {body->position_m.x, body->position_m.y,
        body->position_m.z, body->velocity_mps.x, body->velocity_mps.y,
        body->velocity_mps.z, body->angular_velocity_radps.x,
        body->angular_velocity_radps.y, body->angular_velocity_radps.z,
        body->orientation.w, body->orientation.x, body->orientation.y,
        body->orientation.z};
    for (size_t i = 0; i < sizeof(values)/sizeof(values[0]); ++i)
        if (!isfinite(values[i])) return false;
    return true;
}

static double body_delta(const BallRigidBody3D* a, const BallRigidBody3D* b) {
    double result = 0.0;
    update_max(&result, length(ball_collision_geometry_vec3_sub(
        a->position_m, b->position_m)));
    update_max(&result, length(ball_collision_geometry_vec3_sub(
        a->velocity_mps, b->velocity_mps)));
    update_max(&result, length(ball_collision_geometry_vec3_sub(
        a->angular_velocity_radps, b->angular_velocity_radps)));
    const double direct = sqrt((a->orientation.w-b->orientation.w)*
        (a->orientation.w-b->orientation.w) +
        (a->orientation.x-b->orientation.x)*(a->orientation.x-b->orientation.x) +
        (a->orientation.y-b->orientation.y)*(a->orientation.y-b->orientation.y) +
        (a->orientation.z-b->orientation.z)*(a->orientation.z-b->orientation.z));
    const double negated = sqrt((a->orientation.w+b->orientation.w)*
        (a->orientation.w+b->orientation.w) +
        (a->orientation.x+b->orientation.x)*(a->orientation.x+b->orientation.x) +
        (a->orientation.y+b->orientation.y)*(a->orientation.y+b->orientation.y) +
        (a->orientation.z+b->orientation.z)*(a->orientation.z+b->orientation.z));
    update_max(&result, fmin(direct, negated));
    return result;
}

static void record_failure(BallRigid3DConvexPersistenceStressAuditSummary* summary,
    BallRigid3DConvexPersistenceStressFailureStage stage, int order,
    int pair, int frame) {
    ++summary->failures;
    if (summary->first_failure_stage !=
        BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_NONE) return;
    summary->first_failure_stage = stage;
    summary->first_failure_order = order;
    summary->first_failure_pair = pair;
    summary->first_failure_frame = frame;
    fprintf(stderr,
        "convex persistence stress replay profile=%s order=%d pair=%d frame=%d stage=%s\n",
        summary->profile_name, order, pair, frame,
        ball_rigid3d_convex_persistence_stress_failure_stage_name(stage));
}

static BallRigid3DConvexPersistenceStressFailureStage capture_prepared_frame(
    StressWorld* state, int frame, StressFrameSnapshot* snapshot) {
    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->constraint_count = state->world.constraint_count;
    for (int pair = 0; pair < STRESS_PAIR_COUNT; ++pair) {
        BallRigid3DConvexWorldConstraint* constraint = find_constraint(state, pair);
        if (constraint == NULL) continue;
        snapshot->pair_present[pair] = true;
        snapshot->pair_result[pair] = constraint->prepared_solver.result;
        const double scale = constraint->prepared_solver.result.contact_anchor_scale;
        if (!(scale > 0.0) || !isfinite(scale))
            return BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_RESPONSE;
        snapshot->normalized_penetration[pair] =
            constraint->penetration.penetration_depth_m / scale;
    }
    if (frame == STRESS_EXPIRY_BEGIN_FRAME - 1) {
        BallRigid3DConvexWorldConstraint* constraint = find_constraint(state, 0);
        if (constraint == NULL ||
            !pair_generation(state, 0, &state->expiry_pair_generation) ||
            !pair_generation(state, 1, &state->expiry_control_generations[0]) ||
            !pair_generation(state, 2, &state->expiry_control_generations[1]))
            return BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_EXPIRY_ISOLATION;
        state->expiry_binding = constraint->prepared_solver.binding;
    }
    if (frame == STRESS_SCALE_RESET_FRAME - 1) {
        BallRigid3DConvexWorldConstraint* constraint = find_constraint(state, 1);
        if (constraint == NULL ||
            !pair_generation(state, 0, &state->scale_control_generations[0]) ||
            !pair_generation(state, 2, &state->scale_control_generations[1]))
            return BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_SCALE_ISOLATION;
        state->scale_binding = constraint->prepared_solver.binding;
    }
    return BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_NONE;
}

static BallRigid3DConvexPersistenceStressFailureStage verify_lifecycle(
    StressWorld* state, int order, int frame,
    const BallRigid3DConvexWorldResult* result,
    BallRigid3DConvexPersistenceStressAuditSummary* summary) {
    (void)order;
    if (frame == STRESS_EXPIRY_CONFIRMED_FRAME) {
        unsigned long control_1 = 0, control_2 = 0;
        if (find_cache_pair(state, 0) != NULL ||
            !pair_generation(state, 1, &control_1) ||
            !pair_generation(state, 2, &control_2) ||
            control_1 != state->expiry_control_generations[0] ||
            control_2 != state->expiry_control_generations[1])
            return BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_EXPIRY_ISOLATION;
        double stale = 0.0;
        if (ball_rigid3d_contact_cache_read_impulse(&state->world.contact_cache,
                &state->expiry_binding, 0, &stale))
            return BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_STALE_BINDING;
        ++summary->expiry_events;
        ++summary->expiry_isolation_checks;
        ++summary->stale_expiry_binding_rejections;
    }
    if (frame == STRESS_REENTRY_FRAME) {
        unsigned long generation = 0, control_1 = 0, control_2 = 0;
        if (!pair_generation(state, 0, &generation) ||
            generation == state->expiry_pair_generation ||
            !pair_generation(state, 1, &control_1) ||
            !pair_generation(state, 2, &control_2) ||
            control_1 != state->expiry_control_generations[0] ||
            control_2 != state->expiry_control_generations[1])
            return BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_EXPIRY_ISOLATION;
        ++summary->reentry_events;
        ++summary->expiry_isolation_checks;
    }
    if (frame == STRESS_SCALE_RESET_FRAME) {
        unsigned long control_0 = 0, control_2 = 0;
        if (result->cache_scale_resets != 1 ||
            !pair_generation(state, 0, &control_0) ||
            !pair_generation(state, 2, &control_2) ||
            control_0 != state->scale_control_generations[0] ||
            control_2 != state->scale_control_generations[1])
            return BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_SCALE_ISOLATION;
        double stale = 0.0;
        if (ball_rigid3d_contact_cache_read_impulse(&state->world.contact_cache,
                &state->scale_binding, 0, &stale))
            return BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_STALE_BINDING;
        ++summary->scale_reset_events;
        ++summary->scale_isolation_checks;
        ++summary->stale_scale_binding_rejections;
    }
    return BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_NONE;
}

static BallRigid3DConvexPersistenceStressFailureStage accumulate_world_frame(
    StressWorld* state, int order, int frame,
    const BallRigid3DConvexWorldResult* result,
    const StressFrameSnapshot* snapshot,
    BallRigid3DConvexPersistenceStressAuditSummary* summary) {
    const int expected_constraints = frame >= STRESS_EXPIRY_BEGIN_FRAME &&
        frame < STRESS_REENTRY_FRAME ? 2 : 3;
    if (result->constraints_solved != expected_constraints ||
        snapshot->constraint_count != expected_constraints ||
        result->failure_kind != BALL_RIGID3D_CONVEX_WORLD_FAILURE_NONE) {
        fprintf(stderr,
            "convex persistence stress constraint detail order=%d frame=%d expected=%d world_constraints=%d solved=%d broadphase=%d overlap=%d shallow=%d failure=%s\n",
            order, frame, expected_constraints, snapshot->constraint_count,
            result->constraints_solved, result->broadphase_candidates,
            result->overlap_pairs, result->shallow_overlap_skips,
            ball_rigid3d_convex_constraint_world_failure_name(
                result->failure_kind));
        return BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_CONSTRAINT_SET;
    }
    ++summary->world_steps;
    summary->constraints_solved += result->constraints_solved;
    summary->manifold_points += result->manifold_points;
    summary->exact_cache_matches += result->exact_cache_matches;
    summary->anchor_cache_matches += result->anchor_cache_matches;
    summary->new_cache_points += result->new_cache_points;
    if (result->constraints_solved > 0) {
        if (summary->minimum_contact_anchor_scale == 0.0 ||
            result->minimum_contact_anchor_scale <
                summary->minimum_contact_anchor_scale)
            summary->minimum_contact_anchor_scale =
                result->minimum_contact_anchor_scale;
        update_max(&summary->maximum_contact_anchor_scale,
            result->maximum_contact_anchor_scale);
    }
    for (int pair = 0; pair < STRESS_PAIR_COUNT; ++pair) {
        const bool absent = pair == 0 && frame >= STRESS_EXPIRY_BEGIN_FRAME &&
            frame < STRESS_REENTRY_FRAME;
        if (absent) {
            if (snapshot->pair_present[pair]) return
                BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_CONSTRAINT_SET;
            continue;
        }
        if (!snapshot->pair_present[pair]) return
            BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_CONSTRAINT_SET;
        const bool eligible = frame > 0 && frame != STRESS_REENTRY_FRAME &&
            frame != STRESS_SCALE_RESET_FRAME;
        if (eligible) {
            ++summary->eligible_warm_pair_frames;
            if (snapshot->pair_result[pair].warm_started_points > 0)
                ++summary->warm_pair_frames;
        }
        const double scale = snapshot->pair_result[pair].contact_anchor_scale;
        if (!(scale > 0.0) || !isfinite(scale)) return
            BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_RESPONSE;
        update_max(&summary->maximum_normalized_penetration,
            snapshot->normalized_penetration[pair]);
    }
    for (int pair = 0; pair < STRESS_PAIR_COUNT; ++pair) {
        const BallRigidBody3D* body = &state->dynamics[pair];
        if (!body_finite(body)) return
            BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_RESPONSE;
        ++summary->finite_response_checks;
        update_max(&summary->maximum_linear_speed_mps, length(body->velocity_mps));
        update_max(&summary->maximum_angular_speed_radps,
            length(body->angular_velocity_radps));
    }
    return verify_lifecycle(state, order, frame, result, summary);
}

const char* ball_rigid3d_convex_persistence_stress_failure_stage_name(
    BallRigid3DConvexPersistenceStressFailureStage stage) {
    switch (stage) {
        case BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_NONE: return "none";
        case BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_PROFILE: return "profile";
        case BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_FIXTURE: return "fixture";
        case BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_WORLD_STEP: return "world_step";
        case BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_CONSTRAINT_SET: return "constraint_set";
        case BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_WARM_START: return "warm_start";
        case BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_EXPIRY_ISOLATION: return "expiry_isolation";
        case BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_SCALE_ISOLATION: return "scale_isolation";
        case BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_STALE_BINDING: return "stale_binding";
        case BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_REGISTRATION_ORDER: return "registration_order";
        case BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_RESPONSE: return "response";
        case BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_CHURN: return "churn";
    }
    return "unknown";
}

bool ball_rigid3d_convex_persistence_stress_audit_run(const char* profile_name,
    BallRigid3DConvexPersistenceStressAuditSummary* out_summary) {
    if (out_summary == NULL) return false;
    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->profile_name = profile_name ? profile_name : "none";
    const bool z_up = profile_name != NULL &&
        strcmp(profile_name, "heterogeneous_persistence_z_up_v2") == 0;
    out_summary->coordinate_system = z_up ? "right_handed_z_up_meters" :
        "right_handed_y_up_meters";
    out_summary->frames_per_order = STRESS_FRAME_COUNT;
    out_summary->order_variants = STRESS_ORDER_COUNT;
    out_summary->bodies_per_world = STRESS_BODY_COUNT;
    out_summary->simultaneous_pairs = STRESS_PAIR_COUNT;
    out_summary->first_failure_order = -1;
    out_summary->first_failure_pair = -1;
    out_summary->first_failure_frame = -1;
    if (profile_name == NULL ||
        (strcmp(profile_name, "heterogeneous_persistence_v1") != 0 && !z_up)) {
        record_failure(out_summary,
            BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_PROFILE,
            -1, -1, -1);
        return true;
    }
    StressWorld worlds[STRESS_ORDER_COUNT];
    if (!init_world(&worlds[0], false, z_up) ||
        !init_world(&worlds[1], true, z_up)) {
        record_failure(out_summary,
            BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_FIXTURE,
            -1, -1, -1);
        return true;
    }
    BallRigid3DConvexWorldConfig config =
        ball_rigid3d_convex_constraint_world_default_config();
    config.pair_solver.restitution = 0.0;
    config.pair_solver.enable_friction = false;
    for (int frame = 0; frame < STRESS_FRAME_COUNT; ++frame) {
        BallRigid3DConvexWorldResult results[STRESS_ORDER_COUNT];
        StressFrameSnapshot snapshots[STRESS_ORDER_COUNT];
        for (int order = 0; order < STRESS_ORDER_COUNT; ++order) {
            if (!script_frame(&worlds[order], frame)) {
                record_failure(out_summary,
                    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_RESPONSE,
                    order, -1, frame);
                return true;
            }
            if (!ball_rigid3d_convex_constraint_world_prepare(
                    &worlds[order].world, (unsigned long)frame, &config)) {
                record_failure(out_summary,
                    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_WORLD_STEP,
                    order, -1, frame);
                return true;
            }
            const BallRigid3DConvexPersistenceStressFailureStage pre =
                capture_prepared_frame(&worlds[order], frame, &snapshots[order]);
            if (pre != BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_NONE) {
                record_failure(out_summary, pre, order, -1, frame);
                return true;
            }
            if (!ball_rigid3d_convex_constraint_world_solve_prepared(
                    &worlds[order].world, &results[order])) {
                record_failure(out_summary,
                    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_WORLD_STEP,
                    order, -1, frame);
                return true;
            }
            const BallRigid3DConvexPersistenceStressFailureStage stage =
                accumulate_world_frame(&worlds[order], order, frame,
                    &results[order], &snapshots[order], out_summary);
            if (stage != BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_NONE) {
                record_failure(out_summary, stage, order, -1, frame);
                return true;
            }
        }
        if (results[0].constraints_solved != results[1].constraints_solved ||
            results[0].manifold_points != results[1].manifold_points ||
            results[0].warm_started_points != results[1].warm_started_points ||
            results[0].new_cache_points != results[1].new_cache_points ||
            fabs(results[0].solved_impulse_kg_mps -
                results[1].solved_impulse_kg_mps) > 1.0e-11) {
            record_failure(out_summary,
                BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_REGISTRATION_ORDER,
                -1, -1, frame);
            return true;
        }
        for (int pair = 0; pair < STRESS_PAIR_COUNT; ++pair) {
            const double delta = body_delta(&worlds[0].dynamics[pair],
                &worlds[1].dynamics[pair]);
            update_max(&out_summary->maximum_registration_state_delta, delta);
            if (!isfinite(delta) || delta > 1.0e-10) {
                record_failure(out_summary,
                    BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_REGISTRATION_ORDER,
                    -1, pair, frame);
                return true;
            }
        }
        ++out_summary->registration_order_checks;
    }
    out_summary->warm_pair_retention_ratio =
        out_summary->eligible_warm_pair_frames > 0
        ? (double)out_summary->warm_pair_frames /
            (double)out_summary->eligible_warm_pair_frames : 0.0;
    out_summary->anchor_churn_ratio = out_summary->manifold_points > 0
        ? (double)out_summary->new_cache_points /
            (double)out_summary->manifold_points : 1.0;
    if (out_summary->warm_pair_retention_ratio < 0.95) {
        record_failure(out_summary,
            BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_WARM_START,
            -1, -1, STRESS_FRAME_COUNT);
    } else if (out_summary->anchor_churn_ratio > 0.15) {
        record_failure(out_summary,
            BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_CHURN,
            -1, -1, STRESS_FRAME_COUNT);
    }
    return true;
}

bool ball_rigid3d_convex_persistence_stress_audit_summary_validate(
    const BallRigid3DConvexPersistenceStressAuditSummary* summary) {
    const int expected_constraints = STRESS_ORDER_COUNT *
        (STRESS_PAIR_COUNT * STRESS_FRAME_COUNT -
            (STRESS_REENTRY_FRAME - STRESS_EXPIRY_BEGIN_FRAME));
    return summary != NULL && summary->profile_name != NULL &&
        summary->coordinate_system != NULL &&
        (strcmp(summary->profile_name, "heterogeneous_persistence_v1") == 0 ||
         strcmp(summary->profile_name, "heterogeneous_persistence_z_up_v2") == 0) &&
        summary->frames_per_order == STRESS_FRAME_COUNT &&
        summary->order_variants == STRESS_ORDER_COUNT &&
        summary->bodies_per_world == STRESS_BODY_COUNT &&
        summary->simultaneous_pairs == STRESS_PAIR_COUNT &&
        summary->world_steps == STRESS_FRAME_COUNT * STRESS_ORDER_COUNT &&
        summary->constraints_solved == expected_constraints &&
        summary->manifold_points >= summary->constraints_solved &&
        summary->eligible_warm_pair_frames > 0 &&
        summary->warm_pair_frames > 0 &&
        summary->warm_pair_retention_ratio >= 0.95 &&
        summary->anchor_churn_ratio <= 0.15 &&
        summary->exact_cache_matches + summary->anchor_cache_matches > 0 &&
        summary->expiry_events == STRESS_ORDER_COUNT &&
        summary->reentry_events == STRESS_ORDER_COUNT &&
        summary->scale_reset_events == STRESS_ORDER_COUNT &&
        summary->expiry_isolation_checks == 2 * STRESS_ORDER_COUNT &&
        summary->scale_isolation_checks == STRESS_ORDER_COUNT &&
        summary->stale_expiry_binding_rejections == STRESS_ORDER_COUNT &&
        summary->stale_scale_binding_rejections == STRESS_ORDER_COUNT &&
        summary->registration_order_checks == STRESS_FRAME_COUNT &&
        summary->finite_response_checks == STRESS_FRAME_COUNT *
            STRESS_ORDER_COUNT * STRESS_PAIR_COUNT &&
        isfinite(summary->minimum_contact_anchor_scale) &&
        summary->minimum_contact_anchor_scale > 0.0 &&
        isfinite(summary->maximum_contact_anchor_scale) &&
        summary->maximum_contact_anchor_scale >=
            summary->minimum_contact_anchor_scale &&
        isfinite(summary->maximum_normalized_penetration) &&
        isfinite(summary->maximum_linear_speed_mps) &&
        isfinite(summary->maximum_angular_speed_radps) &&
        isfinite(summary->maximum_registration_state_delta) &&
        summary->maximum_registration_state_delta <= 1.0e-10 &&
        summary->failures == 0 && summary->first_failure_stage ==
            BALL_RIGID3D_CONVEX_PERSISTENCE_STRESS_FAILURE_NONE;
}

bool ball_rigid3d_convex_persistence_stress_audit_summary_write(
    const BallRigid3DConvexPersistenceStressAuditSummary* summary,
    char* buffer, size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) return false;
    const int written = snprintf(buffer, buffer_size,
        "convex_persistence_stress profile=%s coordinate_system=%s frames=%d orders=%d bodies=%d pairs=%d world_steps=%d constraints=%d points=%d eligible_warm=%d warm_pairs=%d exact=%d anchor=%d new=%d expiry=%d reentry=%d scale_resets=%d expiry_isolation=%d scale_isolation=%d stale_expiry=%d stale_scale=%d order_checks=%d finite_checks=%d warm_ratio=%.12g churn_ratio=%.12g scale_min=%.12g scale_max=%.12g max_normalized_depth=%.12g max_linear_speed=%.12gmps max_angular_speed=%.12gradps max_order_delta=%.12g failures=%d first_stage=%s first_order=%d first_pair=%d first_frame=%d\n",
        summary->profile_name, summary->coordinate_system,
        summary->frames_per_order,
        summary->order_variants, summary->bodies_per_world,
        summary->simultaneous_pairs, summary->world_steps,
        summary->constraints_solved, summary->manifold_points,
        summary->eligible_warm_pair_frames, summary->warm_pair_frames,
        summary->exact_cache_matches, summary->anchor_cache_matches,
        summary->new_cache_points, summary->expiry_events,
        summary->reentry_events, summary->scale_reset_events,
        summary->expiry_isolation_checks, summary->scale_isolation_checks,
        summary->stale_expiry_binding_rejections,
        summary->stale_scale_binding_rejections,
        summary->registration_order_checks, summary->finite_response_checks,
        summary->warm_pair_retention_ratio, summary->anchor_churn_ratio,
        summary->minimum_contact_anchor_scale,
        summary->maximum_contact_anchor_scale,
        summary->maximum_normalized_penetration,
        summary->maximum_linear_speed_mps,
        summary->maximum_angular_speed_radps,
        summary->maximum_registration_state_delta, summary->failures,
        ball_rigid3d_convex_persistence_stress_failure_stage_name(
            summary->first_failure_stage),
        summary->first_failure_order, summary->first_failure_pair,
        summary->first_failure_frame);
    return written >= 0 && (size_t)written < buffer_size;
}
