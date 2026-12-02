#include "physics/rigid3d/rigid_collision_scenario_s6_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "physics/rigid3d/rigid_collision_scenario_manifest_guard_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_visual_recorder_3d.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"

enum { S6_BODY_A_ID = 3960, S6_BODY_B_ID = 3961 };

typedef struct S6Sample {
    uint64_t tick;
    BallCollisionVec3 position_a;
    BallCollisionVec3 velocity_a;
    BallCollisionVec3 angular_a;
    BallCollisionVec3 velocity_b;
    double penetration;
    double impulse;
    double correction;
    double kinetic_energy;
    size_t child_a;
    size_t child_b;
} S6Sample;

static BallCollisionQuat3D matrix_quaternion(BallCollisionMat3D matrix) {
    BallCollisionQuat3D q;
    const double trace = matrix.m[0][0] + matrix.m[1][1] + matrix.m[2][2];
    if (trace > 0.0) {
        const double s = 2.0 * sqrt(trace + 1.0);
        q = (BallCollisionQuat3D){.w = .25 * s,
            .x = (matrix.m[2][1] - matrix.m[1][2]) / s,
            .y = (matrix.m[0][2] - matrix.m[2][0]) / s,
            .z = (matrix.m[1][0] - matrix.m[0][1]) / s};
    } else if (matrix.m[0][0] > matrix.m[1][1] &&
               matrix.m[0][0] > matrix.m[2][2]) {
        const double s = 2.0 * sqrt(1.0 + matrix.m[0][0] -
                                    matrix.m[1][1] - matrix.m[2][2]);
        q = (BallCollisionQuat3D){
            .w = (matrix.m[2][1] - matrix.m[1][2]) / s, .x = .25 * s,
            .y = (matrix.m[0][1] + matrix.m[1][0]) / s,
            .z = (matrix.m[0][2] + matrix.m[2][0]) / s};
    } else if (matrix.m[1][1] > matrix.m[2][2]) {
        const double s = 2.0 * sqrt(1.0 + matrix.m[1][1] -
                                    matrix.m[0][0] - matrix.m[2][2]);
        q = (BallCollisionQuat3D){
            .w = (matrix.m[0][2] - matrix.m[2][0]) / s,
            .x = (matrix.m[0][1] + matrix.m[1][0]) / s, .y = .25 * s,
            .z = (matrix.m[1][2] + matrix.m[2][1]) / s};
    } else {
        const double s = 2.0 * sqrt(1.0 + matrix.m[2][2] -
                                    matrix.m[0][0] - matrix.m[1][1]);
        q = (BallCollisionQuat3D){
            .w = (matrix.m[1][0] - matrix.m[0][1]) / s,
            .x = (matrix.m[0][2] + matrix.m[2][0]) / s,
            .y = (matrix.m[1][2] + matrix.m[2][1]) / s, .z = .25 * s};
    }
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    q = (BallCollisionQuat3D){q.w/length, q.x/length, q.y/length, q.z/length};
    if (q.w < 0.0)
        q = (BallCollisionQuat3D){-q.w, -q.x, -q.y, -q.z};
    return q;
}

static BallCollisionQuat3D quaternion_mul(BallCollisionQuat3D a,
                                          BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w - a.x*b.x - a.y*b.y - a.z*b.z,
        a.w*b.x + a.x*b.w + a.y*b.z - a.z*b.y,
        a.w*b.y - a.x*b.z + a.y*b.w + a.z*b.x,
        a.w*b.z + a.x*b.y - a.y*b.x + a.z*b.w};
}

static double vec_length(BallCollisionVec3 value) {
    return sqrt(ball_collision_geometry_vec3_dot(value, value));
}

static double body_kinetic_energy(const BallRigidBody3D* body) {
    const BallCollisionVec3 v = body->velocity_mps;
    const BallCollisionVec3 w = body->angular_velocity_radps;
    return .5 * body->mass_kg * ball_collision_geometry_vec3_dot(v, v) +
        .5 * (body->inertia_kg_m2.x*w.x*w.x +
              body->inertia_kg_m2.y*w.y*w.y +
              body->inertia_kg_m2.z*w.z*w.z);
}

static double pair_kinetic_energy(const BallRigidBody3D* a,
                                  const BallRigidBody3D* b) {
    return body_kinetic_energy(a) + body_kinetic_energy(b);
}

static BallCollisionVec3 pair_momentum(const BallRigidBody3D* a,
                                       const BallRigidBody3D* b) {
    return ball_collision_geometry_vec3_add(
        ball_collision_geometry_vec3_scale(a->velocity_mps, a->mass_kg),
        ball_collision_geometry_vec3_scale(b->velocity_mps, b->mass_kg));
}

static bool compound_projection(const BallRigid3DCompoundBody* body,
                                BallCollisionVec3 direction,
                                double* minimum,
                                double* maximum) {
    if (!body || !minimum || !maximum) return false;
    double lo = INFINITY, hi = -INFINITY;
    const BallCollisionVec3 opposite =
        ball_collision_geometry_vec3_scale(direction, -1.0);
    for (size_t child = 0; child < body->compound->child_count; ++child) {
        BallGjkShape3D shape;
        BallCollisionVec3 low_point, high_point;
        if (!ball_rigid3d_compound_body_child_shape(body, child, &shape) ||
            !ball_gjk_shape_support_3d(&shape, direction, &high_point) ||
            !ball_gjk_shape_support_3d(&shape, opposite, &low_point))
            return false;
        hi = fmax(hi, ball_collision_geometry_vec3_dot(high_point, direction));
        lo = fmin(lo, ball_collision_geometry_vec3_dot(low_point, direction));
    }
    *minimum = lo;
    *maximum = hi;
    return isfinite(lo) && isfinite(hi) && hi > lo;
}

static bool append_event(BallRigidCollisionScenarioTrace3D* trace,
                         BallRigidCollisionScenarioEventKind3D kind,
                         const S6Sample* sample,
                         const char* child_a_id,
                         const char* child_b_id) {
    BallRigidCollisionScenarioEvent3D event = {
        .tick = sample->tick,
        .kind = kind,
        .query_kind = kind == BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_BEGIN ||
                      kind == BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_MAXIMUM_COMPRESSION ||
                      kind == BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_RESPONSE_APPLIED
            ? BALL_CONVEX_PENETRATION_3D_OVERLAP
            : BALL_CONVEX_PENETRATION_3D_SEPARATED,
        .penetration_depth_m = sample->penetration,
        .normal_impulse_kg_mps = sample->impulse,
        .position_correction_m = sample->correction,
        .kinetic_energy_j = sample->kinetic_energy,
        .body_position_m = sample->position_a,
        .body_velocity_mps = sample->velocity_a,
        .body_angular_velocity_radps = sample->angular_a};
    if (child_a_id && child_b_id) {
        snprintf(event.child_a_id, sizeof(event.child_a_id), "%s", child_a_id);
        snprintf(event.child_b_id, sizeof(event.child_b_id), "%s", child_b_id);
    }
    return ball_rigid_collision_scenario_trace_3d_append(trace, &event);
}

bool ball_rigid_collision_scenario_s6_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS6Descriptor3D* output) {
    if (!output || role < BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE ||
        role > BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT)
        return false;
    *output = (BallRigidCollisionScenarioS6Descriptor3D){
        .base = {
            .schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_3D,
            .scenario_version = 1,
            .kind = BALL_RIGID_COLLISION_SCENARIO_3D_S6_COMPOUND_PAIR_AIRBORNE,
            .fixture_id = BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET,
            .representation_role = role,
            .required_representation_capabilities =
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY |
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_SEMANTIC_REGIONS |
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND,
            .placement = BALL_RIGID_COLLISION_SCENARIO_PLACEMENT_3D_SEPARATED,
            .placement_axis = 2,
            .expected_query_kind = BALL_CONVEX_PENETRATION_3D_OVERLAP},
        .initial_gap_relative = .55,
        .body_speed_mps = 1.5,
        .body_mass_kg = 1.0,
        .floor_clearance_relative = 5.0,
        .fixed_dt_s = 1.0 / 240.0,
        .maximum_ticks = 480,
        .post_contact_ticks = 12,
        .restitution = .4,
        .friction = .10,
        .maximum_penetration_relative = .08,
        .minimum_response_impulse_kg_mps = .10,
        .maximum_correction_relative = .08,
        .maximum_energy_gain_relative = .05,
        .maximum_momentum_error_kg_mps = 1e-8,
        .minimum_body_velocity_change_mps = .25,
        .minimum_separation_speed_mps = .20,
        .minimum_floor_clearance_relative = 1.0};
    snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
             "s6_v1_C1_%s_equal_mass_airborne_pair",
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                 ? "authored_reference" : "compiler_output");
    return ball_rigid_collision_scenario_s6_descriptor_validate_3d(output);
}

bool ball_rigid_collision_scenario_s6_z_up_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS6Descriptor3D* output) {
    if (!ball_rigid_collision_scenario_s6_descriptor_3d(role, output))
        return false;
    output->base.schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_Z_UP_3D;
    output->base.scenario_version = 2;
    output->base.coordinate_system =
        BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D;
    output->base.placement_axis = 1;
    snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
             "s6_z_up_v2_C1_%s_equal_mass_airborne_pair",
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                 ? "authored_reference" : "compiler_output");
    return ball_rigid_collision_scenario_s6_descriptor_validate_3d(output);
}

bool ball_rigid_collision_scenario_s6_descriptor_validate_3d(
    const BallRigidCollisionScenarioS6Descriptor3D* d) {
    const bool native_z_up = d && d->base.coordinate_system &&
        strcmp(d->base.coordinate_system,
               BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D) == 0;
    return d && ball_rigid_collision_scenario_descriptor_3d_validate(&d->base) &&
        d->base.kind == BALL_RIGID_COLLISION_SCENARIO_3D_S6_COMPOUND_PAIR_AIRBORNE &&
        d->base.fixture_id == BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET &&
        d->base.placement_axis == (native_z_up ? 1 : 2) &&
        d->initial_gap_relative > 0.0 &&
        d->body_speed_mps > 0.0 && d->body_mass_kg > 0.0 &&
        d->floor_clearance_relative > d->minimum_floor_clearance_relative &&
        d->fixed_dt_s > 0.0 && d->maximum_ticks > d->post_contact_ticks &&
        d->post_contact_ticks > 0 && d->restitution >= 0.0 &&
        d->restitution <= 1.0 && d->friction >= 0.0 &&
        d->maximum_penetration_relative > 0.0 &&
        d->minimum_response_impulse_kg_mps > 0.0 &&
        d->maximum_correction_relative > 0.0 &&
        d->maximum_energy_gain_relative >= 0.0 &&
        d->maximum_momentum_error_kg_mps > 0.0 &&
        d->minimum_body_velocity_change_mps > 0.0 &&
        d->minimum_separation_speed_mps > 0.0 &&
        d->minimum_floor_clearance_relative > 0.0;
}

static void sample_contact_children(
    const BallRigid3DCompoundWorldStepResult* step,
    S6Sample* sample) {
    sample->child_a = SIZE_MAX;
    sample->child_b = SIZE_MAX;
    for (size_t i = 0; i < step->constraints_solved; ++i) {
        const BallRigid3DCompoundWorldConstraintResult* constraint =
            &step->constraints[i];
        if (constraint->contacts.contact_count == 0) continue;
        const BallRigidCompoundContactPoint3D* contact =
            &constraint->contacts.contacts[0];
        if (constraint->body_a_id == S6_BODY_A_ID &&
            constraint->body_b_id == S6_BODY_B_ID) {
            sample->child_a = contact->child_a;
            sample->child_b = contact->child_b;
            return;
        }
        if (constraint->body_a_id == S6_BODY_B_ID &&
            constraint->body_b_id == S6_BODY_A_ID) {
            sample->child_a = contact->child_b;
            sample->child_b = contact->child_a;
            return;
        }
    }
}

bool ball_rigid_collision_scenario_s6_run_3d(
    const BallRigidCollisionScenarioS6Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS6Result3D* output) {
    if (!descriptor || !set || !output) return false;
    BallRigidCollisionScenarioS6Result3D result = {0};
    result.descriptor = *descriptor;
    result.acceptance.required_checks =
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_MANIFEST |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DESCRIPTOR |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_INITIAL_STATE |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_EXPECTED_TRACE |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DEPTH_BOUNDS |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_IMPULSE_BOUNDS |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_CORRECTION_BOUNDS |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_ENERGY_BOUNDS |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_POSTCONDITION |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_NO_EARLY_FLOOR |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_PAIR_MOMENTUM;
    if (!ball_rigid_collision_scenario_s6_descriptor_validate_3d(descriptor) ||
        !set->fixture || set->fixture->id != descriptor->base.fixture_id) {
        result.acceptance.defect_route =
            BALL_RIGID_COLLISION_SCENARIO_DEFECT_3D_PRESET_AUTHORING;
        ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
        *output = result;
        return true;
    }
    result.acceptance.passed_checks |=
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DESCRIPTOR;
    const bool native_z_up = descriptor->base.coordinate_system &&
        strcmp(descriptor->base.coordinate_system,
               BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D) == 0;
    const bool representation_valid = native_z_up
        ? ball_rigid_collision_scenario_representation_set_z_up_3d_validate(
              set, descriptor->base.required_representation_capabilities)
        : ball_rigid_collision_scenario_representation_set_3d_validate(
              set, descriptor->base.required_representation_capabilities);
    if (!representation_valid) {
        ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
        *output = result;
        return true;
    }
    result.acceptance.passed_checks |=
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_MANIFEST;
    const BallCollisionRepresentationView3D* view =
        &set->views[(size_t)descriptor->base.representation_role];
    if (!view || !view->compound) return false;
    const double characteristic = set->fixture->thickness_m;
    if (!(characteristic > 0.0)) return false;
    result.evidence.characteristic_length_m = characteristic;
    const double gap = descriptor->initial_gap_relative * characteristic;
    const BallCollisionVec3 axis = native_z_up
        ? ball_collision_vec3(0.0, -1.0, 0.0)
        : ball_collision_vec3(0.0, 0.0, 1.0);
    const BallCollisionVec3 floor_axis = native_z_up
        ? ball_collision_vec3(0.0, 0.0, 1.0)
        : ball_collision_vec3(0.0, 1.0, 0.0);
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(
        descriptor->restitution, descriptor->friction);
    BallRigid3DCompoundBody body_a, body_b;
    bool ok = ball_rigid3d_compound_body_init_dynamic(
        &body_a, S6_BODY_A_ID, view->compound,
        ball_collision_vec3(0.0, 0.0, 0.0),
        ball_collision_geometry_vec3_scale(axis, descriptor->body_speed_mps),
        descriptor->body_mass_kg, material) &&
        ball_rigid3d_compound_body_init_dynamic(
        &body_b, S6_BODY_B_ID, view->compound,
        ball_collision_vec3(0.0, 0.0, 0.0),
        ball_collision_geometry_vec3_scale(axis, -descriptor->body_speed_mps),
        descriptor->body_mass_kg, material);
    if (!ok) return false;
    const BallCollisionQuat3D source_orientation =
        matrix_quaternion(set->source_principal_frame.principal_to_source);
    const BallCollisionQuat3D mirror_y = native_z_up
        ? (BallCollisionQuat3D){0.0, 0.0, 0.0, 1.0}
        : (BallCollisionQuat3D){0.0, 0.0, 1.0, 0.0};
    body_a.body.orientation = source_orientation;
    body_b.body.orientation = quaternion_mul(mirror_y, source_orientation);
    double a_min, a_max, b_min, b_max, a_floor_min, a_floor_max,
           b_floor_min, b_floor_max;
    if (!ball_rigid3d_compound_body_validate(&body_a) ||
        !ball_rigid3d_compound_body_validate(&body_b) ||
        !compound_projection(&body_a, axis, &a_min, &a_max) ||
        !compound_projection(&body_b, axis, &b_min, &b_max) ||
        !compound_projection(&body_a, floor_axis, &a_floor_min, &a_floor_max) ||
        !compound_projection(&body_b, floor_axis, &b_floor_min, &b_floor_max))
        return false;
    const double center_distance = gap + a_max - b_min;
    const double floor_min = fmin(a_floor_min, b_floor_min);
    const double floor_offset = descriptor->floor_clearance_relative * characteristic -
        floor_min;
    body_a.body.position_m = ball_collision_geometry_vec3_add(
        ball_collision_geometry_vec3_scale(floor_axis, floor_offset),
        ball_collision_geometry_vec3_scale(axis, -.5 * center_distance));
    body_b.body.position_m = ball_collision_geometry_vec3_add(
        ball_collision_geometry_vec3_scale(floor_axis, floor_offset),
        ball_collision_geometry_vec3_scale(axis, .5 * center_distance));
    const double observed_gap =
        ball_collision_geometry_vec3_dot(body_b.body.position_m, axis) + b_min -
        (ball_collision_geometry_vec3_dot(body_a.body.position_m, axis) + a_max);
    result.evidence.minimum_floor_clearance_m = floor_offset + floor_min;
    if (fabs(observed_gap - gap) <= fmax(1e-10, characteristic * 1e-10) &&
        result.evidence.minimum_floor_clearance_m >=
            descriptor->minimum_floor_clearance_relative * characteristic)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_INITIAL_STATE;
    BallRigid3DCompoundConstraintWorld* world = malloc(sizeof(*world));
    BallRigid3DCompoundWorldStepResult* step = malloc(sizeof(*step));
    if (!world || !step) { free(step); free(world); return false; }
    ball_rigid3d_compound_constraint_world_init(world);
    if (!ball_rigid3d_compound_constraint_world_add_body(world, &body_a) ||
        !ball_rigid3d_compound_constraint_world_add_body(world, &body_b)) {
        free(step); free(world); return false;
    }
    BallRigid3DCompoundWorldConfig config = native_z_up
        ? ball_rigid3d_compound_world_default_config()
        : ball_rigid3d_compound_world_legacy_y_up_config();
    config.contact_anchor_scale = characteristic;
    config.pair_solver.contact_anchor_scale = characteristic;
    config.child_aabb_padding_m = fmax(1e-10, characteristic * 1e-8);
    config.pair_solver.position_slop_m = characteristic * .0005;
    config.pair_solver.max_position_correction_m = characteristic * .5;
    config.deep_overlap_threshold_m = characteristic * .25;
    config.split_max_correction_m = characteristic * .05;
    S6Sample initial = {.position_a = body_a.body.position_m,
        .velocity_a = body_a.body.velocity_mps,
        .angular_a = body_a.body.angular_velocity_radps,
        .velocity_b = body_b.body.velocity_mps,
        .kinetic_energy = pair_kinetic_energy(&body_a.body, &body_b.body)};
    S6Sample approach = initial, first = {0}, maximum = {0}, end = {0},
             complete = {0};
    approach.tick = 1;
    result.evidence.initial_kinetic_energy_j = initial.kinetic_energy;
    result.evidence.maximum_kinetic_energy_j = initial.kinetic_energy;
    result.evidence.initial_linear_momentum_kg_mps = pair_momentum(
        &body_a.body, &body_b.body);
    const BallCollisionVec3 initial_velocity_a = body_a.body.velocity_mps;
    const BallCollisionVec3 initial_velocity_b = body_b.body.velocity_mps;
    bool contacted = false, contact_ended = false, completed = false;
    BallRigidCollisionVisualRecorder3D* recorder =
        ball_rigid_collision_visual_recorder_3d_active();
    if (recorder) {
        recorder->primary_kind = BALL_RIGID_COLLISION_VISUAL_BODY_3D_COMPOUND;
        recorder->primary_motion = BALL_RIGID_COLLISION_VISUAL_MOTION_3D_DYNAMIC;
        recorder->secondary_kind = BALL_RIGID_COLLISION_VISUAL_BODY_3D_COMPOUND;
        recorder->secondary_motion = BALL_RIGID_COLLISION_VISUAL_MOTION_3D_DYNAMIC;
        (void)ball_rigid_collision_visual_recorder_3d_capture(recorder, 0,
            &body_a, &body_b, BALL_CONVEX_PENETRATION_3D_SEPARATED,
            0.0, 0.0, 0.0, 0, SIZE_MAX,
            BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_NONE);
    }
    uint32_t post_ticks = 0;
    for (uint32_t tick = 1; tick <= descriptor->maximum_ticks; ++tick) {
        body_a.body.position_m = ball_collision_geometry_vec3_add(
            body_a.body.position_m,
            ball_collision_geometry_vec3_scale(body_a.body.velocity_mps,
                                               descriptor->fixed_dt_s));
        body_b.body.position_m = ball_collision_geometry_vec3_add(
            body_b.body.position_m,
            ball_collision_geometry_vec3_scale(body_b.body.velocity_mps,
                                               descriptor->fixed_dt_s));
        if (!ball_rigid_body_integrate_orientation_3d(
                &body_a.body, descriptor->fixed_dt_s) ||
            !ball_rigid_body_integrate_orientation_3d(
                &body_b.body, descriptor->fixed_dt_s) ||
            !ball_rigid3d_compound_constraint_world_step(
                world, tick, &config, step)) {
            free(step); free(world); return false;
        }
        S6Sample sample = {.tick = tick,
            .position_a = body_a.body.position_m,
            .velocity_a = body_a.body.velocity_mps,
            .angular_a = body_a.body.angular_velocity_radps,
            .velocity_b = body_b.body.velocity_mps,
            .penetration = step->maximum_penetration_m,
            .impulse = step->solved_impulse_kg_mps,
            .correction = step->maximum_split_correction_m,
            .kinetic_energy = pair_kinetic_energy(&body_a.body, &body_b.body)};
        sample_contact_children(step, &sample);
        if (recorder)
            (void)ball_rigid_collision_visual_recorder_3d_capture(recorder, tick,
                &body_a, &body_b, step->constraints_solved
                    ? BALL_CONVEX_PENETRATION_3D_OVERLAP
                    : BALL_CONVEX_PENETRATION_3D_SEPARATED,
                sample.penetration, sample.impulse, sample.correction, 0,
                SIZE_MAX, BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_NONE);
        for (size_t i = 0; i < step->constraints_solved; ++i)
            sample.correction = fmax(sample.correction,
                step->constraints[i].solver.position_correction_m);
        if (tick == 1) approach = sample;
        result.evidence.maximum_penetration_m = fmax(
            result.evidence.maximum_penetration_m, sample.penetration);
        result.evidence.maximum_normal_impulse_kg_mps = fmax(
            result.evidence.maximum_normal_impulse_kg_mps, sample.impulse);
        result.evidence.maximum_position_correction_m = fmax(
            result.evidence.maximum_position_correction_m, sample.correction);
        result.evidence.maximum_kinetic_energy_j = fmax(
            result.evidence.maximum_kinetic_energy_j, sample.kinetic_energy);
        const BallCollisionVec3 momentum = pair_momentum(
            &body_a.body, &body_b.body);
        result.evidence.maximum_momentum_error_kg_mps = fmax(
            result.evidence.maximum_momentum_error_kg_mps,
            vec_length(ball_collision_geometry_vec3_sub(
                momentum, result.evidence.initial_linear_momentum_kg_mps)));
        double current_a_floor_min, current_a_floor_max;
        double current_b_floor_min, current_b_floor_max;
        if (!compound_projection(&body_a, floor_axis,
                                 &current_a_floor_min, &current_a_floor_max) ||
            !compound_projection(&body_b, floor_axis,
                                 &current_b_floor_min, &current_b_floor_max)) {
            free(step); free(world); return false;
        }
        result.evidence.minimum_floor_clearance_m = fmin(
            result.evidence.minimum_floor_clearance_m,
            fmin(current_a_floor_min, current_b_floor_min));
        if (!contacted && step->constraints_solved) {
            contacted = true;
            first = sample;
            maximum = sample;
            result.evidence.first_contact_tick = tick;
        }
        if (step->constraints_solved &&
            sample.penetration >= maximum.penetration) {
            maximum = sample;
            result.evidence.maximum_compression_tick = tick;
        }
        if (contacted && !contact_ended && !step->constraints_solved) {
            contact_ended = true;
            end = sample;
            result.evidence.contact_end_tick = tick;
        }
        if (contact_ended && ++post_ticks >= descriptor->post_contact_ticks) {
            complete = sample;
            result.evidence.completion_tick = tick;
            completed = true;
            break;
        }
    }
    free(step);
    free(world);
    if (maximum.child_a < view->compound->child_count &&
        maximum.child_b < view->compound->child_count &&
        view->compound->children[maximum.child_a].asset &&
        view->compound->children[maximum.child_b].asset) {
        snprintf(result.evidence.body_a_contact_child_id,
                 sizeof(result.evidence.body_a_contact_child_id), "%s",
                 view->compound->children[maximum.child_a].asset->asset_id);
        snprintf(result.evidence.body_b_contact_child_id,
                 sizeof(result.evidence.body_b_contact_child_id), "%s",
                 view->compound->children[maximum.child_b].asset->asset_id);
    }
    result.evidence.final_kinetic_energy_j = pair_kinetic_energy(
        &body_a.body, &body_b.body);
    result.evidence.final_linear_momentum_kg_mps = pair_momentum(
        &body_a.body, &body_b.body);
    result.evidence.body_a_velocity_change_mps = vec_length(
        ball_collision_geometry_vec3_sub(body_a.body.velocity_mps,
                                         initial_velocity_a));
    result.evidence.body_b_velocity_change_mps = vec_length(
        ball_collision_geometry_vec3_sub(body_b.body.velocity_mps,
                                         initial_velocity_b));
    result.evidence.final_separation_speed_mps =
        ball_collision_geometry_vec3_dot(
            ball_collision_geometry_vec3_sub(body_b.body.velocity_mps,
                                             body_a.body.velocity_mps), axis);
    ball_rigid_collision_scenario_trace_3d_init(&result.trace);
    ok = append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED,
            &initial, NULL, NULL) &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_APPROACH_STARTED,
            &approach, NULL, NULL) && contacted &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_BEGIN,
            &first, result.evidence.body_a_contact_child_id,
            result.evidence.body_b_contact_child_id) &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_MAXIMUM_COMPRESSION,
            &maximum, result.evidence.body_a_contact_child_id,
            result.evidence.body_b_contact_child_id) &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_RESPONSE_APPLIED,
            &maximum, result.evidence.body_a_contact_child_id,
            result.evidence.body_b_contact_child_id) && contact_ended &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_END,
            &end, NULL, NULL) && completed &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_POSTCONDITION_COMPLETE,
            &complete, NULL, NULL) &&
         ball_rigid_collision_scenario_trace_3d_validate(&result.trace);
    const char* role_token = descriptor->base.representation_role ==
        BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
            ? "reference_region_" : "compiler_child_";
    if (ok && result.trace.event_count == 7 &&
        strstr(result.evidence.body_a_contact_child_id, role_token) &&
        strstr(result.evidence.body_b_contact_child_id, role_token))
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_EXPECTED_TRACE;
    if (result.evidence.maximum_penetration_m <=
        descriptor->maximum_penetration_relative * characteristic)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DEPTH_BOUNDS;
    if (result.evidence.maximum_normal_impulse_kg_mps >=
        descriptor->minimum_response_impulse_kg_mps)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_IMPULSE_BOUNDS;
    if (result.evidence.maximum_position_correction_m <=
        descriptor->maximum_correction_relative * characteristic)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_CORRECTION_BOUNDS;
    if (result.evidence.maximum_kinetic_energy_j <=
        result.evidence.initial_kinetic_energy_j *
            (1.0 + descriptor->maximum_energy_gain_relative))
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_ENERGY_BOUNDS;
    if (result.evidence.maximum_momentum_error_kg_mps <=
        descriptor->maximum_momentum_error_kg_mps)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_PAIR_MOMENTUM;
    if (completed &&
        result.evidence.body_a_velocity_change_mps >=
            descriptor->minimum_body_velocity_change_mps &&
        result.evidence.body_b_velocity_change_mps >=
            descriptor->minimum_body_velocity_change_mps &&
        result.evidence.final_separation_speed_mps >=
            descriptor->minimum_separation_speed_mps)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_POSTCONDITION;
    if (result.evidence.minimum_floor_clearance_m >=
        descriptor->minimum_floor_clearance_relative * characteristic)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_NO_EARLY_FLOOR;
    ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
    *output = result;
    return true;
}
