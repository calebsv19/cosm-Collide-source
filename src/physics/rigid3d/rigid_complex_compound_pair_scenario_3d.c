#include "physics/rigid3d/rigid_complex_compound_pair_scenario_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "physics/collision3d/collision_representation_fixture_3d.h"
#include "physics/collision3d/collision_representation_installed_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_visual_recorder_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_manifest_guard_3d.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"

enum { P40_C2_BODY_ID = 4002, P40_C4_BODY_ID = 4004 };

typedef struct P40Sample {
    uint64_t tick;
    BallCollisionVec3 position;
    BallCollisionQuat3D orientation;
    BallCollisionVec3 velocity;
    BallCollisionVec3 angular;
    double penetration;
    double impulse;
    double correction;
    double kinetic_energy;
    size_t c2_child;
    size_t c4_child;
} P40Sample;

typedef struct P40Observation {
    size_t tested_child_pairs;
    size_t overlap_child_pairs;
    size_t c2_child;
    size_t c4_child;
    double maximum_penetration_m;
} P40Observation;

static double vec_length(BallCollisionVec3 v) {
    return sqrt(ball_collision_geometry_vec3_dot(v, v));
}

static BallCollisionQuat3D matrix_quaternion(BallCollisionMat3D matrix) {
    BallCollisionQuat3D q;
    const double trace = matrix.m[0][0] + matrix.m[1][1] + matrix.m[2][2];
    if (trace > 0.0) {
        const double s = 2.0 * sqrt(trace + 1.0);
        q = (BallCollisionQuat3D){.w = .25*s,
            .x = (matrix.m[2][1]-matrix.m[1][2])/s,
            .y = (matrix.m[0][2]-matrix.m[2][0])/s,
            .z = (matrix.m[1][0]-matrix.m[0][1])/s};
    } else if (matrix.m[0][0] > matrix.m[1][1] &&
               matrix.m[0][0] > matrix.m[2][2]) {
        const double s = 2.0 * sqrt(1.0 + matrix.m[0][0] -
                                    matrix.m[1][1] - matrix.m[2][2]);
        q = (BallCollisionQuat3D){
            .w=(matrix.m[2][1]-matrix.m[1][2])/s, .x=.25*s,
            .y=(matrix.m[0][1]+matrix.m[1][0])/s,
            .z=(matrix.m[0][2]+matrix.m[2][0])/s};
    } else if (matrix.m[1][1] > matrix.m[2][2]) {
        const double s = 2.0 * sqrt(1.0 + matrix.m[1][1] -
                                    matrix.m[0][0] - matrix.m[2][2]);
        q = (BallCollisionQuat3D){
            .w=(matrix.m[0][2]-matrix.m[2][0])/s,
            .x=(matrix.m[0][1]+matrix.m[1][0])/s, .y=.25*s,
            .z=(matrix.m[1][2]+matrix.m[2][1])/s};
    } else {
        const double s = 2.0 * sqrt(1.0 + matrix.m[2][2] -
                                    matrix.m[0][0] - matrix.m[1][1]);
        q = (BallCollisionQuat3D){
            .w=(matrix.m[1][0]-matrix.m[0][1])/s,
            .x=(matrix.m[0][2]+matrix.m[2][0])/s,
            .y=(matrix.m[1][2]+matrix.m[2][1])/s, .z=.25*s};
    }
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (!(length > 0.0)) return (BallCollisionQuat3D){1.0, 0.0, 0.0, 0.0};
    q = (BallCollisionQuat3D){q.w/length, q.x/length, q.y/length, q.z/length};
    return q.w < 0.0
        ? (BallCollisionQuat3D){-q.w, -q.x, -q.y, -q.z} : q;
}

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a,
                                    BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static double body_energy(const BallRigidBody3D* body) {
    const BallCollisionVec3 v = body->velocity_mps;
    const BallCollisionVec3 w = body->angular_velocity_radps;
    return .5*body->mass_kg*ball_collision_geometry_vec3_dot(v, v) +
        .5*(body->inertia_kg_m2.x*w.x*w.x +
            body->inertia_kg_m2.y*w.y*w.y +
            body->inertia_kg_m2.z*w.z*w.z);
}

static double pair_energy(const BallRigid3DCompoundBody* a,
                          const BallRigid3DCompoundBody* b) {
    return body_energy(&a->body) + body_energy(&b->body);
}

static BallCollisionVec3 pair_momentum(const BallRigid3DCompoundBody* a,
                                       const BallRigid3DCompoundBody* b) {
    return ball_collision_geometry_vec3_add(
        ball_collision_geometry_vec3_scale(a->body.velocity_mps,
                                           a->body.mass_kg),
        ball_collision_geometry_vec3_scale(b->body.velocity_mps,
                                           b->body.mass_kg));
}

static bool compound_projection(const BallRigid3DCompoundBody* body,
                                BallCollisionVec3 direction,
                                double* minimum, double* maximum) {
    if (!body || !minimum || !maximum) return false;
    double lo = INFINITY, hi = -INFINITY;
    const BallCollisionVec3 opposite =
        ball_collision_geometry_vec3_scale(direction, -1.0);
    for (size_t child = 0; child < body->compound->child_count; ++child) {
        BallGjkShape3D shape;
        BallCollisionVec3 low, high;
        if (!ball_rigid3d_compound_body_child_shape(body, child, &shape) ||
            !ball_gjk_shape_support_3d(&shape, direction, &high) ||
            !ball_gjk_shape_support_3d(&shape, opposite, &low))
            return false;
        hi = fmax(hi, ball_collision_geometry_vec3_dot(high, direction));
        lo = fmin(lo, ball_collision_geometry_vec3_dot(low, direction));
    }
    *minimum = lo;
    *maximum = hi;
    return isfinite(lo) && isfinite(hi) && hi > lo;
}

static bool observe_pair(const BallRigid3DCompoundBody* c2,
                         const BallRigid3DCompoundBody* c4,
                         P40Observation* output) {
    if (!c2 || !c4 || !output) return false;
    P40Observation observation = {
        .c2_child = SIZE_MAX, .c4_child = SIZE_MAX};
    for (size_t i = 0; i < c2->compound->child_count; ++i) {
        BallGjkShape3D shape_c2;
        if (!ball_rigid3d_compound_body_child_shape(c2, i, &shape_c2))
            return false;
        for (size_t j = 0; j < c4->compound->child_count; ++j) {
            BallGjkShape3D shape_c4;
            BallConvexPenetrationResult3D query;
            if (!ball_rigid3d_compound_body_child_shape(c4, j, &shape_c4) ||
                !ball_convex_penetration_3d(
                    &shape_c2, &shape_c4, 64, &query))
                return false;
            ++observation.tested_child_pairs;
            if (query.kind != BALL_CONVEX_PENETRATION_3D_OVERLAP)
                continue;
            ++observation.overlap_child_pairs;
            if (observation.c2_child == SIZE_MAX ||
                query.penetration_depth_m >
                    observation.maximum_penetration_m) {
                observation.c2_child = i;
                observation.c4_child = j;
                observation.maximum_penetration_m =
                    query.penetration_depth_m;
            }
        }
    }
    *output = observation;
    return true;
}

static bool artifact_valid(
    const BallCollisionRepresentationArtifact3D* artifact,
    const char* calibration_id, BallCollisionRepresentationRole3D role) {
    const char* role_id = role ==
        BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
            ? "authored_reference" : "compiler_output";
    const unsigned required =
        BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY |
        BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_SEMANTIC_REGIONS |
        BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND;
    return artifact && artifact->owned.compound.child_count > 0 &&
        strcmp(artifact->metadata.manifest_sha256,
               BALL_COLLISION_REPRESENTATION_ACCEPTED_MANIFEST_SHA256) == 0 &&
        strcmp(artifact->metadata.calibration_id, calibration_id) == 0 &&
        strcmp(artifact->metadata.role_id, role_id) == 0 &&
        strcmp(artifact->metadata.status, "accepted") == 0 &&
        (artifact->metadata.capabilities & required) == required;
}

static void sample_children(
    const BallRigid3DCompoundWorldStepResult* step, P40Sample* sample) {
    sample->c2_child = SIZE_MAX;
    sample->c4_child = SIZE_MAX;
    for (size_t i = 0; i < step->constraints_solved; ++i) {
        const BallRigid3DCompoundWorldConstraintResult* c =
            &step->constraints[i];
        if (!c->contacts.contact_count) continue;
        const BallRigidCompoundContactPoint3D* p = &c->contacts.contacts[0];
        if (c->body_a_id == P40_C2_BODY_ID) {
            sample->c2_child = p->child_a;
            sample->c4_child = p->child_b;
        } else {
            sample->c2_child = p->child_b;
            sample->c4_child = p->child_a;
        }
        return;
    }
}

static bool append_event(BallRigidCollisionScenarioTrace3D* trace,
                         BallRigidCollisionScenarioEventKind3D kind,
                         const P40Sample* sample,
                         const char* c2_child, const char* c4_child) {
    BallRigidCollisionScenarioEvent3D event = {
        .tick = sample->tick, .kind = kind,
        .query_kind =
            kind >= BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_BEGIN &&
            kind <= BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_RESPONSE_APPLIED
                ? BALL_CONVEX_PENETRATION_3D_OVERLAP
                : BALL_CONVEX_PENETRATION_3D_SEPARATED,
        .penetration_depth_m = sample->penetration,
        .normal_impulse_kg_mps = sample->impulse,
        .position_correction_m = sample->correction,
        .kinetic_energy_j = sample->kinetic_energy,
        .body_position_m = sample->position,
        .body_orientation = sample->orientation,
        .body_velocity_mps = sample->velocity,
        .body_angular_velocity_radps = sample->angular};
    if (c2_child && c4_child) {
        snprintf(event.child_a_id, sizeof(event.child_a_id), "%s", c2_child);
        snprintf(event.child_b_id, sizeof(event.child_b_id), "%s", c4_child);
    }
    return ball_rigid_collision_scenario_trace_3d_append(trace, &event);
}

bool ball_rigid_complex_compound_pair_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidComplexCompoundPairDescriptor3D* output) {
    if (!output ||
        role < BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE ||
        role > BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT)
        return false;
    *output = (BallRigidComplexCompoundPairDescriptor3D){
        .base = {.schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_3D,
            .scenario_version = 1,
            .kind = BALL_RIGID_COLLISION_SCENARIO_3D_P40_C2_C4_RESPONSE,
            .fixture_id = BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C2_U_CHANNEL,
            .representation_role = role,
            .required_representation_capabilities =
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY |
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_SEMANTIC_REGIONS |
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND,
            .placement = BALL_RIGID_COLLISION_SCENARIO_PLACEMENT_3D_SEPARATED,
            .placement_axis = 0,
            .expected_query_kind = BALL_CONVEX_PENETRATION_3D_OVERLAP},
        .fixed_dt_s = 1.0/240.0, .maximum_ticks = 720,
        .separation_hold_ticks = 24, .minimum_contact_frames = 2,
        .initial_gap_m = .145, .off_axis_offset_m = .075,
        .c2_mass_kg = 1.5, .c4_mass_kg = 1.0, .c4_speed_mps = .75,
        .restitution = 0.0, .friction = .15,
        .maximum_penetration_m = .029,
        .maximum_energy_gain_relative = .05,
        .maximum_momentum_error_kg_mps = 1e-8,
        .minimum_velocity_change_mps = .05,
        .minimum_c4_angular_speed_radps = .005,
        .minimum_separation_speed_mps = .005};
    snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
             "p40_v1_C2_C4_%s_dynamic_response",
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                ? "authored_reference" : "compiler_output");
    return ball_rigid_complex_compound_pair_descriptor_validate_3d(output);
}

bool ball_rigid_complex_compound_pair_z_up_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidComplexCompoundPairDescriptor3D* output) {
    if (!ball_rigid_complex_compound_pair_descriptor_3d(role, output))
        return false;
    output->base.schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_Z_UP_3D;
    output->base.scenario_version = 2;
    output->base.coordinate_system =
        BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D;
    output->c4_speed_mps = .875;
    output->restitution = .05;
    snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
             "p40_z_up_v2_C2_C4_%s_dynamic_response",
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                ? "authored_reference" : "compiler_output");
    return ball_rigid_complex_compound_pair_descriptor_validate_3d(output);
}

bool ball_rigid_complex_compound_pair_descriptor_validate_3d(
    const BallRigidComplexCompoundPairDescriptor3D* d) {
    return d && ball_rigid_collision_scenario_descriptor_3d_validate(&d->base) &&
        d->base.kind == BALL_RIGID_COLLISION_SCENARIO_3D_P40_C2_C4_RESPONSE &&
        d->base.fixture_id == BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C2_U_CHANNEL &&
        d->base.placement_axis == 0 && d->fixed_dt_s > 0.0 &&
        d->maximum_ticks > d->separation_hold_ticks &&
        d->separation_hold_ticks > 0 && d->minimum_contact_frames >= 2 &&
        d->initial_gap_m > 0.0 && d->c2_mass_kg > 0.0 &&
        d->c4_mass_kg > 0.0 && d->c4_speed_mps > 0.0 &&
        d->restitution >= 0.0 && d->restitution <= 1.0 &&
        d->friction >= 0.0 && d->maximum_penetration_m > 0.0 &&
        d->maximum_energy_gain_relative >= 0.0 &&
        d->maximum_momentum_error_kg_mps > 0.0 &&
        d->minimum_velocity_change_mps > 0.0 &&
        d->minimum_c4_angular_speed_radps > 0.0 &&
        d->minimum_separation_speed_mps > 0.0;
}

bool ball_rigid_complex_compound_pair_run_3d(
    const BallRigidComplexCompoundPairDescriptor3D* descriptor,
    const BallCollisionRepresentationArtifact3D* c2,
    const BallCollisionRepresentationArtifact3D* c4,
    bool reverse_registration,
    BallRigidComplexCompoundPairResult3D* output) {
    if (!descriptor || !c2 || !c4 || !output) return false;
    BallRigidComplexCompoundPairResult3D result = {0};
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
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_ANGULAR_RESPONSE |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_PAIR_MOMENTUM;
    if (!ball_rigid_complex_compound_pair_descriptor_validate_3d(descriptor)) {
        result.acceptance.defect_route =
            BALL_RIGID_COLLISION_SCENARIO_DEFECT_3D_PRESET_AUTHORING;
        ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
        *output = result;
        return true;
    }
    result.acceptance.passed_checks |=
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DESCRIPTOR;
    if (!artifact_valid(c2, "C2", descriptor->base.representation_role) ||
        !artifact_valid(c4, "C4", descriptor->base.representation_role)) {
        ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
        *output = result;
        return true;
    }
    result.acceptance.passed_checks |=
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_MANIFEST;

    const bool native_z_up = descriptor->base.coordinate_system &&
        strcmp(descriptor->base.coordinate_system,
               BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D) == 0;
    const BallCollisionVec3 axis = ball_collision_vec3(1.0, 0.0, 0.0);
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(
        descriptor->restitution, descriptor->friction);
    BallRigid3DCompoundBody body_c2, body_c4;
    if (!ball_rigid3d_compound_body_init_dynamic(
            &body_c2, P40_C2_BODY_ID, &c2->owned.compound,
            ball_collision_vec3(0.0, 0.0, 0.0),
            ball_collision_vec3(0.0, 0.0, 0.0),
            descriptor->c2_mass_kg, material) ||
        !ball_rigid3d_compound_body_init_dynamic(
            &body_c4, P40_C4_BODY_ID, &c4->owned.compound,
            ball_collision_vec3(0.0, 0.0, 0.0),
            ball_collision_geometry_vec3_scale(axis, -descriptor->c4_speed_mps),
            descriptor->c4_mass_kg, material))
        return false;
    body_c2.body.orientation =
        matrix_quaternion(c2->source_frame.principal_to_source);
    body_c4.body.orientation = quat_mul(
        native_z_up
            ? (BallCollisionQuat3D){0.0, 0.0, 0.0, 1.0}
            : (BallCollisionQuat3D){0.0, 0.0, 1.0, 0.0},
        matrix_quaternion(c4->source_frame.principal_to_source));
    double c2_min, c2_max, c4_min, c4_max;
    if (!compound_projection(&body_c2, axis, &c2_min, &c2_max) ||
        !compound_projection(&body_c4, axis, &c4_min, &c4_max))
        return false;
    const double center_distance =
        descriptor->initial_gap_m + c2_max - c4_min;
    body_c2.body.position_m = ball_collision_vec3(
        -.5*center_distance, 0.0, 0.0);
    body_c4.body.position_m = native_z_up
        ? ball_collision_vec3(.5*center_distance,
                              -descriptor->off_axis_offset_m, 0.0)
        : ball_collision_vec3(.5*center_distance, 0.0,
                              descriptor->off_axis_offset_m);
    result.evidence.observed_initial_gap_m =
        body_c4.body.position_m.x + c4_min -
        (body_c2.body.position_m.x + c2_max);
    P40Observation initial_observation;
    if (!observe_pair(&body_c2, &body_c4, &initial_observation))
        return false;
    if (fabs(result.evidence.observed_initial_gap_m -
             descriptor->initial_gap_m) <= 1e-10 &&
        initial_observation.overlap_child_pairs == 0)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_INITIAL_STATE;

    BallRigid3DCompoundConstraintWorld* world = malloc(sizeof(*world));
    BallRigid3DCompoundWorldStepResult* step = malloc(sizeof(*step));
    if (!world || !step) { free(step); free(world); return false; }
    ball_rigid3d_compound_constraint_world_init(world);
    const bool added = reverse_registration
        ? ball_rigid3d_compound_constraint_world_add_body(world, &body_c4) &&
          ball_rigid3d_compound_constraint_world_add_body(world, &body_c2)
        : ball_rigid3d_compound_constraint_world_add_body(world, &body_c2) &&
          ball_rigid3d_compound_constraint_world_add_body(world, &body_c4);
    if (!added) { free(step); free(world); return false; }
    BallRigid3DCompoundWorldConfig config = native_z_up
        ? ball_rigid3d_compound_world_default_config()
        : ball_rigid3d_compound_world_legacy_y_up_config();
    const BallCollisionRepresentationFixture3D* c2_fixture =
        ball_collision_representation_fixture_3d_get(
            BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C2_U_CHANNEL);
    const double characteristic = c2_fixture ? c2_fixture->thickness_m : .58;
    config.contact_anchor_scale = characteristic;
    config.pair_solver.contact_anchor_scale = characteristic;
    config.child_aabb_padding_m = fmax(1e-10, characteristic*1e-8);
    config.pair_solver.position_slop_m = characteristic*.0005;
    config.pair_solver.max_position_correction_m = characteristic*.05;
    config.deep_overlap_threshold_m = characteristic*.05;
    config.split_max_correction_m = characteristic*.025;
    config.finalize_static_overlap_velocity = false;

    const BallCollisionVec3 initial_v2 = body_c2.body.velocity_mps;
    const BallCollisionVec3 initial_v4 = body_c4.body.velocity_mps;
    result.evidence.initial_linear_momentum_kg_mps =
        pair_momentum(&body_c2, &body_c4);
    result.evidence.initial_kinetic_energy_j =
        pair_energy(&body_c2, &body_c4);
    result.evidence.maximum_kinetic_energy_j =
        result.evidence.initial_kinetic_energy_j;
    P40Sample initial = {.position=body_c2.body.position_m,
        .orientation=body_c2.body.orientation, .velocity=body_c2.body.velocity_mps,
        .angular=body_c2.body.angular_velocity_radps,
        .kinetic_energy=result.evidence.initial_kinetic_energy_j};
    P40Sample approach = initial, first = {0}, persist = {0}, maximum = {0},
              response = {0}, end = {0}, complete = {0};
    approach.tick = 1;
    bool contacted = false, ended = false, completed = false;
    uint32_t current_contact_frames = 0;
    BallRigidCollisionVisualRecorder3D* recorder =
        ball_rigid_collision_visual_recorder_3d_active();
    if (recorder) {
        recorder->primary_kind = BALL_RIGID_COLLISION_VISUAL_BODY_3D_COMPOUND;
        recorder->primary_motion = BALL_RIGID_COLLISION_VISUAL_MOTION_3D_DYNAMIC;
        recorder->primary_representation_slot = 0;
        recorder->secondary_kind = BALL_RIGID_COLLISION_VISUAL_BODY_3D_COMPOUND;
        recorder->secondary_motion = BALL_RIGID_COLLISION_VISUAL_MOTION_3D_DYNAMIC;
        recorder->secondary_representation_slot = 1;
        recorder->query_only = false;
        (void)ball_rigid_collision_visual_recorder_3d_capture(
            recorder, 0, &body_c2, &body_c4,
            BALL_CONVEX_PENETRATION_3D_SEPARATED, 0.0, 0.0, 0.0,
            0, SIZE_MAX, BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_NONE);
    }
    for (uint32_t tick = 1; tick <= descriptor->maximum_ticks; ++tick) {
        body_c2.body.position_m = ball_collision_geometry_vec3_add(
            body_c2.body.position_m,
            ball_collision_geometry_vec3_scale(body_c2.body.velocity_mps,
                                               descriptor->fixed_dt_s));
        body_c4.body.position_m = ball_collision_geometry_vec3_add(
            body_c4.body.position_m,
            ball_collision_geometry_vec3_scale(body_c4.body.velocity_mps,
                                               descriptor->fixed_dt_s));
        if (!ball_rigid_body_integrate_orientation_3d(
                &body_c2.body, descriptor->fixed_dt_s) ||
            !ball_rigid_body_integrate_orientation_3d(
                &body_c4.body, descriptor->fixed_dt_s) ||
            !ball_rigid3d_compound_constraint_world_step(
                world, tick, &config, step)) {
            free(step); free(world); return false;
        }
        P40Observation observation;
        if (!observe_pair(&body_c2, &body_c4, &observation)) {
            free(step); free(world); return false;
        }
        P40Sample sample = {.tick=tick, .position=body_c2.body.position_m,
            .orientation=body_c2.body.orientation,
            .velocity=body_c2.body.velocity_mps,
            .angular=body_c2.body.angular_velocity_radps,
            .penetration=fmax(step->maximum_penetration_m,
                              observation.maximum_penetration_m),
            .impulse=step->solved_impulse_kg_mps,
            .correction=step->maximum_split_correction_m,
            .kinetic_energy=pair_energy(&body_c2, &body_c4)};
        sample_children(step, &sample);
        if (observation.maximum_penetration_m >=
                step->maximum_penetration_m &&
            observation.c2_child != SIZE_MAX) {
            sample.c2_child = observation.c2_child;
            sample.c4_child = observation.c4_child;
        }
        for (size_t i = 0; i < step->constraints_solved; ++i)
            sample.correction = fmax(sample.correction,
                step->constraints[i].solver.position_correction_m);
        if (tick == 1) approach = sample;
        result.evidence.maximum_penetration_m =
            fmax(result.evidence.maximum_penetration_m, sample.penetration);
        result.evidence.maximum_normal_impulse_kg_mps =
            fmax(result.evidence.maximum_normal_impulse_kg_mps, sample.impulse);
        result.evidence.maximum_position_correction_m =
            fmax(result.evidence.maximum_position_correction_m,
                 sample.correction);
        result.evidence.maximum_kinetic_energy_j =
            fmax(result.evidence.maximum_kinetic_energy_j,
                 sample.kinetic_energy);
        if (step->possible_child_pairs >
            result.evidence.possible_child_pairs)
            result.evidence.possible_child_pairs =
                step->possible_child_pairs;
        if (step->retained_contacts >
            result.evidence.maximum_retained_contacts)
            result.evidence.maximum_retained_contacts =
                step->retained_contacts;
        result.evidence.capacity_pressure |=
            step->capacity_pressure || step->dropped_contacts > 0;
        result.evidence.c4_maximum_angular_speed_radps =
            fmax(result.evidence.c4_maximum_angular_speed_radps,
                 vec_length(body_c4.body.angular_velocity_radps));
        const BallCollisionVec3 momentum =
            pair_momentum(&body_c2, &body_c4);
        result.evidence.maximum_momentum_error_kg_mps = fmax(
            result.evidence.maximum_momentum_error_kg_mps,
            vec_length(ball_collision_geometry_vec3_sub(
                momentum, result.evidence.initial_linear_momentum_kg_mps)));
        if (step->constraints_solved) {
            ++result.evidence.solved_contact_frames;
            ++current_contact_frames;
            result.evidence.contiguous_contact_frames =
                current_contact_frames > result.evidence.contiguous_contact_frames
                    ? current_contact_frames
                    : result.evidence.contiguous_contact_frames;
            if (!contacted) {
                contacted = true;
                first = maximum = sample;
                result.evidence.first_contact_tick = tick;
            }
            if (current_contact_frames == descriptor->minimum_contact_frames) {
                persist = sample;
                result.evidence.contact_persist_tick = tick;
            }
            if (sample.penetration >= maximum.penetration) {
                maximum = sample;
                result.evidence.maximum_compression_tick = tick;
            }
            if (sample.impulse > 0.0) {
                response = sample;
                result.evidence.response_tick = tick;
            }
            result.evidence.separation_hold_frames = 0;
        } else {
            current_contact_frames = 0;
            if (contacted && !ended &&
                observation.overlap_child_pairs == 0) {
                ended = true;
                end = sample;
                result.evidence.contact_end_tick = tick;
            }
            if (ended && observation.overlap_child_pairs == 0)
                ++result.evidence.separation_hold_frames;
            else if (observation.overlap_child_pairs != 0)
                result.evidence.separation_hold_frames = 0;
        }
        if (recorder)
            (void)ball_rigid_collision_visual_recorder_3d_capture(
                recorder, tick, &body_c2, &body_c4,
                step->constraints_solved
                    ? BALL_CONVEX_PENETRATION_3D_OVERLAP
                    : BALL_CONVEX_PENETRATION_3D_SEPARATED,
                sample.penetration, sample.impulse, sample.correction,
                step->constraints_solved && sample.c4_child < 64
                    ? UINT64_C(1) << sample.c4_child : 0,
                step->constraints_solved ? sample.c4_child : SIZE_MAX,
                BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_NONE);
        if (ended && result.evidence.separation_hold_frames >=
                         descriptor->separation_hold_ticks) {
            complete = sample;
            result.evidence.completion_tick = tick;
            completed = true;
            break;
        }
    }
    free(step);
    free(world);
    if (maximum.c2_child < c2->owned.compound.child_count &&
        maximum.c4_child < c4->owned.compound.child_count &&
        c2->owned.compound.children[maximum.c2_child].asset &&
        c4->owned.compound.children[maximum.c4_child].asset) {
        snprintf(result.evidence.c2_contact_child_id,
                 sizeof(result.evidence.c2_contact_child_id), "%s",
                 c2->owned.compound.children[maximum.c2_child].asset->asset_id);
        snprintf(result.evidence.c4_contact_child_id,
                 sizeof(result.evidence.c4_contact_child_id), "%s",
                 c4->owned.compound.children[maximum.c4_child].asset->asset_id);
    }
    result.evidence.final_kinetic_energy_j = pair_energy(&body_c2, &body_c4);
    result.evidence.final_linear_momentum_kg_mps =
        pair_momentum(&body_c2, &body_c4);
    result.evidence.c2_velocity_change_mps = vec_length(
        ball_collision_geometry_vec3_sub(
            body_c2.body.velocity_mps, initial_v2));
    result.evidence.c4_velocity_change_mps = vec_length(
        ball_collision_geometry_vec3_sub(
            body_c4.body.velocity_mps, initial_v4));
    const BallCollisionVec3 final_center_delta =
        ball_collision_geometry_vec3_sub(
            body_c4.body.position_m, body_c2.body.position_m);
    const double final_center_distance = vec_length(final_center_delta);
    const BallCollisionVec3 final_separation_axis =
        final_center_distance > 0.0
            ? ball_collision_geometry_vec3_scale(
                final_center_delta, 1.0/final_center_distance)
            : axis;
    result.evidence.final_separation_speed_mps =
        ball_collision_geometry_vec3_dot(
            ball_collision_geometry_vec3_sub(
                body_c4.body.velocity_mps, body_c2.body.velocity_mps),
            final_separation_axis);

    ball_rigid_collision_scenario_trace_3d_init(&result.trace);
    bool ok = append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED,
            &initial, NULL, NULL) &&
        append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_APPROACH_STARTED,
            &approach, NULL, NULL) && contacted &&
        append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_BEGIN,
            &first, result.evidence.c2_contact_child_id,
            result.evidence.c4_contact_child_id) &&
        append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_MAXIMUM_COMPRESSION,
            &maximum, result.evidence.c2_contact_child_id,
            result.evidence.c4_contact_child_id) &&
        result.evidence.contact_persist_tick &&
        append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_PERSIST,
            &persist, result.evidence.c2_contact_child_id,
            result.evidence.c4_contact_child_id) &&
        result.evidence.response_tick &&
        append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_RESPONSE_APPLIED,
            &response, result.evidence.c2_contact_child_id,
            result.evidence.c4_contact_child_id) && ended &&
        append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_END,
            &end, NULL, NULL) && completed &&
        append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_POSTCONDITION_COMPLETE,
            &complete, NULL, NULL) &&
        ball_rigid_collision_scenario_trace_3d_validate(&result.trace);
    const char* token = descriptor->base.representation_role ==
        BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
            ? "reference_region_" : "compiler_child_";
    if (ok && result.trace.event_count == 8 &&
        strstr(result.evidence.c2_contact_child_id, token) &&
        strstr(result.evidence.c4_contact_child_id, token) &&
        !result.evidence.capacity_pressure)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_EXPECTED_TRACE;
    if (result.evidence.maximum_penetration_m <=
        descriptor->maximum_penetration_m)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DEPTH_BOUNDS;
    if (result.evidence.maximum_normal_impulse_kg_mps > 0.0)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_IMPULSE_BOUNDS;
    if (result.evidence.maximum_position_correction_m <=
        descriptor->maximum_penetration_m)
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
    if (result.evidence.c4_maximum_angular_speed_radps >=
        descriptor->minimum_c4_angular_speed_radps)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_ANGULAR_RESPONSE;
    if (completed &&
        result.evidence.contiguous_contact_frames >=
            descriptor->minimum_contact_frames &&
        result.evidence.c2_velocity_change_mps >=
            descriptor->minimum_velocity_change_mps &&
        result.evidence.c4_velocity_change_mps >=
            descriptor->minimum_velocity_change_mps &&
        result.evidence.separation_hold_frames >=
            descriptor->separation_hold_ticks)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_POSTCONDITION;
    ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
    *output = result;
    return true;
}

bool ball_rigid_complex_compound_pair_run_z_up_3d(
    const BallRigidComplexCompoundPairDescriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* c2,
    const BallCollisionRepresentationSet3D* c4,
    bool reverse_registration,
    BallRigidComplexCompoundPairResult3D* output) {
    const unsigned required =
        BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY |
        BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_SEMANTIC_REGIONS |
        BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND;
    if (!descriptor || !descriptor->base.coordinate_system ||
        strcmp(descriptor->base.coordinate_system,
               BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D) != 0 ||
        !c2 || !c4 || !c2->fixture || !c4->fixture ||
        c2->fixture->id !=
            BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C2_U_CHANNEL ||
        c4->fixture->id !=
            BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT ||
        !ball_rigid_collision_scenario_representation_set_z_up_3d_validate(
            c2, required) ||
        !ball_rigid_collision_scenario_representation_set_z_up_3d_validate(
            c4, required))
        return false;
    const size_t role = (size_t)descriptor->base.representation_role;
    if (role > BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT)
        return false;
    BallCollisionRepresentationArtifact3D c2_view = {0};
    BallCollisionRepresentationArtifact3D c4_view = {0};
    BallCollisionRepresentationArtifact3D* artifacts[2] = {&c2_view, &c4_view};
    const BallCollisionRepresentationSet3D* sets[2] = {c2, c4};
    const char* calibration_ids[2] = {"C2", "C4"};
    const char* role_id = role ==
        BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
            ? "authored_reference" : "compiler_output";
    for (size_t index = 0; index < 2; ++index) {
        snprintf(artifacts[index]->metadata.manifest_sha256,
                 sizeof(artifacts[index]->metadata.manifest_sha256), "%s",
                 BALL_COLLISION_REPRESENTATION_ACCEPTED_MANIFEST_SHA256);
        snprintf(artifacts[index]->metadata.calibration_id,
                 sizeof(artifacts[index]->metadata.calibration_id), "%s",
                 calibration_ids[index]);
        snprintf(artifacts[index]->metadata.role_id,
                 sizeof(artifacts[index]->metadata.role_id), "%s", role_id);
        snprintf(artifacts[index]->metadata.status,
                 sizeof(artifacts[index]->metadata.status), "accepted");
        artifacts[index]->metadata.capabilities = required;
        artifacts[index]->source_frame = sets[index]->source_principal_frame;
        artifacts[index]->owned.compound = *sets[index]->views[role].compound;
    }
    return ball_rigid_complex_compound_pair_run_3d(
        descriptor, &c2_view, &c4_view, reverse_registration, output);
}
