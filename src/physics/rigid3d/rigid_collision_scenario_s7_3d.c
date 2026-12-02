#include "physics/rigid3d/rigid_collision_scenario_s7_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_manifest_guard_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_visual_recorder_3d.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"
#include "physics/rigid3d/rigid_support_patch_3d.h"

enum { S7_BODY_A_ID = 3970, S7_BODY_B_ID = 3971, S7_FLOOR_ID = 3972 };

typedef struct S7Sample {
    uint64_t tick;
    BallCollisionVec3 position_a;
    BallCollisionVec3 velocity_a;
    BallCollisionVec3 angular_a;
    double penetration;
    double impulse;
    double correction;
    double kinetic_energy;
    size_t child_a;
    size_t child_b;
} S7Sample;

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
            (matrix.m[2][1]-matrix.m[1][2])/s, .25*s,
            (matrix.m[0][1]+matrix.m[1][0])/s,
            (matrix.m[0][2]+matrix.m[2][0])/s};
    } else if (matrix.m[1][1] > matrix.m[2][2]) {
        const double s = 2.0 * sqrt(1.0 + matrix.m[1][1] -
                                    matrix.m[0][0] - matrix.m[2][2]);
        q = (BallCollisionQuat3D){
            (matrix.m[0][2]-matrix.m[2][0])/s,
            (matrix.m[0][1]+matrix.m[1][0])/s, .25*s,
            (matrix.m[1][2]+matrix.m[2][1])/s};
    } else {
        const double s = 2.0 * sqrt(1.0 + matrix.m[2][2] -
                                    matrix.m[0][0] - matrix.m[1][1]);
        q = (BallCollisionQuat3D){
            (matrix.m[1][0]-matrix.m[0][1])/s,
            (matrix.m[0][2]+matrix.m[2][0])/s,
            (matrix.m[1][2]+matrix.m[2][1])/s, .25*s};
    }
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    q = (BallCollisionQuat3D){q.w/length, q.x/length, q.y/length, q.z/length};
    if (q.w < 0.0) q = (BallCollisionQuat3D){-q.w,-q.x,-q.y,-q.z};
    return q;
}

static double vec_length(BallCollisionVec3 value) {
    return sqrt(ball_collision_geometry_vec3_dot(value, value));
}

static double quat_angle(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    double dot = fabs(a.w*b.w + a.x*b.x + a.y*b.y + a.z*b.z);
    dot = fmin(1.0, fmax(0.0, dot));
    return 2.0 * acos(dot);
}

static double body_kinetic_energy(const BallRigidBody3D* body) {
    const BallCollisionVec3 v = body->velocity_mps;
    const BallCollisionVec3 w = body->angular_velocity_radps;
    return .5*body->mass_kg*ball_collision_geometry_vec3_dot(v,v) +
        .5*(body->inertia_kg_m2.x*w.x*w.x +
            body->inertia_kg_m2.y*w.y*w.y +
            body->inertia_kg_m2.z*w.z*w.z);
}

static double pair_kinetic_energy(
    const BallRigidBody3D* a, const BallRigidBody3D* b) {
    return body_kinetic_energy(a) + body_kinetic_energy(b);
}

static double mechanical_energy(const BallRigidBody3D* a,
                                const BallRigidBody3D* b,
                                BallCollisionVec3 up_axis,
                                double gravity_magnitude) {
    return pair_kinetic_energy(a, b) +
        gravity_magnitude *
            (a->mass_kg * ball_collision_geometry_vec3_dot(
                              a->position_m, up_axis) +
             b->mass_kg * ball_collision_geometry_vec3_dot(
                              b->position_m, up_axis));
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

static bool build_floor(double characteristic, bool z_up,
                        BallCollisionConvexAsset3D* convex,
                        BallCollisionCompoundAsset3D* compound) {
    const BallCollisionVec3 half = z_up
        ? (BallCollisionVec3){8.0*characteristic, 8.0*characteristic,
                              .25*characteristic}
        : (BallCollisionVec3){8.0*characteristic, .25*characteristic,
                              8.0*characteristic};
    const BallCollisionVec3 points[8] = {
        {-half.x,-half.y,-half.z},{half.x,-half.y,-half.z},
        {half.x,half.y,-half.z},{-half.x,half.y,-half.z},
        {-half.x,-half.y,half.z},{half.x,-half.y,half.z},
        {half.x,half.y,half.z},{-half.x,half.y,half.z}};
    BallCollisionConvexHullBuild3DFailure hull_failure;
    if (!ball_collision_convex_hull_build_3d_from_points(
            "s7_floor_convex_v1", points, 8, convex, &hull_failure))
        return false;
    const BallCollisionCompoundChild3D child = {
        .child_id = "s7_floor_child_v1", .asset = convex,
        .local_orientation = {1.0,0.0,0.0,0.0}};
    BallCollisionCompoundAsset3DFailure compound_failure;
    if (!ball_collision_compound_asset_3d_build(
            "s7_floor_compound_v1", &child, 1, true,
            compound, &compound_failure)) {
        ball_collision_convex_asset_3d_free(convex);
        return false;
    }
    return true;
}

static bool constraint_pair(
    const BallRigid3DCompoundWorldConstraintResult* constraint,
    int a, int b) {
    return (constraint->body_a_id == a && constraint->body_b_id == b) ||
           (constraint->body_a_id == b && constraint->body_b_id == a);
}

static bool append_event(BallRigidCollisionScenarioTrace3D* trace,
                         BallRigidCollisionScenarioEventKind3D kind,
                         const S7Sample* sample,
                         const char* child_a_id,
                         const char* child_b_id) {
    const bool pair_contact =
        kind == BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_BEGIN ||
        kind == BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_MAXIMUM_COMPRESSION ||
        kind == BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_RESPONSE_APPLIED;
    BallRigidCollisionScenarioEvent3D event = {
        .tick = sample->tick, .kind = kind,
        .query_kind = pair_contact ? BALL_CONVEX_PENETRATION_3D_OVERLAP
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

bool ball_rigid_collision_scenario_s7_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS7Descriptor3D* output) {
    if (!output || role < BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE ||
        role > BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT)
        return false;
    *output = (BallRigidCollisionScenarioS7Descriptor3D){
        .base = {
            .schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_3D,
            .scenario_version = 1,
            .kind = BALL_RIGID_COLLISION_SCENARIO_3D_S7_COMPOUND_PAIR_SETTLEMENT,
            .fixture_id = BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX,
            .representation_role = role,
            .required_representation_capabilities =
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY |
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_SEMANTIC_REGIONS |
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND,
            .placement = BALL_RIGID_COLLISION_SCENARIO_PLACEMENT_3D_SEPARATED,
            .placement_axis = 0,
            .expected_query_kind = BALL_CONVEX_PENETRATION_3D_OVERLAP},
        .initial_gap_relative = .50,
        .initial_floor_clearance_relative = 2.0,
        .body_speed_mps = 1.0,
        .body_mass_kg = 1.0,
        .gravity_mps2 = {0.0,-6.0,0.0},
        .fixed_dt_s = 1.0/240.0,
        .maximum_ticks = 2400,
        .sleep_candidate_ticks = 90,
        .sleeping_hold_ticks = 120,
        .restitution = .20,
        .body_friction = .70,
        .floor_friction = .85,
        .linear_damping_per_s = .025,
        .angular_damping_per_s = .020,
        .sleep_linear_threshold_mps = .045,
        .sleep_angular_threshold_radps = .070,
        .minimum_support_margin_relative = .10,
        .maximum_penetration_relative = .08,
        .minimum_pair_impulse_kg_mps = .10,
        .maximum_correction_relative = .08,
        .maximum_energy_gain_relative = .05,
        .maximum_sleep_drift_relative = .005};
    snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
             "s7_v1_C0_%s_pair_floor_settlement",
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                 ? "authored_reference" : "compiler_output");
    return ball_rigid_collision_scenario_s7_descriptor_validate_3d(output);
}

bool ball_rigid_collision_scenario_s7_z_up_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS7Descriptor3D* output) {
    if (!ball_rigid_collision_scenario_s7_descriptor_3d(role, output))
        return false;
    output->base.schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_Z_UP_3D;
    output->base.scenario_version = 2;
    output->base.coordinate_system =
        BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D;
    output->gravity_mps2 = (BallCollisionVec3){0.0, 0.0, -6.0};
    snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
             "s7_z_up_v2_C0_%s_pair_floor_settlement",
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                 ? "authored_reference" : "compiler_output");
    return ball_rigid_collision_scenario_s7_descriptor_validate_3d(output);
}

bool ball_rigid_collision_scenario_s7_descriptor_validate_3d(
    const BallRigidCollisionScenarioS7Descriptor3D* d) {
    const bool native_z_up = d && d->base.coordinate_system &&
        strcmp(d->base.coordinate_system,
               BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D) == 0;
    return d && ball_rigid_collision_scenario_descriptor_3d_validate(&d->base) &&
        d->base.kind == BALL_RIGID_COLLISION_SCENARIO_3D_S7_COMPOUND_PAIR_SETTLEMENT &&
        d->base.fixture_id == BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX &&
        d->base.placement_axis == 0 && d->initial_gap_relative > 0.0 &&
        d->initial_floor_clearance_relative > 0.0 && d->body_speed_mps > 0.0 &&
        d->body_mass_kg > 0.0 && d->gravity_mps2.x == 0.0 &&
        (native_z_up
            ? d->gravity_mps2.y == 0.0 && d->gravity_mps2.z < 0.0
            : d->gravity_mps2.y < 0.0 && d->gravity_mps2.z == 0.0) &&
        d->fixed_dt_s > 0.0 && d->maximum_ticks >
            d->sleep_candidate_ticks + d->sleeping_hold_ticks &&
        d->sleep_candidate_ticks > 0 && d->sleeping_hold_ticks > 0 &&
        d->restitution >= 0.0 && d->restitution <= 1.0 &&
        d->body_friction > 0.0 && d->floor_friction > 0.0 &&
        d->linear_damping_per_s >= 0.0 && d->angular_damping_per_s >= 0.0 &&
        d->sleep_linear_threshold_mps > 0.0 &&
        d->sleep_angular_threshold_radps > 0.0 &&
        d->minimum_support_margin_relative > 0.0 &&
        d->maximum_penetration_relative > 0.0 &&
        d->minimum_pair_impulse_kg_mps > 0.0 &&
        d->maximum_correction_relative > 0.0 &&
        d->maximum_energy_gain_relative >= 0.0 &&
        d->maximum_sleep_drift_relative >= 0.0;
}

bool ball_rigid_collision_scenario_s7_run_3d(
    const BallRigidCollisionScenarioS7Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS7Result3D* output) {
    if (!descriptor || !set || !output) return false;
    BallRigidCollisionScenarioS7Result3D result = {0};
    result.descriptor = *descriptor;
    result.evidence.minimum_support_margin_m = INFINITY;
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
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_SUPPORT_SETTLEMENT |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_SLEEP_HOLD;
    if (!ball_rigid_collision_scenario_s7_descriptor_validate_3d(descriptor) ||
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
    result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_MANIFEST;
    const BallCollisionRepresentationView3D* view =
        &set->views[(size_t)descriptor->base.representation_role];
    const double characteristic = set->fixture->thickness_m;
    if (!view || !view->compound || !(characteristic > 0.0)) return false;
    result.evidence.characteristic_length_m = characteristic;

    BallCollisionConvexAsset3D floor_convex;
    BallCollisionCompoundAsset3D floor_compound;
    ball_collision_convex_asset_3d_init(&floor_convex);
    ball_collision_compound_asset_3d_init(&floor_compound);
    if (!build_floor(characteristic, native_z_up, &floor_convex,
                     &floor_compound)) return false;

    const BallRigidBodyMaterial3D body_material = ball_rigid_body_material_3d(
        descriptor->restitution, descriptor->body_friction);
    const BallRigidBodyMaterial3D floor_material = ball_rigid_body_material_3d(
        0.0, descriptor->floor_friction);
    BallRigid3DCompoundBody body_a, body_b, floor;
    const BallCollisionVec3 up_axis = native_z_up
        ? ball_collision_vec3(0,0,1) : ball_collision_vec3(0,1,0);
    bool ok = ball_rigid3d_compound_body_init_dynamic(
        &body_a, S7_BODY_A_ID, view->compound, ball_collision_vec3(0,0,0),
        ball_collision_vec3(descriptor->body_speed_mps,0,0),
        descriptor->body_mass_kg, body_material) &&
        ball_rigid3d_compound_body_init_dynamic(
        &body_b, S7_BODY_B_ID, view->compound, ball_collision_vec3(0,0,0),
        ball_collision_vec3(-descriptor->body_speed_mps,0,0),
        descriptor->body_mass_kg, body_material) &&
        ball_rigid3d_compound_body_init_static(
        &floor, S7_FLOOR_ID, &floor_compound,
        ball_collision_geometry_vec3_scale(up_axis, -.25*characteristic),
        ball_collision_quat3d_identity(), floor_material);
    if (!ok) goto cleanup_assets;
    body_a.body.orientation = matrix_quaternion(
        set->source_principal_frame.principal_to_source);
    body_b.body.orientation = body_a.body.orientation;
    const BallCollisionVec3 x_axis = ball_collision_vec3(1,0,0);
    const BallCollisionVec3 y_axis = up_axis;
    double a_x_min, a_x_max, b_x_min, b_x_max;
    double a_y_min, a_y_max, b_y_min, b_y_max;
    if (!compound_projection(&body_a, x_axis, &a_x_min, &a_x_max) ||
        !compound_projection(&body_b, x_axis, &b_x_min, &b_x_max) ||
        !compound_projection(&body_a, y_axis, &a_y_min, &a_y_max) ||
        !compound_projection(&body_b, y_axis, &b_y_min, &b_y_max)) {
        ok = false;
        goto cleanup_assets;
    }
    const double gap = descriptor->initial_gap_relative * characteristic;
    const double center_distance = gap + a_x_max - b_x_min;
    const double floor_clearance =
        descriptor->initial_floor_clearance_relative * characteristic;
    body_a.body.position_m = ball_collision_geometry_vec3_add(
        ball_collision_vec3(-.5*center_distance, 0, 0),
        ball_collision_geometry_vec3_scale(
            up_axis, floor_clearance-a_y_min));
    body_b.body.position_m = ball_collision_geometry_vec3_add(
        ball_collision_vec3(.5*center_distance, 0, 0),
        ball_collision_geometry_vec3_scale(
            up_axis, floor_clearance-b_y_min));
    const double observed_gap = body_b.body.position_m.x + b_x_min -
        (body_a.body.position_m.x + a_x_max);
    if (fabs(observed_gap-gap) <= fmax(1e-10, characteristic*1e-10) &&
        floor_clearance > 0.0)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_INITIAL_STATE;

    BallRigid3DCompoundConstraintWorld* world = malloc(sizeof(*world));
    BallRigid3DCompoundWorldStepResult* step = malloc(sizeof(*step));
    if (!world || !step) { free(step); free(world); ok = false; goto cleanup_assets; }
    ball_rigid3d_compound_constraint_world_init(world);
    if (!ball_rigid3d_compound_constraint_world_add_body(world, &body_a) ||
        !ball_rigid3d_compound_constraint_world_add_body(world, &body_b) ||
        !ball_rigid3d_compound_constraint_world_add_body(world, &floor)) {
        free(step); free(world); ok = false; goto cleanup_assets;
    }
    BallRigid3DCompoundWorldConfig config = native_z_up
        ? ball_rigid3d_compound_world_default_config()
        : ball_rigid3d_compound_world_legacy_y_up_config();
    config.solve_passes = 24;
    config.pair_solver.velocity_iterations = config.solve_passes;
    config.contact_anchor_scale = characteristic;
    config.pair_solver.contact_anchor_scale = characteristic;
    config.child_aabb_padding_m = fmax(1e-10, characteristic*1e-8);
    config.pair_solver.position_slop_m = characteristic*.0005;
    config.pair_solver.max_position_correction_m = characteristic*.5;
    config.deep_overlap_threshold_m = characteristic*.25;
    config.split_max_correction_m = fmin(characteristic*.05,
        2.0*vec_length(descriptor->gravity_mps2)*
        descriptor->fixed_dt_s*descriptor->fixed_dt_s);

    S7Sample initial = {.position_a=body_a.body.position_m,
        .velocity_a=body_a.body.velocity_mps,
        .angular_a=body_a.body.angular_velocity_radps,
        .kinetic_energy=pair_kinetic_energy(&body_a.body,&body_b.body)};
    S7Sample approach=initial, first={0}, maximum={0}, end={0},
             support={0}, sleep={0}, complete={0};
    approach.tick = 1;
    const double gravity_magnitude = vec_length(descriptor->gravity_mps2);
    result.evidence.initial_mechanical_energy_j = mechanical_energy(
        &body_a.body, &body_b.body, up_axis, gravity_magnitude);
    result.evidence.maximum_mechanical_energy_j =
        result.evidence.initial_mechanical_energy_j;
    bool pair_contacted=false, pair_ended=false, supported=false,
         sleeping=false, completed=false;
    BallRigidCollisionVisualRecorder3D* recorder =
        ball_rigid_collision_visual_recorder_3d_active();
    if (recorder) {
        recorder->primary_kind = BALL_RIGID_COLLISION_VISUAL_BODY_3D_COMPOUND;
        recorder->primary_motion = BALL_RIGID_COLLISION_VISUAL_MOTION_3D_DYNAMIC;
        recorder->secondary_kind = BALL_RIGID_COLLISION_VISUAL_BODY_3D_COMPOUND;
        recorder->secondary_motion = BALL_RIGID_COLLISION_VISUAL_MOTION_3D_DYNAMIC;
        recorder->floor_visible = true;
        (void)ball_rigid_collision_visual_recorder_3d_capture(recorder, 0,
            &body_a, &body_b, BALL_CONVEX_PENETRATION_3D_SEPARATED,
            0.0, 0.0, 0.0, 0, SIZE_MAX,
            BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_NONE);
    }
    uint32_t candidate_a=0, candidate_b=0, hold=0;
    BallCollisionVec3 sleep_position_a={0}, sleep_position_b={0};
    BallCollisionQuat3D sleep_orientation_a={0}, sleep_orientation_b={0};
    for (uint32_t tick=1; tick<=descriptor->maximum_ticks; ++tick) {
        if (!sleeping) {
            BallRigidBody3D* bodies[2] = {&body_a.body,&body_b.body};
            for (size_t i=0; i<2; ++i) {
                bodies[i]->velocity_mps = ball_collision_geometry_vec3_add(
                    bodies[i]->velocity_mps,
                    ball_collision_geometry_vec3_scale(
                        descriptor->gravity_mps2, descriptor->fixed_dt_s));
                bodies[i]->position_m = ball_collision_geometry_vec3_add(
                    bodies[i]->position_m,
                    ball_collision_geometry_vec3_scale(
                        bodies[i]->velocity_mps, descriptor->fixed_dt_s));
                if (!ball_rigid_body_integrate_orientation_3d(
                        bodies[i], descriptor->fixed_dt_s)) {
                    ok=false; break;
                }
                bodies[i]->velocity_mps = ball_collision_geometry_vec3_scale(
                    bodies[i]->velocity_mps,
                    exp(-descriptor->linear_damping_per_s*descriptor->fixed_dt_s));
                bodies[i]->angular_velocity_radps =
                    ball_collision_geometry_vec3_scale(
                        bodies[i]->angular_velocity_radps,
                        exp(-descriptor->angular_damping_per_s*descriptor->fixed_dt_s));
            }
            if (!ok) break;
        }
        if (!ball_rigid3d_compound_constraint_world_step(
                world, tick, &config, step)) { ok=false; break; }
        if (sleeping) {
            body_a.body.velocity_mps=ball_collision_vec3(0,0,0);
            body_b.body.velocity_mps=ball_collision_vec3(0,0,0);
            body_a.body.angular_velocity_radps=ball_collision_vec3(0,0,0);
            body_b.body.angular_velocity_radps=ball_collision_vec3(0,0,0);
        }
        S7Sample sample = {.tick=tick, .position_a=body_a.body.position_m,
            .velocity_a=body_a.body.velocity_mps,
            .angular_a=body_a.body.angular_velocity_radps,
            .penetration=step->maximum_penetration_m,
            .correction=step->maximum_split_correction_m,
            .kinetic_energy=pair_kinetic_energy(&body_a.body,&body_b.body),
            .child_a=SIZE_MAX,.child_b=SIZE_MAX};
        bool pair_now=false, floor_a=false, floor_b=false;
        BallRigid3DSupportPatch patch_a={0}, patch_b={0};
        double pair_depth=0.0, pair_impulse=0.0;
        for (size_t i=0; i<step->constraints_solved; ++i) {
            const BallRigid3DCompoundWorldConstraintResult* c =
                &step->constraints[i];
            sample.correction = fmax(sample.correction,
                                     c->solver.position_correction_m);
            if (constraint_pair(c,S7_BODY_A_ID,S7_BODY_B_ID)) {
                pair_now=true;
                pair_impulse += c->solver.solved_impulse_kg_mps;
                pair_depth = fmax(pair_depth,c->solver.max_penetration_depth_m);
                if (c->contacts.contact_count>0) {
                    const BallRigidCompoundContactPoint3D* point=&c->contacts.contacts[0];
                    if (c->body_a_id==S7_BODY_A_ID) {
                        sample.child_a=point->child_a; sample.child_b=point->child_b;
                    } else {
                        sample.child_a=point->child_b; sample.child_b=point->child_a;
                    }
                }
            }
            if (constraint_pair(c,S7_BODY_A_ID,S7_FLOOR_ID)) floor_a=true;
            if (constraint_pair(c,S7_BODY_B_ID,S7_FLOOR_ID)) floor_b=true;
        }
        sample.impulse=pair_impulse;
        result.evidence.maximum_penetration_m=fmax(
            result.evidence.maximum_penetration_m,sample.penetration);
        result.evidence.maximum_pair_impulse_kg_mps=fmax(
            result.evidence.maximum_pair_impulse_kg_mps,pair_impulse);
        result.evidence.maximum_position_correction_m=fmax(
            result.evidence.maximum_position_correction_m,sample.correction);
        result.evidence.maximum_mechanical_energy_j=fmax(
            result.evidence.maximum_mechanical_energy_j,
            mechanical_energy(&body_a.body,&body_b.body,up_axis,
                              gravity_magnitude));
        if (tick==1) approach=sample;
        if (!pair_contacted && pair_now) {
            pair_contacted=true; first=sample; maximum=sample;
            maximum.penetration=pair_depth;
            result.evidence.first_pair_contact_tick=tick;
            result.evidence.pair_contact_before_floor=!floor_a&&!floor_b;
        }
        if (pair_now && pair_depth>=maximum.penetration) {
            maximum=sample; maximum.penetration=pair_depth;
            result.evidence.maximum_compression_tick=tick;
        }
        if (pair_contacted && !pair_ended && !pair_now) {
            pair_ended=true; end=sample;
            result.evidence.pair_contact_end_tick=tick;
        }
        const double patch_tolerance=fmax(1e-8,characteristic*1e-5);
        if (floor_a) floor_a=ball_rigid3d_compound_supporting_face_patch(
            &body_a,y_axis,characteristic*.025,patch_tolerance,
            characteristic*characteristic*1e-4,characteristic*.008,&patch_a) &&
            patch_a.non_collinear && patch_a.center_inside;
        if (floor_b) floor_b=ball_rigid3d_compound_supporting_face_patch(
            &body_b,y_axis,characteristic*.025,patch_tolerance,
            characteristic*characteristic*1e-4,characteristic*.008,&patch_b) &&
            patch_b.non_collinear && patch_b.center_inside;
        if (recorder) {
            (void)ball_rigid_collision_visual_recorder_3d_capture(recorder, tick,
                &body_a, &body_b, pair_now ? BALL_CONVEX_PENETRATION_3D_OVERLAP
                                             : BALL_CONVEX_PENETRATION_3D_SEPARATED,
                sample.penetration, sample.impulse, sample.correction, 0,
                SIZE_MAX, BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_NONE);
            (void)ball_rigid_collision_visual_recorder_3d_set_latest_state(
                recorder, floor_a, floor_b, sleeping, sleeping);
        }
        if (pair_ended && floor_a && floor_b) {
            result.evidence.minimum_support_margin_m=fmin(
                result.evidence.minimum_support_margin_m,
                fmin(patch_a.center_margin_m,patch_b.center_margin_m));
            if (!supported) {
                supported=true; support=sample;
                result.evidence.support_acquired_tick=tick;
            }
        }
        const bool quiet_a=floor_a && vec_length(body_a.body.velocity_mps)<=
            descriptor->sleep_linear_threshold_mps &&
            vec_length(body_a.body.angular_velocity_radps)<=
            descriptor->sleep_angular_threshold_radps;
        const bool quiet_b=floor_b && vec_length(body_b.body.velocity_mps)<=
            descriptor->sleep_linear_threshold_mps &&
            vec_length(body_b.body.angular_velocity_radps)<=
            descriptor->sleep_angular_threshold_radps;
        candidate_a=quiet_a ? candidate_a+1 : 0;
        candidate_b=quiet_b ? candidate_b+1 : 0;
        result.evidence.body_a_sleep_candidate_ticks=fmax(
            result.evidence.body_a_sleep_candidate_ticks,candidate_a);
        result.evidence.body_b_sleep_candidate_ticks=fmax(
            result.evidence.body_b_sleep_candidate_ticks,candidate_b);
        if (!sleeping && supported &&
            candidate_a>=descriptor->sleep_candidate_ticks &&
            candidate_b>=descriptor->sleep_candidate_ticks) {
            sleeping=true;
            body_a.body.velocity_mps=ball_collision_vec3(0,0,0);
            body_b.body.velocity_mps=ball_collision_vec3(0,0,0);
            body_a.body.angular_velocity_radps=ball_collision_vec3(0,0,0);
            body_b.body.angular_velocity_radps=ball_collision_vec3(0,0,0);
            sample.velocity_a=body_a.body.velocity_mps;
            sample.angular_a=body_a.body.angular_velocity_radps;
            sample.kinetic_energy=0.0;
            sleep=sample;
            result.evidence.sleep_entered_tick=tick;
            sleep_position_a=body_a.body.position_m;
            sleep_position_b=body_b.body.position_m;
            sleep_orientation_a=body_a.body.orientation;
            sleep_orientation_b=body_b.body.orientation;
        } else if (sleeping) {
            ++hold;
            result.evidence.sleeping_hold_ticks=hold;
            result.evidence.maximum_sleep_position_drift_m=fmax(
                result.evidence.maximum_sleep_position_drift_m,
                fmax(vec_length(ball_collision_geometry_vec3_sub(
                         body_a.body.position_m,sleep_position_a)),
                     vec_length(ball_collision_geometry_vec3_sub(
                         body_b.body.position_m,sleep_position_b))));
            result.evidence.maximum_sleep_orientation_drift_rad=fmax(
                result.evidence.maximum_sleep_orientation_drift_rad,
                fmax(quat_angle(body_a.body.orientation,sleep_orientation_a),
                     quat_angle(body_b.body.orientation,sleep_orientation_b)));
            if (hold>=descriptor->sleeping_hold_ticks) {
                complete=sample;
                result.evidence.completion_tick=tick;
                result.evidence.both_direct_floor_support=floor_a&&floor_b;
                completed=true;
                break;
            }
        }
    }
    free(step);
    free(world);
    if (!ok) goto cleanup_assets;
    if (maximum.child_a<view->compound->child_count &&
        maximum.child_b<view->compound->child_count) {
        snprintf(result.evidence.body_a_contact_child_id,
                 sizeof(result.evidence.body_a_contact_child_id),"%s",
                 view->compound->children[maximum.child_a].child_id);
        snprintf(result.evidence.body_b_contact_child_id,
                 sizeof(result.evidence.body_b_contact_child_id),"%s",
                 view->compound->children[maximum.child_b].child_id);
    }
    result.evidence.final_kinetic_energy_j=pair_kinetic_energy(
        &body_a.body,&body_b.body);
    ball_rigid_collision_scenario_trace_3d_init(&result.trace);
    ok=append_event(&result.trace,
        BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED,
        &initial,NULL,NULL) && append_event(&result.trace,
        BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_APPROACH_STARTED,
        &approach,NULL,NULL) && pair_contacted && append_event(&result.trace,
        BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_BEGIN,&first,
        result.evidence.body_a_contact_child_id,
        result.evidence.body_b_contact_child_id) && append_event(&result.trace,
        BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_MAXIMUM_COMPRESSION,&maximum,
        result.evidence.body_a_contact_child_id,
        result.evidence.body_b_contact_child_id) && append_event(&result.trace,
        BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_RESPONSE_APPLIED,&maximum,
        result.evidence.body_a_contact_child_id,
        result.evidence.body_b_contact_child_id) && pair_ended && append_event(&result.trace,
        BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_END,&end,NULL,NULL) &&
        supported && append_event(&result.trace,
        BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_SUPPORT_ACQUIRED,&support,NULL,NULL) &&
        sleeping && append_event(&result.trace,
        BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_SLEEP_ENTERED,&sleep,NULL,NULL) &&
        completed && append_event(&result.trace,
        BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_POSTCONDITION_COMPLETE,
        &complete,NULL,NULL) &&
        ball_rigid_collision_scenario_trace_3d_validate(&result.trace);
    const char* role_token=descriptor->base.representation_role==
        BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
            ? "reference_region_" : "compiler_child_";
    if (ok && result.trace.event_count==9 &&
        strstr(result.evidence.body_a_contact_child_id,role_token) &&
        strstr(result.evidence.body_b_contact_child_id,role_token))
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_EXPECTED_TRACE;
    if (result.evidence.maximum_penetration_m<=
        descriptor->maximum_penetration_relative*characteristic)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DEPTH_BOUNDS;
    if (result.evidence.maximum_pair_impulse_kg_mps>=
        descriptor->minimum_pair_impulse_kg_mps)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_IMPULSE_BOUNDS;
    if (result.evidence.maximum_position_correction_m<=
        descriptor->maximum_correction_relative*characteristic)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_CORRECTION_BOUNDS;
    if (result.evidence.maximum_mechanical_energy_j<=
        result.evidence.initial_mechanical_energy_j*
            (1.0+descriptor->maximum_energy_gain_relative))
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_ENERGY_BOUNDS;
    if (result.evidence.pair_contact_before_floor)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_NO_EARLY_FLOOR;
    if (supported && result.evidence.both_direct_floor_support &&
        result.evidence.minimum_support_margin_m>=
            descriptor->minimum_support_margin_relative*characteristic)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_SUPPORT_SETTLEMENT;
    if (completed && result.evidence.sleeping_hold_ticks>=
            descriptor->sleeping_hold_ticks &&
        result.evidence.maximum_sleep_position_drift_m<=
            descriptor->maximum_sleep_drift_relative*characteristic &&
        result.evidence.maximum_sleep_orientation_drift_rad<=
            descriptor->maximum_sleep_drift_relative)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_SLEEP_HOLD;
    if (completed && result.evidence.final_kinetic_energy_j==0.0)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_POSTCONDITION;
    ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
    *output=result;

cleanup_assets:
    ball_collision_compound_asset_3d_free(&floor_compound);
    ball_collision_convex_asset_3d_free(&floor_convex);
    return ok;
}
