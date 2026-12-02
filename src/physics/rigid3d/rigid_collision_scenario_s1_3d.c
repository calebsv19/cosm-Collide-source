#include "physics/rigid3d/rigid_collision_scenario_s1_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_manifest_guard_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_visual_recorder_3d.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"

enum { S1_DYNAMIC_BODY_ID = 3902, S1_FLOOR_BODY_ID = 3910 };

typedef struct S1FloorAsset {
    BallCollisionConvexAsset3D convex;
    BallCollisionCompoundAsset3D compound;
} S1FloorAsset;

typedef struct S1Sample {
    uint64_t tick;
    BallCollisionVec3 position;
    BallCollisionQuat3D orientation;
    BallCollisionVec3 velocity;
    BallCollisionVec3 angular_velocity;
    double penetration;
    double impulse;
    double correction;
    double kinetic_energy;
    size_t child_index;
} S1Sample;

static bool finite_vec(BallCollisionVec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static double kinetic_energy(const BallRigidBody3D* body) {
    const double linear = .5 * body->mass_kg *
        ball_collision_geometry_vec3_dot(body->velocity_mps, body->velocity_mps);
    const BallCollisionVec3 w = body->angular_velocity_radps;
    const double angular = .5 * (body->inertia_kg_m2.x * w.x * w.x +
                                 body->inertia_kg_m2.y * w.y * w.y +
                                 body->inertia_kg_m2.z * w.z * w.z);
    return linear + angular;
}

static double mechanical_energy(const BallRigidBody3D* body,
                                BallCollisionVec3 gravity) {
    return kinetic_energy(body) - body->mass_kg *
        ball_collision_geometry_vec3_dot(gravity, body->position_m);
}

static double axis_component(BallCollisionVec3 value, int axis) {
    return axis == 0 ? value.x : axis == 1 ? value.y : value.z;
}

static void set_axis_component(BallCollisionVec3* value, int axis,
                               double component) {
    if (axis == 0) value->x = component;
    else if (axis == 1) value->y = component;
    else value->z = component;
}

static BallCollisionVec3 axis_direction(int axis, double sign) {
    BallCollisionVec3 result = {0};
    set_axis_component(&result, axis, sign);
    return result;
}

static double angular_speed(BallCollisionVec3 w) {
    return sqrt(ball_collision_geometry_vec3_dot(w, w));
}

static double orientation_change(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    double dot = fabs(a.w*b.w + a.x*b.x + a.y*b.y + a.z*b.z);
    if (dot > 1.0) dot = 1.0;
    return 2.0 * acos(dot);
}

static bool drop_descriptor_validate(
    const BallRigidCollisionScenarioS1Descriptor3D* d) {
    const double q2 = d ? d->initial_orientation.w*d->initial_orientation.w +
        d->initial_orientation.x*d->initial_orientation.x +
        d->initial_orientation.y*d->initial_orientation.y +
        d->initial_orientation.z*d->initial_orientation.z : 0.0;
    return d && ball_rigid_collision_scenario_descriptor_3d_validate(&d->base) &&
        (d->base.kind == BALL_RIGID_COLLISION_SCENARIO_3D_S1_FACE_DROP ||
         d->base.kind == BALL_RIGID_COLLISION_SCENARIO_3D_S2_EDGE_CORNER_DROP) &&
        d->base.fixture_id == BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX &&
        (d->base.placement_axis == 1 || d->base.placement_axis == 2) &&
        finite_vec(d->initial_linear_velocity_mps) &&
        finite_vec(d->initial_angular_velocity_radps) && finite_vec(d->gravity_mps2) &&
        isfinite(q2) && fabs(q2 - 1.0) <= 1e-10 &&
        ((d->base.placement_axis == 1 && d->gravity_mps2.x == 0.0 &&
          d->gravity_mps2.y < 0.0 && d->gravity_mps2.z == 0.0) ||
         (d->base.placement_axis == 2 && d->gravity_mps2.x == 0.0 &&
          d->gravity_mps2.y == 0.0 && d->gravity_mps2.z < 0.0)) &&
        d->initial_clearance_relative > 0.0 &&
        d->fixed_dt_s > 0.0 && d->maximum_ticks > d->post_contact_ticks &&
        d->post_contact_ticks > 0 && d->mass_kg > 0.0 &&
        d->restitution >= 0.0 && d->restitution <= 1.0 &&
        d->friction >= 0.0 && d->maximum_penetration_relative > 0.0 &&
        d->minimum_response_impulse_kg_mps > 0.0 &&
        d->maximum_correction_relative > 0.0 &&
        d->maximum_energy_gain_relative >= 0.0 &&
        d->minimum_post_contact_upward_speed_mps > 0.0;
}

static bool make_floor(double characteristic_length, int up_axis,
                       S1FloorAsset* out) {
    if (!out || !(characteristic_length > 0.0)) return false;
    const double half_width = characteristic_length * 4.0;
    const double half_thickness = characteristic_length * .05;
    const BallCollisionVec3 p[8] = {
        {-half_width,-half_thickness,-half_width},
        { half_width,-half_thickness,-half_width},
        { half_width, half_thickness,-half_width},
        {-half_width, half_thickness,-half_width},
        {-half_width,-half_thickness, half_width},
        { half_width,-half_thickness, half_width},
        { half_width, half_thickness, half_width},
        {-half_width, half_thickness, half_width}};
    BallCollisionVec3 points[8];
    for (size_t i = 0; i < 8; ++i)
        points[i] = up_axis == 2
            ? (BallCollisionVec3){p[i].x, -p[i].z, p[i].y} : p[i];
    BallCollisionConvexHullBuild3DFailure hull_failure;
    if (!ball_collision_convex_hull_build_3d_from_points(
            "s1_floor_convex", points, 8, &out->convex, &hull_failure))
        return false;
    const BallCollisionCompoundChild3D child = {
        .child_id = "s1_floor_surface",
        .asset = &out->convex,
        .local_orientation = {1.0, 0.0, 0.0, 0.0}};
    BallCollisionCompoundAsset3DFailure compound_failure;
    if (!ball_collision_compound_asset_3d_build(
            "s1_floor", &child, 1, true, &out->compound,
            &compound_failure)) {
        ball_collision_convex_asset_3d_free(&out->convex);
        return false;
    }
    return true;
}

static void free_floor(S1FloorAsset* floor) {
    if (!floor) return;
    ball_collision_compound_asset_3d_free(&floor->compound);
    ball_collision_convex_asset_3d_free(&floor->convex);
}

bool ball_rigid_collision_scenario_s1_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS1Descriptor3D* output) {
    if (!output || role < BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE ||
        role > BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT)
        return false;
    *output = (BallRigidCollisionScenarioS1Descriptor3D){
        .base = {
            .schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_3D,
            .scenario_version = 1,
            .kind = BALL_RIGID_COLLISION_SCENARIO_3D_S1_FACE_DROP,
            .fixture_id = BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX,
            .representation_role = role,
            .required_representation_capabilities =
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY |
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND,
            .placement = BALL_RIGID_COLLISION_SCENARIO_PLACEMENT_3D_SEPARATED,
            .placement_axis = 1,
            .expected_query_kind = BALL_CONVEX_PENETRATION_3D_OVERLAP},
        .initial_orientation = {1.0, 0.0, 0.0, 0.0},
        .initial_linear_velocity_mps = {0.0, 0.0, 0.0},
        .initial_angular_velocity_radps = {0.0, 0.0, 0.0},
        .gravity_mps2 = {0.0, -9.81, 0.0},
        .initial_clearance_relative = .5,
        .fixed_dt_s = 1.0 / 240.0,
        .maximum_ticks = 480,
        .post_contact_ticks = 12,
        .mass_kg = 1.0,
        .restitution = .35,
        .friction = .5,
        .maximum_penetration_relative = .03,
        .minimum_response_impulse_kg_mps = .1,
        .maximum_correction_relative = .03,
        .maximum_energy_gain_relative = .05,
        .minimum_post_contact_upward_speed_mps = .05};
    snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
             "s1_v1_C0_%s_broad_face_drop",
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                 ? "authored_reference" : "compiler_output");
    return ball_rigid_collision_scenario_s1_descriptor_validate_3d(output);
}

bool ball_rigid_collision_scenario_s1_z_up_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS1Descriptor3D* output) {
    if (!ball_rigid_collision_scenario_s1_descriptor_3d(role, output))
        return false;
    output->base.schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_Z_UP_3D;
    output->base.scenario_version = 2;
    output->base.coordinate_system =
        BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D;
    output->base.placement_axis = 2;
    output->gravity_mps2 = (BallCollisionVec3){0.0, 0.0, -9.81};
    snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
             "s1_z_up_v2_C0_%s_broad_face_drop",
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                 ? "authored_reference" : "compiler_output");
    return ball_rigid_collision_scenario_s1_descriptor_validate_3d(output);
}

bool ball_rigid_collision_scenario_s1_descriptor_validate_3d(
    const BallRigidCollisionScenarioS1Descriptor3D* d) {
    return drop_descriptor_validate(d) &&
        d->base.kind == BALL_RIGID_COLLISION_SCENARIO_3D_S1_FACE_DROP &&
        d->initial_orientation.w == 1.0 && d->initial_orientation.x == 0.0 &&
        d->initial_orientation.y == 0.0 && d->initial_orientation.z == 0.0;
}

static bool append_event(BallRigidCollisionScenarioTrace3D* trace,
                         BallRigidCollisionScenarioEventKind3D kind,
                         const S1Sample* sample, const char* child_id) {
    BallRigidCollisionScenarioEvent3D event = {
        .tick = sample->tick,
        .kind = kind,
        .query_kind = kind == BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED ||
                      kind == BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_APPROACH_STARTED ||
                      kind == BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_END ||
                      kind == BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_POSTCONDITION_COMPLETE
            ? BALL_CONVEX_PENETRATION_3D_SEPARATED
            : BALL_CONVEX_PENETRATION_3D_OVERLAP,
        .penetration_depth_m = sample->penetration,
        .normal_impulse_kg_mps = sample->impulse,
        .position_correction_m = sample->correction,
        .kinetic_energy_j = sample->kinetic_energy,
        .body_position_m = sample->position,
        .body_orientation = sample->orientation,
        .body_velocity_mps = sample->velocity,
        .body_angular_velocity_radps = sample->angular_velocity};
    if (child_id) {
        snprintf(event.child_a_id, sizeof(event.child_a_id), "%s", child_id);
        snprintf(event.child_b_id, sizeof(event.child_b_id), "s1_floor_surface");
    }
    return ball_rigid_collision_scenario_trace_3d_append(trace, &event);
}

bool ball_rigid_collision_scenario_drop_run_3d(
    const BallRigidCollisionScenarioS1Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS1Result3D* output) {
    if (!descriptor || !set || !output) return false;
    BallRigidCollisionScenarioS1Result3D result = {0};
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
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_POSTCONDITION;
    if (!drop_descriptor_validate(descriptor) ||
        !set->fixture || descriptor->base.fixture_id != set->fixture->id) {
        result.acceptance.defect_route =
            BALL_RIGID_COLLISION_SCENARIO_DEFECT_3D_PRESET_AUTHORING;
        ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
        *output = result;
        return true;
    }
    result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DESCRIPTOR;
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
        descriptor->base.representation_role >= 0 &&
        descriptor->base.representation_role < 3
            ? &set->views[descriptor->base.representation_role] : NULL;
    if (!view || !view->compound) return false;
    const int up_axis = descriptor->base.placement_axis;
    const double characteristic =
        axis_component(view->compound->local_aabb.max_m, up_axis) -
        axis_component(view->compound->local_aabb.min_m, up_axis);
    if (!(characteristic > 0.0) || !isfinite(characteristic)) return false;
    result.evidence.characteristic_length_m = characteristic;
    S1FloorAsset floor_asset = {0};
    if (!make_floor(characteristic, up_axis, &floor_asset)) return false;
    const double floor_half_thickness = characteristic * .05;
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(
        descriptor->restitution, descriptor->friction);
    BallRigid3DCompoundBody body, floor;
    bool ok = ball_rigid3d_compound_body_init_dynamic(
        &body, S1_DYNAMIC_BODY_ID, view->compound,
        ball_collision_vec3(0.0, 0.0, 0.0),
        descriptor->initial_linear_velocity_mps, descriptor->mass_kg, material) &&
        ball_rigid3d_compound_body_init_static(
            &floor, S1_FLOOR_BODY_ID, &floor_asset.compound,
            axis_direction(up_axis, -floor_half_thickness),
            ball_collision_quat3d_identity(), material);
    if (!ok) { free_floor(&floor_asset); return false; }
    body.body.orientation = descriptor->initial_orientation;
    body.body.angular_velocity_radps = descriptor->initial_angular_velocity_radps;
    double bottom_from_center = INFINITY;
    for (size_t child = 0; child < body.compound->child_count; ++child) {
        BallGjkShape3D shape;
        BallCollisionVec3 lowest;
        if (!ball_rigid3d_compound_body_child_shape(&body, child, &shape) ||
            !ball_gjk_shape_support_3d(&shape, axis_direction(up_axis, -1.0),
                                       &lowest)) {
            free_floor(&floor_asset);
            return false;
        }
        bottom_from_center = fmin(bottom_from_center,
                                  axis_component(lowest, up_axis));
    }
    set_axis_component(&body.body.position_m, up_axis,
        descriptor->initial_clearance_relative * characteristic -
        bottom_from_center);
    if (!ball_rigid3d_compound_body_validate(&body)) {
        free_floor(&floor_asset);
        return false;
    }
    const double initial_clearance =
        axis_component(body.body.position_m, up_axis) + bottom_from_center;
    if (fabs(initial_clearance - descriptor->initial_clearance_relative * characteristic) <=
        fmax(1e-10, characteristic * 1e-10))
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_INITIAL_STATE;

    BallRigid3DCompoundConstraintWorld* world = malloc(sizeof(*world));
    BallRigid3DCompoundWorldStepResult* step = malloc(sizeof(*step));
    if (!world || !step) {
        free(step);
        free(world);
        free_floor(&floor_asset);
        return false;
    }
    ball_rigid3d_compound_constraint_world_init(world);
    if (!ball_rigid3d_compound_constraint_world_add_body(world, &body) ||
        !ball_rigid3d_compound_constraint_world_add_body(world, &floor)) {
        free(step);
        free(world);
        free_floor(&floor_asset);
        return false;
    }
    BallRigid3DCompoundWorldConfig config = up_axis == 2
        ? ball_rigid3d_compound_world_default_config()
        : ball_rigid3d_compound_world_legacy_y_up_config();
    config.contact_anchor_scale = characteristic;
    config.pair_solver.contact_anchor_scale = characteristic;
    config.child_aabb_padding_m = fmax(1e-10, characteristic * 1e-8);
    config.pair_solver.position_slop_m = characteristic * .0005;
    config.pair_solver.max_position_correction_m = characteristic * .5;
    config.deep_overlap_threshold_m = characteristic * .25;
    config.split_max_correction_m = characteristic * .05;

    S1Sample initial = {.tick = 0, .position = body.body.position_m,
        .orientation = body.body.orientation,
        .velocity = body.body.velocity_mps,
        .angular_velocity = body.body.angular_velocity_radps,
        .kinetic_energy = kinetic_energy(&body.body)};
    BallRigidCollisionVisualRecorder3D* recorder =
        ball_rigid_collision_visual_recorder_3d_active();
    if (recorder) {
        recorder->primary_kind = BALL_RIGID_COLLISION_VISUAL_BODY_3D_COMPOUND;
        recorder->primary_motion = BALL_RIGID_COLLISION_VISUAL_MOTION_3D_DYNAMIC;
        recorder->floor_visible = true;
        (void)ball_rigid_collision_visual_recorder_3d_capture(
            recorder, 0, &body, NULL, BALL_CONVEX_PENETRATION_3D_SEPARATED,
            0.0, 0.0, 0.0, 0, SIZE_MAX,
            BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_NONE);
    }
    S1Sample approach = initial, first = {0}, maximum = {0}, end = {0}, complete = {0};
    approach.tick = 1;
    bool contacted = false, contact_ended = false, completed = false;
    uint32_t post_ticks = 0;
    result.evidence.initial_mechanical_energy_j =
        mechanical_energy(&body.body, descriptor->gravity_mps2);
    result.evidence.maximum_mechanical_energy_j = result.evidence.initial_mechanical_energy_j;
    for (uint32_t tick = 1; tick <= descriptor->maximum_ticks; ++tick) {
        body.body.velocity_mps = ball_collision_geometry_vec3_add(
            body.body.velocity_mps,
            ball_collision_geometry_vec3_scale(descriptor->gravity_mps2,
                                               descriptor->fixed_dt_s));
        body.body.position_m = ball_collision_geometry_vec3_add(
            body.body.position_m,
            ball_collision_geometry_vec3_scale(body.body.velocity_mps,
                                               descriptor->fixed_dt_s));
        if (!ball_rigid_body_integrate_orientation_3d(&body.body,
                                                      descriptor->fixed_dt_s)) {
            free(step);
            free(world);
            free_floor(&floor_asset);
            return false;
        }
        if (!ball_rigid3d_compound_constraint_world_step(world, tick,
                                                         &config, step)) {
            free(step);
            free(world);
            free_floor(&floor_asset);
            return false;
        }
        S1Sample sample = {.tick = tick, .position = body.body.position_m,
            .orientation = body.body.orientation,
            .velocity = body.body.velocity_mps,
            .angular_velocity = body.body.angular_velocity_radps,
            .penetration = step->maximum_penetration_m,
            .impulse = step->solved_impulse_kg_mps,
            .correction = step->maximum_split_correction_m,
            .kinetic_energy = kinetic_energy(&body.body)};
        if (tick == 1) approach = sample;
        for (size_t c = 0; c < step->constraints_solved; ++c) {
            const BallRigid3DCompoundWorldConstraintResult* constraint =
                &step->constraints[c];
            sample.correction = fmax(sample.correction,
                                     constraint->solver.position_correction_m);
            if (constraint->body_a_id == S1_DYNAMIC_BODY_ID &&
                constraint->contacts.contact_count)
                sample.child_index = constraint->contacts.contacts[0].child_a;
            else if (constraint->body_b_id == S1_DYNAMIC_BODY_ID &&
                     constraint->contacts.contact_count)
                sample.child_index = constraint->contacts.contacts[0].child_b;
        }
        if (recorder)
            (void)ball_rigid_collision_visual_recorder_3d_capture(
                recorder, tick, &body, NULL,
                step->constraints_solved ? BALL_CONVEX_PENETRATION_3D_OVERLAP
                                         : BALL_CONVEX_PENETRATION_3D_SEPARATED,
                sample.penetration, sample.impulse, sample.correction,
                step->constraints_solved && sample.child_index < 64
                    ? UINT64_C(1) << sample.child_index : 0,
                step->constraints_solved ? sample.child_index : SIZE_MAX,
                BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_NONE);
        const double energy = mechanical_energy(&body.body,
                                                descriptor->gravity_mps2);
        result.evidence.maximum_mechanical_energy_j =
            fmax(result.evidence.maximum_mechanical_energy_j, energy);
        if (!contacted && step->constraints_solved) {
            contacted = true;
            first = sample;
            maximum = sample;
            result.evidence.first_contact_tick = tick;
        }
        if (step->constraints_solved && sample.penetration >= maximum.penetration) {
            maximum = sample;
            result.evidence.maximum_compression_tick = tick;
        }
        result.evidence.maximum_penetration_m =
            fmax(result.evidence.maximum_penetration_m, sample.penetration);
        result.evidence.maximum_normal_impulse_kg_mps =
            fmax(result.evidence.maximum_normal_impulse_kg_mps, sample.impulse);
        result.evidence.maximum_position_correction_m =
            fmax(result.evidence.maximum_position_correction_m, sample.correction);
        result.evidence.maximum_angular_speed_radps =
            fmax(result.evidence.maximum_angular_speed_radps,
                 angular_speed(body.body.angular_velocity_radps));
        result.evidence.maximum_abs_angular_velocity_radps.x =
            fmax(result.evidence.maximum_abs_angular_velocity_radps.x,
                 fabs(body.body.angular_velocity_radps.x));
        result.evidence.maximum_abs_angular_velocity_radps.y =
            fmax(result.evidence.maximum_abs_angular_velocity_radps.y,
                 fabs(body.body.angular_velocity_radps.y));
        result.evidence.maximum_abs_angular_velocity_radps.z =
            fmax(result.evidence.maximum_abs_angular_velocity_radps.z,
                 fabs(body.body.angular_velocity_radps.z));
        result.evidence.maximum_orientation_change_rad =
            fmax(result.evidence.maximum_orientation_change_rad,
                 orientation_change(descriptor->initial_orientation,
                                    body.body.orientation));
        if (contacted && !contact_ended && !step->constraints_solved) {
            contact_ended = true;
            end = sample;
            result.evidence.contact_end_tick = tick;
            result.evidence.contact_end_upward_speed_mps =
                axis_component(sample.velocity, up_axis);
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
    const char* role_token = descriptor->base.representation_role ==
        BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
            ? "reference_region" : "compiler_child";
    snprintf(result.evidence.contact_child_id,
             sizeof(result.evidence.contact_child_id), "%s_%s_%02zu",
             set->fixture->asset_id, role_token, maximum.child_index);
    ball_rigid_collision_scenario_trace_3d_init(&result.trace);
    ok = append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED,
            &initial, NULL) &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_APPROACH_STARTED,
            &approach, NULL) && contacted &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_BEGIN,
            &first, result.evidence.contact_child_id) &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_MAXIMUM_COMPRESSION,
            &maximum, result.evidence.contact_child_id) &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_RESPONSE_APPLIED,
            &maximum, result.evidence.contact_child_id) && contact_ended &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_END,
            &end, NULL) && completed &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_POSTCONDITION_COMPLETE,
            &complete, NULL) &&
         ball_rigid_collision_scenario_trace_3d_validate(&result.trace);
    if (ok && result.trace.event_count == 7 &&
        (maximum.impulse > 0.0 || maximum.correction > 0.0))
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_EXPECTED_TRACE;
    if (result.evidence.maximum_penetration_m <=
        descriptor->maximum_penetration_relative * characteristic)
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DEPTH_BOUNDS;
    if (result.evidence.maximum_normal_impulse_kg_mps >=
        descriptor->minimum_response_impulse_kg_mps)
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_IMPULSE_BOUNDS;
    if (result.evidence.maximum_position_correction_m <=
        descriptor->maximum_correction_relative * characteristic)
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_CORRECTION_BOUNDS;
    if (result.evidence.maximum_mechanical_energy_j <=
        result.evidence.initial_mechanical_energy_j *
            (1.0 + descriptor->maximum_energy_gain_relative))
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_ENERGY_BOUNDS;
    if (completed && result.evidence.contact_end_upward_speed_mps >=
        descriptor->minimum_post_contact_upward_speed_mps &&
        axis_component(complete.position, up_axis) + bottom_from_center > 0.0)
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_POSTCONDITION;
    ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
    free_floor(&floor_asset);
    *output = result;
    return true;
}

bool ball_rigid_collision_scenario_s1_run_3d(
    const BallRigidCollisionScenarioS1Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS1Result3D* output) {
    if (!descriptor || !set || !output) return false;
    if (!ball_rigid_collision_scenario_s1_descriptor_validate_3d(descriptor)) {
        BallRigidCollisionScenarioS1Result3D result = {0};
        result.descriptor = *descriptor;
        result.acceptance.required_checks =
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DESCRIPTOR;
        result.acceptance.defect_route =
            BALL_RIGID_COLLISION_SCENARIO_DEFECT_3D_PRESET_AUTHORING;
        ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
        *output = result;
        return true;
    }
    return ball_rigid_collision_scenario_drop_run_3d(descriptor, set, output);
}
