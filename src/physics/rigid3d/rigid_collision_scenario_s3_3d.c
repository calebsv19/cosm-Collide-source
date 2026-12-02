#include "physics/rigid3d/rigid_collision_scenario_s3_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_manifest_guard_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_visual_recorder_3d.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"

enum { S3_PROJECTILE_BODY_ID = 3930, S3_TARGET_BODY_ID = 3931 };

typedef struct S3BoxAsset {
    BallCollisionConvexAsset3D convex;
    BallCollisionCompoundAsset3D compound;
} S3BoxAsset;

typedef struct S3Sample {
    uint64_t tick;
    BallCollisionVec3 position;
    BallCollisionVec3 velocity;
    BallCollisionVec3 angular_velocity;
    double penetration;
    double impulse;
    double correction;
    double kinetic_energy;
    size_t target_child;
} S3Sample;

static double axis_component(BallCollisionVec3 value, int axis) {
    return axis == 0 ? value.x : axis == 1 ? value.y : value.z;
}

static void set_axis_component(BallCollisionVec3* value, int axis,
                               double component) {
    if (axis == 0) value->x = component;
    else if (axis == 1) value->y = component;
    else value->z = component;
}

static bool make_projectile(double half, S3BoxAsset* out) {
    const BallCollisionVec3 p[8] = {
        {-half,-half,-half}, {half,-half,-half},
        {half,half,-half}, {-half,half,-half},
        {-half,-half,half}, {half,-half,half},
        {half,half,half}, {-half,half,half}};
    BallCollisionConvexHullBuild3DFailure hull_failure;
    if (!out || !ball_collision_convex_hull_build_3d_from_points(
            "s3_projectile_box", p, 8, &out->convex, &hull_failure))
        return false;
    const BallCollisionCompoundChild3D child = {
        .child_id = "s3_projectile_box",
        .asset = &out->convex,
        .local_orientation = {1.0, 0.0, 0.0, 0.0}};
    BallCollisionCompoundAsset3DFailure compound_failure;
    if (!ball_collision_compound_asset_3d_build(
            "s3_projectile", &child, 1, true, &out->compound,
            &compound_failure)) {
        ball_collision_convex_asset_3d_free(&out->convex);
        return false;
    }
    return true;
}

static void free_projectile(S3BoxAsset* asset) {
    ball_collision_compound_asset_3d_free(&asset->compound);
    ball_collision_convex_asset_3d_free(&asset->convex);
}

static double kinetic_energy(const BallRigidBody3D* body) {
    const BallCollisionVec3 v = body->velocity_mps;
    const BallCollisionVec3 w = body->angular_velocity_radps;
    return .5 * body->mass_kg * ball_collision_geometry_vec3_dot(v, v) +
        .5 * (body->inertia_kg_m2.x*w.x*w.x +
              body->inertia_kg_m2.y*w.y*w.y +
              body->inertia_kg_m2.z*w.z*w.z);
}

static bool append_event(BallRigidCollisionScenarioTrace3D* trace,
                         BallRigidCollisionScenarioEventKind3D kind,
                         const S3Sample* sample, const char* child_id) {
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
        .body_position_m = sample->position,
        .body_velocity_mps = sample->velocity,
        .body_angular_velocity_radps = sample->angular_velocity};
    if (child_id) {
        snprintf(event.child_a_id, sizeof(event.child_a_id), "s3_projectile_box");
        snprintf(event.child_b_id, sizeof(event.child_b_id), "%s", child_id);
    }
    return ball_rigid_collision_scenario_trace_3d_append(trace, &event);
}

bool ball_rigid_collision_scenario_s3_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS3Descriptor3D* output) {
    if (!output || role < BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE ||
        role > BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT)
        return false;
    *output = (BallRigidCollisionScenarioS3Descriptor3D){
        .base = {
            .schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_3D,
            .scenario_version = 1,
            .kind = BALL_RIGID_COLLISION_SCENARIO_3D_S3_PROJECTILE_COMPOUND,
            .fixture_id = BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET,
            .representation_role = role,
            .required_representation_capabilities =
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY |
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND,
            .placement = BALL_RIGID_COLLISION_SCENARIO_PLACEMENT_3D_SEPARATED,
            .placement_axis = 0,
            .expected_query_kind = BALL_CONVEX_PENETRATION_3D_OVERLAP},
        .projectile_half_extent_relative = .12,
        .initial_gap_relative = .55,
        .projectile_speed_mps = 2.0,
        .target_floor_clearance_relative = 5.0,
        .target_strike_height_fraction = .15,
        .fixed_dt_s = 1.0 / 240.0,
        .maximum_ticks = 480,
        .post_contact_ticks = 12,
        .projectile_mass_kg = .4,
        .restitution = .4,
        .friction = .15,
        .maximum_penetration_relative = .05,
        .minimum_response_impulse_kg_mps = .05,
        .maximum_correction_relative = .05,
        .maximum_energy_gain_relative = .05,
        .minimum_projectile_velocity_change_mps = .25,
        .minimum_floor_clearance_relative = 1.0};
    snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
             "s3_v1_C1_%s_box_projectile",
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                 ? "authored_reference" : "compiler_output");
    return ball_rigid_collision_scenario_s3_descriptor_validate_3d(output);
}

bool ball_rigid_collision_scenario_s3_z_up_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS3Descriptor3D* output) {
    if (!ball_rigid_collision_scenario_s3_descriptor_3d(role, output))
        return false;
    output->base.schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_Z_UP_3D;
    output->base.scenario_version = 2;
    output->base.coordinate_system =
        BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D;
    snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
             "s3_z_up_v2_C1_%s_box_projectile",
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                 ? "authored_reference" : "compiler_output");
    return ball_rigid_collision_scenario_s3_descriptor_validate_3d(output);
}

bool ball_rigid_collision_scenario_s3_descriptor_validate_3d(
    const BallRigidCollisionScenarioS3Descriptor3D* d) {
    return d && ball_rigid_collision_scenario_descriptor_3d_validate(&d->base) &&
        d->base.kind == BALL_RIGID_COLLISION_SCENARIO_3D_S3_PROJECTILE_COMPOUND &&
        d->base.fixture_id == BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET &&
        d->base.placement_axis == 0 && d->projectile_half_extent_relative > 0.0 &&
        d->initial_gap_relative > 0.0 && d->projectile_speed_mps > 0.0 &&
        d->target_floor_clearance_relative > d->minimum_floor_clearance_relative &&
        d->target_strike_height_fraction >= 0.0 &&
        d->target_strike_height_fraction <= 1.0 && d->fixed_dt_s > 0.0 &&
        d->maximum_ticks > d->post_contact_ticks && d->post_contact_ticks > 0 &&
        d->projectile_mass_kg > 0.0 && d->restitution >= 0.0 &&
        d->restitution <= 1.0 && d->friction >= 0.0 &&
        d->maximum_penetration_relative > 0.0 &&
        d->minimum_response_impulse_kg_mps > 0.0 &&
        d->maximum_correction_relative > 0.0 &&
        d->maximum_energy_gain_relative >= 0.0 &&
        d->minimum_projectile_velocity_change_mps > 0.0 &&
        d->minimum_floor_clearance_relative > 0.0;
}

bool ball_rigid_collision_scenario_s3_run_3d(
    const BallRigidCollisionScenarioS3Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS3Result3D* output) {
    if (!descriptor || !set || !output) return false;
    BallRigidCollisionScenarioS3Result3D result = {0};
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
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_NO_EARLY_FLOOR;
    if (!ball_rigid_collision_scenario_s3_descriptor_validate_3d(descriptor) ||
        !set->fixture || set->fixture->id != descriptor->base.fixture_id) {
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
    const BallCollisionVec3 span = ball_collision_geometry_vec3_sub(
        view->compound->local_aabb.max_m, view->compound->local_aabb.min_m);
    const double characteristic = fmin(span.x, fmin(span.y, span.z));
    if (!(characteristic > 0.0)) return false;
    result.evidence.characteristic_length_m = characteristic;
    const double projectile_half = descriptor->projectile_half_extent_relative *
                                   characteristic;
    S3BoxAsset projectile_asset = {0};
    if (!make_projectile(projectile_half, &projectile_asset)) return false;
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(
        descriptor->restitution, descriptor->friction);
    const int up_axis = native_z_up ? 2 : 1;
    const int cross_axis = native_z_up ? 1 : 2;
    const double target_up = descriptor->target_floor_clearance_relative *
        characteristic - axis_component(view->compound->local_aabb.min_m,
                                         up_axis);
    const double strike_up = target_up +
        axis_component(view->compound->local_aabb.min_m, up_axis) +
        axis_component(span, up_axis) *
            descriptor->target_strike_height_fraction;
    const double strike_cross = .5 *
        (axis_component(view->compound->local_aabb.min_m, cross_axis) +
         axis_component(view->compound->local_aabb.max_m, cross_axis));
    const double projectile_x = view->compound->local_aabb.min_m.x -
        projectile_half - descriptor->initial_gap_relative * characteristic;
    BallCollisionVec3 projectile_position = {projectile_x, 0.0, 0.0};
    BallCollisionVec3 target_position = {0};
    set_axis_component(&projectile_position, up_axis, strike_up);
    set_axis_component(&projectile_position, cross_axis, strike_cross);
    set_axis_component(&target_position, up_axis, target_up);
    BallRigid3DCompoundBody projectile, target;
    bool ok = ball_rigid3d_compound_body_init_dynamic(
        &projectile, S3_PROJECTILE_BODY_ID, &projectile_asset.compound,
        projectile_position,
        ball_collision_vec3(descriptor->projectile_speed_mps, 0.0, 0.0),
        descriptor->projectile_mass_kg, material) &&
        ball_rigid3d_compound_body_init_static(
            &target, S3_TARGET_BODY_ID, view->compound,
            target_position,
            ball_collision_quat3d_identity(), material);
    if (!ok) { free_projectile(&projectile_asset); return false; }
    result.evidence.minimum_floor_clearance_m = fmin(
        axis_component(projectile.body.position_m, up_axis) - projectile_half,
        axis_component(target.body.position_m, up_axis) +
            axis_component(view->compound->local_aabb.min_m, up_axis));
    if (fabs((view->compound->local_aabb.min_m.x -
              (projectile.body.position_m.x + projectile_half)) -
             descriptor->initial_gap_relative * characteristic) <=
            fmax(1e-10, characteristic*1e-10) &&
        result.evidence.minimum_floor_clearance_m >
            descriptor->minimum_floor_clearance_relative * characteristic)
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_INITIAL_STATE;
    BallRigid3DCompoundConstraintWorld* world = malloc(sizeof(*world));
    BallRigid3DCompoundWorldStepResult* step = malloc(sizeof(*step));
    if (!world || !step) {
        free(step);
        free(world);
        free_projectile(&projectile_asset);
        return false;
    }
    ball_rigid3d_compound_constraint_world_init(world);
    if (!ball_rigid3d_compound_constraint_world_add_body(world, &projectile) ||
        !ball_rigid3d_compound_constraint_world_add_body(world, &target)) {
        free(step);
        free(world);
        free_projectile(&projectile_asset);
        return false;
    }
    BallRigid3DCompoundWorldConfig config = native_z_up
        ? ball_rigid3d_compound_world_default_config()
        : ball_rigid3d_compound_world_legacy_y_up_config();
    config.contact_anchor_scale = characteristic;
    config.pair_solver.contact_anchor_scale = characteristic;
    config.child_aabb_padding_m = fmax(1e-10, characteristic*1e-8);
    config.pair_solver.position_slop_m = characteristic*.0005;
    config.pair_solver.max_position_correction_m = characteristic*.5;
    config.deep_overlap_threshold_m = characteristic*.25;
    config.split_max_correction_m = characteristic*.05;
    S3Sample initial = {.position = projectile.body.position_m,
        .velocity = projectile.body.velocity_mps,
        .angular_velocity = projectile.body.angular_velocity_radps,
        .kinetic_energy = kinetic_energy(&projectile.body)};
    BallRigidCollisionVisualRecorder3D* recorder =
        ball_rigid_collision_visual_recorder_3d_active();
    if (recorder) {
        recorder->primary_kind = BALL_RIGID_COLLISION_VISUAL_BODY_3D_BOX;
        recorder->primary_motion = BALL_RIGID_COLLISION_VISUAL_MOTION_3D_DYNAMIC;
        recorder->primary_half_extent_m = ball_collision_vec3(
            projectile_half, projectile_half, projectile_half);
        recorder->secondary_kind = BALL_RIGID_COLLISION_VISUAL_BODY_3D_COMPOUND;
        recorder->secondary_motion = BALL_RIGID_COLLISION_VISUAL_MOTION_3D_STATIC;
        (void)ball_rigid_collision_visual_recorder_3d_capture(
            recorder, 0, &projectile, &target,
            BALL_CONVEX_PENETRATION_3D_SEPARATED, 0.0, 0.0, 0.0, 0,
            SIZE_MAX, BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_NONE);
    }
    S3Sample approach = initial, first = {0}, maximum = {0}, end = {0}, complete = {0};
    approach.tick = 1;
    result.evidence.initial_kinetic_energy_j = initial.kinetic_energy;
    result.evidence.maximum_kinetic_energy_j = initial.kinetic_energy;
    bool contacted = false, contact_ended = false, completed = false;
    uint32_t post_ticks = 0;
    for (uint32_t tick = 1; tick <= descriptor->maximum_ticks; ++tick) {
        projectile.body.position_m = ball_collision_geometry_vec3_add(
            projectile.body.position_m,
            ball_collision_geometry_vec3_scale(projectile.body.velocity_mps,
                                               descriptor->fixed_dt_s));
        if (!ball_rigid_body_integrate_orientation_3d(
                &projectile.body, descriptor->fixed_dt_s)) {
            free(step);
            free(world);
            free_projectile(&projectile_asset);
            return false;
        }
        if (!ball_rigid3d_compound_constraint_world_step(
                world, tick, &config, step)) {
            free(step);
            free(world);
            free_projectile(&projectile_asset);
            return false;
        }
        S3Sample sample = {.tick = tick, .position = projectile.body.position_m,
            .velocity = projectile.body.velocity_mps,
            .angular_velocity = projectile.body.angular_velocity_radps,
            .penetration = step->maximum_penetration_m,
            .impulse = step->solved_impulse_kg_mps,
            .correction = step->maximum_split_correction_m,
            .kinetic_energy = kinetic_energy(&projectile.body)};
        if (tick == 1) approach = sample;
        for (size_t c = 0; c < step->constraints_solved; ++c) {
            const BallRigid3DCompoundWorldConstraintResult* constraint =
                &step->constraints[c];
            sample.correction = fmax(sample.correction,
                                     constraint->solver.position_correction_m);
            if (constraint->body_b_id == S3_TARGET_BODY_ID &&
                constraint->contacts.contact_count)
                sample.target_child = constraint->contacts.contacts[0].child_b;
            else if (constraint->body_a_id == S3_TARGET_BODY_ID &&
                     constraint->contacts.contact_count)
                sample.target_child = constraint->contacts.contacts[0].child_a;
        }
        if (recorder)
            (void)ball_rigid_collision_visual_recorder_3d_capture(
                recorder, tick, &projectile, &target,
                step->constraints_solved ? BALL_CONVEX_PENETRATION_3D_OVERLAP
                                         : BALL_CONVEX_PENETRATION_3D_SEPARATED,
                sample.penetration, sample.impulse, sample.correction,
                step->constraints_solved && sample.target_child < 64
                    ? UINT64_C(1) << sample.target_child : 0,
                step->constraints_solved ? sample.target_child : SIZE_MAX,
                BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_NONE);
        result.evidence.minimum_floor_clearance_m = fmin(
            result.evidence.minimum_floor_clearance_m,
            axis_component(projectile.body.position_m, up_axis) -
                projectile_half);
        result.evidence.maximum_kinetic_energy_j = fmax(
            result.evidence.maximum_kinetic_energy_j, sample.kinetic_energy);
        result.evidence.maximum_penetration_m = fmax(
            result.evidence.maximum_penetration_m, sample.penetration);
        result.evidence.maximum_normal_impulse_kg_mps = fmax(
            result.evidence.maximum_normal_impulse_kg_mps, sample.impulse);
        result.evidence.maximum_position_correction_m = fmax(
            result.evidence.maximum_position_correction_m, sample.correction);
        if (!contacted && step->constraints_solved) {
            contacted = true; first = sample; maximum = sample;
            result.evidence.first_contact_tick = tick;
        }
        if (step->constraints_solved && sample.penetration >= maximum.penetration) {
            maximum = sample;
            result.evidence.maximum_compression_tick = tick;
        }
        if (contacted && !contact_ended && !step->constraints_solved) {
            contact_ended = true; end = sample;
            result.evidence.contact_end_tick = tick;
            result.evidence.contact_end_projectile_velocity_x_mps = sample.velocity.x;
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
    if (maximum.target_child < view->compound->child_count &&
        view->compound->children[maximum.target_child].asset)
        snprintf(result.evidence.target_contact_child_id,
                 sizeof(result.evidence.target_contact_child_id), "%s",
                 view->compound->children[maximum.target_child].asset->asset_id);
    result.evidence.projectile_velocity_change_mps =
        initial.velocity.x - result.evidence.contact_end_projectile_velocity_x_mps;
    ball_rigid_collision_scenario_trace_3d_init(&result.trace);
    ok = append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED,
            &initial, NULL) &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_APPROACH_STARTED,
            &approach, NULL) && contacted &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_BEGIN,
            &first, result.evidence.target_contact_child_id) &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_MAXIMUM_COMPRESSION,
            &maximum, result.evidence.target_contact_child_id) &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_RESPONSE_APPLIED,
            &maximum, result.evidence.target_contact_child_id) && contact_ended &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_END, &end, NULL) &&
         completed && append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_POSTCONDITION_COMPLETE,
            &complete, NULL) &&
         ball_rigid_collision_scenario_trace_3d_validate(&result.trace);
    if (ok && result.trace.event_count == 7 &&
        (maximum.impulse > 0.0 || maximum.correction > 0.0))
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_EXPECTED_TRACE;
    if (result.evidence.maximum_penetration_m <=
        descriptor->maximum_penetration_relative*characteristic)
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DEPTH_BOUNDS;
    if (result.evidence.maximum_normal_impulse_kg_mps >=
        descriptor->minimum_response_impulse_kg_mps)
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_IMPULSE_BOUNDS;
    if (result.evidence.maximum_position_correction_m <=
        descriptor->maximum_correction_relative*characteristic)
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_CORRECTION_BOUNDS;
    if (result.evidence.maximum_kinetic_energy_j <=
        result.evidence.initial_kinetic_energy_j *
            (1.0 + descriptor->maximum_energy_gain_relative))
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_ENERGY_BOUNDS;
    if (completed && result.evidence.projectile_velocity_change_mps >=
        descriptor->minimum_projectile_velocity_change_mps)
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_POSTCONDITION;
    if (result.evidence.minimum_floor_clearance_m >=
        descriptor->minimum_floor_clearance_relative*characteristic)
        result.acceptance.passed_checks |= BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_NO_EARLY_FLOOR;
    ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
    free_projectile(&projectile_asset);
    *output = result;
    return true;
}
