#include "physics/rigid3d/rigid_collision_scenario_s4_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_manifest_guard_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_visual_recorder_3d.h"
#include "physics/rigid3d/rigid_compound_constraint_world_3d.h"

enum { S4_SLIDER_BODY_ID = 3940, S4_TARGET_BODY_ID = 3941 };

typedef struct S4BoxAsset {
    BallCollisionConvexAsset3D convex;
    BallCollisionCompoundAsset3D compound;
} S4BoxAsset;

typedef struct S4Sample {
    uint64_t tick;
    BallCollisionVec3 position;
    BallCollisionVec3 velocity;
    BallCollisionVec3 angular_velocity;
    double penetration;
    double impulse;
    double correction;
    double kinetic_energy;
    double progress;
    uint64_t target_children_mask;
    size_t first_target_child;
    bool has_contact;
} S4Sample;

static BallCollisionVec3 transpose_mul(BallCollisionMat3D matrix,
                                       BallCollisionVec3 value) {
    return ball_collision_vec3(
        matrix.m[0][0] * value.x + matrix.m[1][0] * value.y +
            matrix.m[2][0] * value.z,
        matrix.m[0][1] * value.x + matrix.m[1][1] * value.y +
            matrix.m[2][1] * value.z,
        matrix.m[0][2] * value.x + matrix.m[1][2] * value.y +
            matrix.m[2][2] * value.z);
}

static bool normalized(BallCollisionVec3 value, BallCollisionVec3* output) {
    const double length = sqrt(ball_collision_geometry_vec3_dot(value, value));
    if (!output || !(length > 1e-12) || !isfinite(length)) return false;
    *output = ball_collision_geometry_vec3_scale(value, 1.0 / length);
    return true;
}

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

static bool make_slider(double half, S4BoxAsset* output) {
    const BallCollisionVec3 points[8] = {
        {-half,-half,-half}, {half,-half,-half},
        {half,half,-half}, {-half,half,-half},
        {-half,-half,half}, {half,-half,half},
        {half,half,half}, {-half,half,half}};
    BallCollisionConvexHullBuild3DFailure hull_failure;
    if (!output || !ball_collision_convex_hull_build_3d_from_points(
            "s4_slider_box", points, 8, &output->convex, &hull_failure))
        return false;
    const BallCollisionCompoundChild3D child = {
        .child_id = "s4_slider_box",
        .asset = &output->convex,
        .local_orientation = {1.0, 0.0, 0.0, 0.0}};
    BallCollisionCompoundAsset3DFailure compound_failure;
    if (!ball_collision_compound_asset_3d_build(
            "s4_slider", &child, 1, true, &output->compound,
            &compound_failure)) {
        ball_collision_convex_asset_3d_free(&output->convex);
        return false;
    }
    return true;
}

static void free_slider(S4BoxAsset* asset) {
    ball_collision_compound_asset_3d_free(&asset->compound);
    ball_collision_convex_asset_3d_free(&asset->convex);
}

static double kinetic_energy(const BallRigidBody3D* body) {
    const BallCollisionVec3 velocity = body->velocity_mps;
    const BallCollisionVec3 angular = body->angular_velocity_radps;
    return .5 * body->mass_kg * ball_collision_geometry_vec3_dot(velocity, velocity) +
        .5 * (body->inertia_kg_m2.x * angular.x * angular.x +
              body->inertia_kg_m2.y * angular.y * angular.y +
              body->inertia_kg_m2.z * angular.z * angular.z);
}

static double mechanical_energy(const BallRigidBody3D* body,
                                BallCollisionVec3 support_normal,
                                double gravity_mps2) {
    return kinetic_energy(body) + body->mass_kg * gravity_mps2 *
        ball_collision_geometry_vec3_dot(body->position_m, support_normal);
}

static bool append_event(BallRigidCollisionScenarioTrace3D* trace,
                         BallRigidCollisionScenarioEventKind3D kind,
                         const S4Sample* sample, const char* target_child_id) {
    BallRigidCollisionScenarioEvent3D event = {
        .tick = sample->tick,
        .kind = kind,
        .query_kind = sample->has_contact
            ? BALL_CONVEX_PENETRATION_3D_OVERLAP
            : BALL_CONVEX_PENETRATION_3D_SEPARATED,
        .penetration_depth_m = sample->penetration,
        .normal_impulse_kg_mps = sample->impulse,
        .position_correction_m = sample->correction,
        .kinetic_energy_j = sample->kinetic_energy,
        .body_position_m = sample->position,
        .body_velocity_mps = sample->velocity,
        .body_angular_velocity_radps = sample->angular_velocity};
    if (target_child_id && target_child_id[0]) {
        snprintf(event.child_a_id, sizeof(event.child_a_id), "s4_slider_box");
        snprintf(event.child_b_id, sizeof(event.child_b_id), "%s",
                 target_child_id);
    }
    return ball_rigid_collision_scenario_trace_3d_append(trace, &event);
}

bool ball_rigid_collision_scenario_s4_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS4Descriptor3D* output) {
    if (!output || role < BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE ||
        role > BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT)
        return false;
    *output = (BallRigidCollisionScenarioS4Descriptor3D){
        .base = {
            .schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_3D,
            .scenario_version = 1,
            .kind = BALL_RIGID_COLLISION_SCENARIO_3D_S4_CHILD_SEAM_SLIDE,
            .fixture_id = BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET,
            .representation_role = role,
            .required_representation_capabilities =
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY |
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_SEMANTIC_REGIONS |
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND,
            .placement = BALL_RIGID_COLLISION_SCENARIO_PLACEMENT_3D_SHALLOW_OVERLAP,
            .placement_axis = 1,
            .expected_query_kind = BALL_CONVEX_PENETRATION_3D_OVERLAP},
        .authored_before_region_index = 0,
        .authored_after_region_index = 1,
        .source_seam_anchor_m = {-0.675, 0.3, 0.35},
        .source_path_direction = {0.0, 0.0, -1.0},
        .source_support_normal = {0.0, 1.0, 0.0},
        .slider_half_extent_relative = .10,
        .initial_overlap_relative = .001,
        .pre_seam_distance_relative = .35,
        .post_seam_distance_relative = .35,
        .seam_band_relative = .06,
        .initial_tangential_speed_mps = 1.0,
        .controlled_tangential_drive = true,
        .gravity_mps2 = 9.81,
        .fixed_dt_s = 1.0 / 240.0,
        .maximum_ticks = 300,
        .post_seam_hold_ticks = 4,
        .slider_mass_kg = .4,
        .restitution = 0.0,
        .friction = .04,
        .maximum_penetration_relative = .025,
        .minimum_support_impulse_kg_mps = .001,
        .maximum_support_impulse_kg_mps = .2,
        .maximum_correction_relative = .025,
        .maximum_energy_gain_relative = .05,
        .minimum_post_seam_tangential_speed_mps = .25,
        .maximum_contact_gap_ticks = 0};
    snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
             "s4_v1_C1_%s_region00_region01_seam",
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                 ? "authored_reference" : "compiler_output");
    return ball_rigid_collision_scenario_s4_descriptor_validate_3d(output);
}

bool ball_rigid_collision_scenario_s4_z_up_descriptor_3d(
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS4Descriptor3D* output) {
    if (!ball_rigid_collision_scenario_s4_descriptor_3d(role, output))
        return false;
    output->base.schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_Z_UP_3D;
    output->base.scenario_version = 2;
    output->base.coordinate_system =
        BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D;
    output->base.placement_axis = 2;
    output->source_seam_anchor_m = (BallCollisionVec3){-.675, -.35, .3};
    output->source_path_direction = (BallCollisionVec3){0.0, 1.0, 0.0};
    output->source_support_normal = (BallCollisionVec3){0.0, 0.0, 1.0};
    snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
             "s4_z_up_v2_C1_%s_region00_region01_seam",
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                 ? "authored_reference" : "compiler_output");
    return ball_rigid_collision_scenario_s4_descriptor_validate_3d(output);
}

bool ball_rigid_collision_scenario_s4_descriptor_validate_3d(
    const BallRigidCollisionScenarioS4Descriptor3D* d) {
    BallCollisionVec3 path, normal;
    return d && ball_rigid_collision_scenario_descriptor_3d_validate(&d->base) &&
        d->base.kind == BALL_RIGID_COLLISION_SCENARIO_3D_S4_CHILD_SEAM_SLIDE &&
        d->base.fixture_id == BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET &&
        d->authored_before_region_index == 0 &&
        d->authored_after_region_index == 1 &&
        normalized(d->source_path_direction, &path) &&
        normalized(d->source_support_normal, &normal) &&
        fabs(ball_collision_geometry_vec3_dot(path, normal)) <= 1e-10 &&
        d->slider_half_extent_relative > 0.0 &&
        d->initial_overlap_relative >= 0.0 &&
        d->initial_overlap_relative < d->slider_half_extent_relative &&
        d->pre_seam_distance_relative > d->seam_band_relative &&
        d->post_seam_distance_relative > d->seam_band_relative &&
        d->seam_band_relative > 0.0 && d->initial_tangential_speed_mps > 0.0 &&
        d->controlled_tangential_drive &&
        d->gravity_mps2 > 0.0 && d->fixed_dt_s > 0.0 &&
        d->maximum_ticks > d->post_seam_hold_ticks && d->post_seam_hold_ticks > 0 &&
        d->slider_mass_kg > 0.0 && d->restitution >= 0.0 &&
        d->restitution <= 1.0 && d->friction >= 0.0 &&
        d->maximum_penetration_relative > d->initial_overlap_relative &&
        d->minimum_support_impulse_kg_mps > 0.0 &&
        d->maximum_support_impulse_kg_mps > d->minimum_support_impulse_kg_mps &&
        d->maximum_correction_relative > 0.0 &&
        d->maximum_energy_gain_relative >= 0.0 &&
        d->minimum_post_seam_tangential_speed_mps > 0.0;
}

static void sample_contact_children(
    const BallRigid3DCompoundWorldStepResult* step, S4Sample* sample) {
    sample->first_target_child = SIZE_MAX;
    for (size_t constraint_index = 0;
         constraint_index < step->constraints_solved; ++constraint_index) {
        const BallRigid3DCompoundWorldConstraintResult* constraint =
            &step->constraints[constraint_index];
        for (size_t contact_index = 0;
             contact_index < constraint->contacts.contact_count; ++contact_index) {
            const BallRigidCompoundContactPoint3D* contact =
                &constraint->contacts.contacts[contact_index];
            size_t child = SIZE_MAX;
            if (constraint->body_b_id == S4_TARGET_BODY_ID)
                child = contact->child_b;
            else if (constraint->body_a_id == S4_TARGET_BODY_ID)
                child = contact->child_a;
            if (child < 64) {
                sample->target_children_mask |= UINT64_C(1) << child;
                if (sample->first_target_child == SIZE_MAX)
                    sample->first_target_child = child;
            }
        }
    }
    sample->has_contact = sample->target_children_mask != 0;
}

static void copy_child_id(const BallCollisionRepresentationView3D* view,
                          size_t child, char output[64]) {
    if (child < view->compound->child_count &&
        view->compound->children[child].asset)
        snprintf(output, 64, "%s",
                 view->compound->children[child].asset->asset_id);
}

bool ball_rigid_collision_scenario_s4_run_3d(
    const BallRigidCollisionScenarioS4Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS4Result3D* output) {
    if (!descriptor || !set || !output) return false;
    BallRigidCollisionScenarioS4Result3D result = {0};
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
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_SEAM_TRANSITION;
    if (!ball_rigid_collision_scenario_s4_descriptor_validate_3d(descriptor) ||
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
    const double characteristic = set->fixture->thickness_m;
    result.evidence.characteristic_length_m = characteristic;
    const BallCollisionPrincipalFrame3D frame = set->source_principal_frame;
    BallCollisionVec3 path = transpose_mul(frame.principal_to_source,
                                           descriptor->source_path_direction);
    BallCollisionVec3 normal = transpose_mul(frame.principal_to_source,
                                             descriptor->source_support_normal);
    const BallCollisionVec3 source_relative = ball_collision_geometry_vec3_sub(
        descriptor->source_seam_anchor_m, frame.source_center_m);
    const BallCollisionVec3 seam = transpose_mul(frame.principal_to_source,
                                                 source_relative);
    if (!normalized(path, &path) || !normalized(normal, &normal)) return false;
    result.evidence.seam_anchor_principal_m = seam;
    result.evidence.path_direction_principal = path;
    result.evidence.support_normal_principal = normal;
    const double half = descriptor->slider_half_extent_relative * characteristic;
    const double support_extent = half;
    const double overlap = descriptor->initial_overlap_relative * characteristic;
    const BallCollisionVec3 initial_position = ball_collision_geometry_vec3_add(
        ball_collision_geometry_vec3_sub(
            seam, ball_collision_geometry_vec3_scale(
                path, descriptor->pre_seam_distance_relative * characteristic)),
        ball_collision_geometry_vec3_scale(normal, support_extent - overlap));
    const BallCollisionVec3 initial_velocity =
        ball_collision_geometry_vec3_scale(
            path, descriptor->initial_tangential_speed_mps);
    S4BoxAsset slider_asset = {0};
    if (!make_slider(half, &slider_asset)) return false;
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(
        descriptor->restitution, descriptor->friction);
    BallRigid3DCompoundBody slider, target;
    bool ok = ball_rigid3d_compound_body_init_dynamic(
        &slider, S4_SLIDER_BODY_ID, &slider_asset.compound,
        initial_position, initial_velocity, descriptor->slider_mass_kg,
        material) &&
        ball_rigid3d_compound_body_init_static(
            &target, S4_TARGET_BODY_ID, view->compound,
            ball_collision_vec3(0.0, 0.0, 0.0),
            ball_collision_quat3d_identity(), material);
    if (!ok) { free_slider(&slider_asset); return false; }
    BallCollisionMat3D source_to_principal;
    for (size_t row = 0; row < 3; ++row)
        for (size_t column = 0; column < 3; ++column)
            source_to_principal.m[row][column] =
                frame.principal_to_source.m[column][row];
    slider.body.orientation = matrix_quaternion(source_to_principal);
    const BallCollisionQuat3D controlled_orientation = slider.body.orientation;
    if (!ball_rigid3d_compound_body_validate(&slider)) {
        free_slider(&slider_asset);
        return false;
    }
    const double initial_progress = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(slider.body.position_m, seam), path);
    const double initial_height = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(slider.body.position_m, seam), normal);
    if (fabs(initial_progress + descriptor->pre_seam_distance_relative *
             characteristic) <= fmax(1e-10, characteristic * 1e-10) &&
        fabs(initial_height - (support_extent - overlap)) <=
            fmax(1e-10, characteristic * 1e-10))
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_INITIAL_STATE;
    BallRigid3DCompoundConstraintWorld* world = malloc(sizeof(*world));
    BallRigid3DCompoundWorldStepResult* step = malloc(sizeof(*step));
    if (!world || !step) {
        free(step); free(world); free_slider(&slider_asset); return false;
    }
    ball_rigid3d_compound_constraint_world_init(world);
    if (!ball_rigid3d_compound_constraint_world_add_body(world, &slider) ||
        !ball_rigid3d_compound_constraint_world_add_body(world, &target)) {
        free(step); free(world); free_slider(&slider_asset); return false;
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
    S4Sample initial = {.tick = 0, .position = slider.body.position_m,
        .velocity = slider.body.velocity_mps,
        .angular_velocity = slider.body.angular_velocity_radps,
        .kinetic_energy = kinetic_energy(&slider.body),
        .progress = initial_progress};
    S4Sample approach = initial, first = {0}, pre = {0}, at_seam = {0},
             post = {0}, complete = {0};
    approach.tick = 1;
    result.evidence.initial_mechanical_energy_j = mechanical_energy(
        &slider.body, normal, descriptor->gravity_mps2);
    result.evidence.maximum_mechanical_energy_j =
        result.evidence.initial_mechanical_energy_j;
    bool contacted = false, have_pre = false, crossed = false,
         have_seam = false, have_post = false, completed = false;
    uint32_t post_hold = 0;
    double last_progress = initial_progress;
    const double seam_band = descriptor->seam_band_relative * characteristic;
    const double post_distance = descriptor->post_seam_distance_relative * characteristic;
    const BallCollisionVec3 gravity = ball_collision_geometry_vec3_scale(
        normal, -descriptor->gravity_mps2);
    BallRigidCollisionVisualRecorder3D* recorder =
        ball_rigid_collision_visual_recorder_3d_active();
    if (recorder) {
        recorder->primary_kind = BALL_RIGID_COLLISION_VISUAL_BODY_3D_BOX;
        recorder->primary_motion = BALL_RIGID_COLLISION_VISUAL_MOTION_3D_DYNAMIC;
        recorder->primary_half_extent_m = ball_collision_vec3(half, half, half);
        recorder->secondary_kind = BALL_RIGID_COLLISION_VISUAL_BODY_3D_COMPOUND;
        recorder->secondary_motion = BALL_RIGID_COLLISION_VISUAL_MOTION_3D_STATIC;
        (void)ball_rigid_collision_visual_recorder_3d_capture(
            recorder, 0, &slider, &target,
            BALL_CONVEX_PENETRATION_3D_SEPARATED, 0.0, 0.0, 0.0, 0,
            SIZE_MAX, BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_BEFORE_REGION);
    }
    for (uint32_t tick = 1; tick <= descriptor->maximum_ticks; ++tick) {
        slider.body.velocity_mps = ball_collision_geometry_vec3_add(
            slider.body.velocity_mps,
            ball_collision_geometry_vec3_scale(gravity, descriptor->fixed_dt_s));
        slider.body.position_m = ball_collision_geometry_vec3_add(
            slider.body.position_m,
            ball_collision_geometry_vec3_scale(slider.body.velocity_mps,
                                               descriptor->fixed_dt_s));
        if (!ball_rigid_body_integrate_orientation_3d(
                &slider.body, descriptor->fixed_dt_s) ||
            !ball_rigid3d_compound_constraint_world_step(
                world, tick, &config, step)) {
            free(step); free(world); free_slider(&slider_asset); return false;
        }
        const double normal_speed = ball_collision_geometry_vec3_dot(
            slider.body.velocity_mps, normal);
        slider.body.velocity_mps = ball_collision_geometry_vec3_add(
            ball_collision_geometry_vec3_scale(
                path, descriptor->initial_tangential_speed_mps),
            ball_collision_geometry_vec3_scale(normal, normal_speed));
        slider.body.angular_velocity_radps = ball_collision_vec3(0.0, 0.0, 0.0);
        slider.body.orientation = controlled_orientation;
        S4Sample sample = {.tick = tick, .position = slider.body.position_m,
            .velocity = slider.body.velocity_mps,
            .angular_velocity = slider.body.angular_velocity_radps,
            .penetration = step->maximum_penetration_m,
            .impulse = step->solved_impulse_kg_mps,
            .correction = step->maximum_split_correction_m,
            .kinetic_energy = kinetic_energy(&slider.body),
            .progress = ball_collision_geometry_vec3_dot(
                ball_collision_geometry_vec3_sub(slider.body.position_m, seam), path)};
        sample_contact_children(step, &sample);
        for (size_t constraint_index = 0;
             constraint_index < step->constraints_solved; ++constraint_index)
            sample.correction = fmax(sample.correction,
                step->constraints[constraint_index].solver.position_correction_m);
        if (recorder) {
            const BallRigidCollisionVisualSemanticPhase3D phase =
                sample.progress < -seam_band
                    ? BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_BEFORE_REGION
                    : sample.progress > seam_band
                        ? BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_AFTER_REGION
                        : BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_SEAM_REGION;
            (void)ball_rigid_collision_visual_recorder_3d_capture(
                recorder, tick, &slider, &target,
                sample.has_contact ? BALL_CONVEX_PENETRATION_3D_OVERLAP
                                   : BALL_CONVEX_PENETRATION_3D_SEPARATED,
                sample.penetration, sample.impulse, sample.correction,
                sample.target_children_mask, sample.first_target_child, phase);
        }
        if (tick == 1) approach = sample;
        result.evidence.maximum_penetration_m = fmax(
            result.evidence.maximum_penetration_m, sample.penetration);
        result.evidence.maximum_normal_impulse_kg_mps = fmax(
            result.evidence.maximum_normal_impulse_kg_mps, sample.impulse);
        result.evidence.maximum_position_correction_m = fmax(
            result.evidence.maximum_position_correction_m, sample.correction);
        result.evidence.maximum_mechanical_energy_j = fmax(
            result.evidence.maximum_mechanical_energy_j,
            mechanical_energy(&slider.body, normal, descriptor->gravity_mps2));
        result.evidence.contacted_target_children_mask |=
            sample.target_children_mask;
        if (!contacted && sample.has_contact) {
            contacted = true; first = sample;
            result.evidence.first_contact_tick = tick;
        }
        if (contacted && !have_post && !sample.has_contact)
            ++result.evidence.contact_gap_ticks;
        if (!have_pre && sample.has_contact && sample.progress <= -seam_band) {
            have_pre = true; pre = sample;
            result.evidence.pre_seam_contact_tick = tick;
        }
        if (!crossed && last_progress < 0.0 && sample.progress >= 0.0) {
            crossed = true;
            ++result.evidence.geometric_seam_crossings;
            result.evidence.seam_crossing_tick = tick;
        }
        if (crossed && !have_seam && sample.has_contact &&
            fabs(sample.progress) <= seam_band) {
            have_seam = true; at_seam = sample;
        }
        if (!have_post && sample.has_contact && sample.progress >= post_distance) {
            have_post = true; post = sample;
            result.evidence.post_seam_contact_tick = tick;
        }
        if (have_post && sample.has_contact) {
            if (++post_hold >= descriptor->post_seam_hold_ticks) {
                complete = sample;
                result.evidence.completion_tick = tick;
                completed = true;
                break;
            }
        } else if (have_post) {
            post_hold = 0;
        }
        last_progress = sample.progress;
    }
    free(step);
    free(world);
    if (have_pre) copy_child_id(view, pre.first_target_child,
                                result.evidence.pre_seam_contact_id);
    if (have_seam) copy_child_id(view, at_seam.first_target_child,
                                 result.evidence.seam_contact_id);
    if (have_post) copy_child_id(view, post.first_target_child,
                                 result.evidence.post_seam_contact_id);
    result.evidence.final_tangential_speed_mps =
        ball_collision_geometry_vec3_dot(slider.body.velocity_mps, path);
    result.evidence.final_progress_m = complete.progress;
    ball_rigid_collision_scenario_trace_3d_init(&result.trace);
    ok = append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED,
            &initial, NULL) &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_APPROACH_STARTED,
            &approach, NULL) && contacted &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_BEGIN,
            &first, result.evidence.pre_seam_contact_id) && have_pre &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_PERSIST,
            &pre, result.evidence.pre_seam_contact_id) && have_seam &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_PERSIST,
            &at_seam, result.evidence.seam_contact_id) && have_post &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_PERSIST,
            &post, result.evidence.post_seam_contact_id) && completed &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_POSTCONDITION_COMPLETE,
            &complete, result.evidence.post_seam_contact_id) &&
         ball_rigid_collision_scenario_trace_3d_validate(&result.trace);
    if (ok && result.trace.event_count == 7)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_EXPECTED_TRACE;
    if (result.evidence.maximum_penetration_m <=
        descriptor->maximum_penetration_relative * characteristic)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DEPTH_BOUNDS;
    if (result.evidence.maximum_position_correction_m <=
        descriptor->maximum_correction_relative * characteristic)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_CORRECTION_BOUNDS;
    if (result.evidence.maximum_normal_impulse_kg_mps >=
            descriptor->minimum_support_impulse_kg_mps &&
        result.evidence.maximum_normal_impulse_kg_mps <=
            descriptor->maximum_support_impulse_kg_mps)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_IMPULSE_BOUNDS;
    if (result.evidence.maximum_mechanical_energy_j <=
        result.evidence.initial_mechanical_energy_j *
            (1.0 + descriptor->maximum_energy_gain_relative))
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_ENERGY_BOUNDS;
    const uint64_t before_bit = UINT64_C(1) <<
        descriptor->authored_before_region_index;
    const uint64_t after_bit = UINT64_C(1) <<
        descriptor->authored_after_region_index;
    const bool role_region_evidence =
        descriptor->base.representation_role ==
            BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT ||
        ((pre.target_children_mask & before_bit) != 0 &&
         (post.target_children_mask & after_bit) != 0 &&
         strstr(result.evidence.pre_seam_contact_id, "reference_region_00") &&
         strstr(result.evidence.post_seam_contact_id, "reference_region_01"));
    if (completed && result.evidence.geometric_seam_crossings == 1 &&
        result.evidence.contact_gap_ticks <= descriptor->maximum_contact_gap_ticks &&
        role_region_evidence)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_SEAM_TRANSITION;
    if (completed && result.evidence.final_progress_m >= post_distance &&
        result.evidence.final_tangential_speed_mps >=
            descriptor->minimum_post_seam_tangential_speed_mps)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_POSTCONDITION;
    ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
    free_slider(&slider_asset);
    *output = result;
    return true;
}
