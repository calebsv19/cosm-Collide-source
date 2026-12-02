#include "physics/rigid3d/rigid_collision_scenario_s5_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_manifest_guard_3d.h"
#include "physics/rigid3d/rigid_collision_scenario_visual_recorder_3d.h"
#include "physics/rigid3d/rigid_compound_body_3d.h"

enum { S5_PROBE_BODY_ID = 3950, S5_TARGET_BODY_ID = 3951 };

typedef struct S5BoxAsset {
    BallCollisionConvexAsset3D convex;
    BallCollisionCompoundAsset3D compound;
} S5BoxAsset;

typedef struct S5Sample {
    uint64_t tick;
    BallCollisionVec3 position;
    BallCollisionVec3 velocity;
    BallConvexPenetrationKind3D kind;
    double penetration;
    double progress;
    uint64_t target_children_mask;
    size_t deepest_target_child;
} S5Sample;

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

static bool make_probe(double half, S5BoxAsset* output) {
    const BallCollisionVec3 points[8] = {
        {-half,-half,-half}, {half,-half,-half},
        {half,half,-half}, {-half,half,-half},
        {-half,-half,half}, {half,-half,half},
        {half,half,half}, {-half,half,half}};
    BallCollisionConvexHullBuild3DFailure hull_failure;
    if (!output || !ball_collision_convex_hull_build_3d_from_points(
            "s5_probe_box", points, 8, &output->convex, &hull_failure))
        return false;
    const BallCollisionCompoundChild3D child = {
        .child_id = "s5_probe_box",
        .asset = &output->convex,
        .local_orientation = {1.0, 0.0, 0.0, 0.0}};
    BallCollisionCompoundAsset3DFailure compound_failure;
    if (!ball_collision_compound_asset_3d_build(
            "s5_probe", &child, 1, true, &output->compound,
            &compound_failure)) {
        ball_collision_convex_asset_3d_free(&output->convex);
        return false;
    }
    return true;
}

static void free_probe(S5BoxAsset* asset) {
    ball_collision_compound_asset_3d_free(&asset->compound);
    ball_collision_convex_asset_3d_free(&asset->convex);
}

static bool sample_query(const BallRigid3DCompoundBody* probe,
                         const BallRigid3DCompoundBody* target,
                         uint64_t tick,
                         BallCollisionVec3 velocity,
                         BallCollisionVec3 origin,
                         BallCollisionVec3 path,
                         S5Sample* output) {
    if (!probe || !target || !output) return false;
    S5Sample sample = {.tick = tick,
        .position = probe->body.position_m,
        .velocity = velocity,
        .kind = BALL_CONVEX_PENETRATION_3D_SEPARATED,
        .progress = ball_collision_geometry_vec3_dot(
            ball_collision_geometry_vec3_sub(probe->body.position_m, origin),
            path),
        .deepest_target_child = SIZE_MAX};
    BallGjkShape3D probe_shape;
    if (!ball_rigid3d_compound_body_child_shape(probe, 0, &probe_shape))
        return false;
    for (size_t child = 0; child < target->compound->child_count; ++child) {
        BallGjkShape3D target_shape;
        BallConvexPenetrationResult3D penetration;
        if (!ball_rigid3d_compound_body_child_shape(target, child,
                                                    &target_shape) ||
            !ball_convex_penetration_3d(&probe_shape, &target_shape, 0,
                                        &penetration) ||
            penetration.kind == BALL_CONVEX_PENETRATION_3D_INVALID ||
            penetration.kind == BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT)
            return false;
        if (penetration.kind == BALL_CONVEX_PENETRATION_3D_OVERLAP) {
            if (child < 64) sample.target_children_mask |= UINT64_C(1) << child;
            if (sample.kind != BALL_CONVEX_PENETRATION_3D_OVERLAP ||
                penetration.penetration_depth_m > sample.penetration) {
                sample.penetration = penetration.penetration_depth_m;
                sample.deepest_target_child = child;
            }
            sample.kind = BALL_CONVEX_PENETRATION_3D_OVERLAP;
        } else if (penetration.kind == BALL_CONVEX_PENETRATION_3D_TOUCHING &&
                   sample.kind == BALL_CONVEX_PENETRATION_3D_SEPARATED) {
            sample.kind = BALL_CONVEX_PENETRATION_3D_TOUCHING;
            sample.deepest_target_child = child;
        }
    }
    *output = sample;
    return true;
}

static void copy_contact_id(const BallCollisionRepresentationView3D* view,
                            size_t child,
                            char output[64]) {
    if (view && view->compound && child < view->compound->child_count &&
        view->compound->children[child].asset)
        snprintf(output, 64, "%s",
                 view->compound->children[child].asset->asset_id);
}

static bool append_event(BallRigidCollisionScenarioTrace3D* trace,
                         BallRigidCollisionScenarioEventKind3D kind,
                         const S5Sample* sample,
                         const char* contact_id) {
    BallRigidCollisionScenarioEvent3D event = {
        .tick = sample->tick,
        .kind = kind,
        .query_kind = sample->kind,
        .penetration_depth_m = sample->penetration,
        .body_position_m = sample->position,
        .body_velocity_mps = sample->velocity};
    if (contact_id && contact_id[0]) {
        snprintf(event.child_a_id, sizeof(event.child_a_id), "s5_probe_box");
        snprintf(event.child_b_id, sizeof(event.child_b_id), "%s", contact_id);
    }
    return ball_rigid_collision_scenario_trace_3d_append(trace, &event);
}

bool ball_rigid_collision_scenario_s5_descriptor_3d(
    BallRigidCollisionScenarioS5Variant3D variant,
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS5Descriptor3D* output) {
    const bool normal_role =
        role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE ||
        role == BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT;
    if (!output || variant < BALL_RIGID_COLLISION_SCENARIO_S5_3D_ZERO_CONTACT_PASSAGE ||
        variant > BALL_RIGID_COLLISION_SCENARIO_S5_3D_C4_CRESCENT_FACET_HIT ||
        ((variant == BALL_RIGID_COLLISION_SCENARIO_S5_3D_SINGLE_HULL_BLOCKED_CONTROL) !=
         (role == BALL_COLLISION_REPRESENTATION_ROLE_3D_SINGLE_HULL_CONTROL)) ||
        (variant != BALL_RIGID_COLLISION_SCENARIO_S5_3D_SINGLE_HULL_BLOCKED_CONTROL &&
         !normal_role))
        return false;
    const bool c4 = variant == BALL_RIGID_COLLISION_SCENARIO_S5_3D_C4_CRESCENT_OPENING_PASSAGE ||
                    variant == BALL_RIGID_COLLISION_SCENARIO_S5_3D_C4_CRESCENT_FACET_HIT;
    const bool c4_facet_hit = variant ==
        BALL_RIGID_COLLISION_SCENARIO_S5_3D_C4_CRESCENT_FACET_HIT;
    const bool zero_passage = variant == BALL_RIGID_COLLISION_SCENARIO_S5_3D_ZERO_CONTACT_PASSAGE ||
                              variant == BALL_RIGID_COLLISION_SCENARIO_S5_3D_C4_CRESCENT_OPENING_PASSAGE;
    *output = (BallRigidCollisionScenarioS5Descriptor3D){
        .base = {
            .schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_3D,
            .scenario_version = 1,
            .kind = BALL_RIGID_COLLISION_SCENARIO_3D_S5_CAVITY_PASSAGE,
            .fixture_id = c4 ? BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT : BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C2_U_CHANNEL,
            .representation_role = role,
            .required_representation_capabilities =
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY |
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_SEMANTIC_REGIONS |
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_CAVITY_PROBES |
                BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND,
            .placement = BALL_RIGID_COLLISION_SCENARIO_PLACEMENT_3D_SEPARATED,
            .placement_axis = 1,
            .expected_query_kind =
                zero_passage
                    ? BALL_CONVEX_PENETRATION_3D_SEPARATED
                    : BALL_CONVEX_PENETRATION_3D_OVERLAP},
        .variant = variant,
        .authored_wall_region_index = c4 ? 4 : 2,
        .source_cavity_center_m = c4 ? (BallCollisionVec3){0.0, 0.0, 0.0} : (BallCollisionVec3){0.0, 0.0, -0.4},
        .source_path_direction = {0.0, 1.0, 0.0},
        .source_wall_offset_m = c4 ? (BallCollisionVec3){1.0, 0.0, 0.0} : (BallCollisionVec3){0.9, 0.0, 0.0},
        .probe_half_extent_relative = c4 ? .08 : .12,
        .path_half_distance_relative = c4_facet_hit ? 1.40 : .80,
        .step_distance_relative = .025,
        .fixed_dt_s = 1.0 / 240.0,
        .expected_ticks = c4_facet_hit ? 112 : 64,
        .minimum_wall_depth_relative = .05,
        .maximum_wall_depth_relative =
            variant == BALL_RIGID_COLLISION_SCENARIO_S5_3D_SINGLE_HULL_BLOCKED_CONTROL
                ? .80 : c4 ? .45 : .30,
        .maximum_contact_intervals = 1};
    const char* role_name = role ==
        BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
            ? "authored_reference" : role ==
              BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT
                ? "compiler_output" : "single_hull_control";
    const char* variant_name = variant ==
        BALL_RIGID_COLLISION_SCENARIO_S5_3D_ZERO_CONTACT_PASSAGE
            ? "zero_contact_passage" : variant ==
              BALL_RIGID_COLLISION_SCENARIO_S5_3D_CONTROLLED_WALL_HIT
                ? "controlled_wall_hit" : "blocked_negative_control";
    if (variant == BALL_RIGID_COLLISION_SCENARIO_S5_3D_C4_CRESCENT_OPENING_PASSAGE)
        variant_name = "c4_crescent_opening_passage";
    else if (variant == BALL_RIGID_COLLISION_SCENARIO_S5_3D_C4_CRESCENT_FACET_HIT)
        variant_name = "c4_crescent_facet04_hit";
    snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
             "s5_v1_%s_%s_%s",
             c4 ? "C4" : "C2", role_name, variant_name);
    return ball_rigid_collision_scenario_s5_descriptor_validate_3d(output);
}

bool ball_rigid_collision_scenario_s5_z_up_descriptor_3d(
    BallRigidCollisionScenarioS5Variant3D variant,
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioS5Descriptor3D* output) {
    if (!ball_rigid_collision_scenario_s5_descriptor_3d(variant, role, output))
        return false;
    output->base.schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_Z_UP_3D;
    output->base.scenario_version = 2;
    output->base.coordinate_system =
        BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D;
    output->base.placement_axis = 2;
    output->source_cavity_center_m = (BallCollisionVec3){
        output->source_cavity_center_m.x,
        -output->source_cavity_center_m.z,
        output->source_cavity_center_m.y};
    output->source_path_direction = (BallCollisionVec3){
        output->source_path_direction.x,
        -output->source_path_direction.z,
        output->source_path_direction.y};
    output->source_wall_offset_m = (BallCollisionVec3){
        output->source_wall_offset_m.x,
        -output->source_wall_offset_m.z,
        output->source_wall_offset_m.y};
    const char* role_name = role ==
        BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
            ? "authored_reference" : role ==
              BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT
                ? "compiler_output" : "single_hull_control";
    snprintf(output->base.scenario_id, sizeof(output->base.scenario_id),
             "s5_z_up_v2_%s_%s_variant%d",
             output->base.fixture_id ==
                     BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT
                 ? "C4" : "C2", role_name, (int)variant);
    return ball_rigid_collision_scenario_s5_descriptor_validate_3d(output);
}

bool ball_rigid_collision_scenario_s5_descriptor_validate_3d(
    const BallRigidCollisionScenarioS5Descriptor3D* d) {
    BallCollisionVec3 path;
    if (!d || !ball_rigid_collision_scenario_descriptor_3d_validate(&d->base) ||
        d->base.kind != BALL_RIGID_COLLISION_SCENARIO_3D_S5_CAVITY_PASSAGE ||
        (d->base.fixture_id != BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C2_U_CHANNEL &&
         d->base.fixture_id != BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT) ||
        d->variant < BALL_RIGID_COLLISION_SCENARIO_S5_3D_ZERO_CONTACT_PASSAGE ||
        d->variant > BALL_RIGID_COLLISION_SCENARIO_S5_3D_C4_CRESCENT_FACET_HIT ||
        !normalized(d->source_path_direction, &path) ||
        d->authored_wall_region_index != (d->base.fixture_id == BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT ? 4 : 2) ||
        !(d->probe_half_extent_relative > 0.0) ||
        !(d->path_half_distance_relative > d->probe_half_extent_relative) ||
        !(d->step_distance_relative > 0.0) || !(d->fixed_dt_s > 0.0) ||
        d->expected_ticks == 0 ||
        fabs(2.0 * d->path_half_distance_relative /
             d->step_distance_relative - (double)d->expected_ticks) > 1e-9 ||
        !(d->minimum_wall_depth_relative > 0.0) ||
        !(d->maximum_wall_depth_relative > d->minimum_wall_depth_relative) ||
        d->maximum_contact_intervals != 1)
        return false;
    const bool control = d->base.representation_role ==
        BALL_COLLISION_REPRESENTATION_ROLE_3D_SINGLE_HULL_CONTROL;
    return control == (d->variant ==
        BALL_RIGID_COLLISION_SCENARIO_S5_3D_SINGLE_HULL_BLOCKED_CONTROL);
}

bool ball_rigid_collision_scenario_s5_run_3d(
    const BallRigidCollisionScenarioS5Descriptor3D* descriptor,
    const BallCollisionRepresentationSet3D* set,
    BallRigidCollisionScenarioS5Result3D* output) {
    if (!descriptor || !set || !output) return false;
    BallRigidCollisionScenarioS5Result3D result = {0};
    result.descriptor = *descriptor;
    result.acceptance.required_checks =
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_MANIFEST |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DESCRIPTOR |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_INITIAL_STATE |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_EXPECTED_TRACE |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DEPTH_BOUNDS |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_POSTCONDITION |
        BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_CAVITY_PASSAGE;
    if (!ball_rigid_collision_scenario_s5_descriptor_validate_3d(descriptor) ||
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
        descriptor->base.representation_role >= 0 &&
        descriptor->base.representation_role < 3
            ? &set->views[descriptor->base.representation_role] : NULL;
    if (!view || !view->compound) return false;
    const BallCollisionPrincipalFrame3D frame = set->source_principal_frame;
    BallCollisionVec3 path = transpose_mul(frame.principal_to_source,
                                           descriptor->source_path_direction);
    if (!normalized(path, &path)) return false;
    const BallCollisionVec3 center = transpose_mul(
        frame.principal_to_source,
        ball_collision_geometry_vec3_sub(descriptor->source_cavity_center_m,
                                         frame.source_center_m));
    const BallCollisionVec3 offset = transpose_mul(
        frame.principal_to_source, descriptor->source_wall_offset_m);
    result.evidence.cavity_center_principal_m = center;
    result.evidence.path_direction_principal = path;
    result.evidence.offset_principal_m = offset;
    const double characteristic = set->fixture->thickness_m;
    result.evidence.characteristic_length_m = characteristic;
    const double half = descriptor->probe_half_extent_relative * characteristic;
    const double path_half = descriptor->path_half_distance_relative * characteristic;
    const double step_distance = descriptor->step_distance_relative * characteristic;
    const bool zero_passage = descriptor->variant ==
        BALL_RIGID_COLLISION_SCENARIO_S5_3D_ZERO_CONTACT_PASSAGE ||
        descriptor->variant == BALL_RIGID_COLLISION_SCENARIO_S5_3D_C4_CRESCENT_OPENING_PASSAGE;
    const bool offset_path = !zero_passage;
    const BallCollisionVec3 origin = offset_path
        ? ball_collision_geometry_vec3_add(center, offset) : center;
    const BallCollisionVec3 start = ball_collision_geometry_vec3_sub(
        origin, ball_collision_geometry_vec3_scale(path, path_half));
    const BallCollisionVec3 velocity = ball_collision_geometry_vec3_scale(
        path, step_distance / descriptor->fixed_dt_s);
    S5BoxAsset probe_asset = {0};
    if (!make_probe(half, &probe_asset)) return false;
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(0.0, 0.0);
    BallRigid3DCompoundBody probe, target;
    bool ok = ball_rigid3d_compound_body_init_static(
        &probe, S5_PROBE_BODY_ID, &probe_asset.compound, start,
        ball_collision_quat3d_identity(), material) &&
        ball_rigid3d_compound_body_init_static(
            &target, S5_TARGET_BODY_ID, view->compound,
            ball_collision_vec3(0.0, 0.0, 0.0),
            ball_collision_quat3d_identity(), material);
    if (!ok) { free_probe(&probe_asset); return false; }
    BallCollisionMat3D source_to_principal;
    for (size_t row = 0; row < 3; ++row)
        for (size_t column = 0; column < 3; ++column)
            source_to_principal.m[row][column] =
                frame.principal_to_source.m[column][row];
    probe.body.orientation = matrix_quaternion(source_to_principal);
    if (!ball_rigid3d_compound_body_validate(&probe)) {
        free_probe(&probe_asset);
        return false;
    }
    S5Sample initial, approach, center_sample = {0}, first = {0}, persist = {0},
             maximum = {0}, end = {0}, complete = {0};
    BallRigidCollisionVisualRecorder3D* recorder =
        ball_rigid_collision_visual_recorder_3d_active();
    if (recorder) {
        recorder->primary_kind = BALL_RIGID_COLLISION_VISUAL_BODY_3D_BOX;
        recorder->primary_motion = BALL_RIGID_COLLISION_VISUAL_MOTION_3D_SCRIPTED;
        recorder->primary_half_extent_m = ball_collision_vec3(half, half, half);
        recorder->primary_scripted_velocity_mps = velocity;
        recorder->secondary_kind = BALL_RIGID_COLLISION_VISUAL_BODY_3D_COMPOUND;
        recorder->secondary_motion = BALL_RIGID_COLLISION_VISUAL_MOTION_3D_STATIC;
        recorder->query_only = true;
    }
    bool have_first = false, have_end = false, in_contact = false;
    for (uint32_t tick = 0; tick <= descriptor->expected_ticks; ++tick) {
        probe.body.position_m = ball_collision_geometry_vec3_add(
            start, ball_collision_geometry_vec3_scale(path,
                                                      step_distance * tick));
        S5Sample sample;
        if (!sample_query(&probe, &target, tick, velocity, origin, path,
                          &sample)) {
            free_probe(&probe_asset);
            return false;
        }
        ++result.evidence.query_ticks;
        if (tick == 0) initial = sample;
        if (tick == 1) approach = sample;
        if (tick == descriptor->expected_ticks / 2) center_sample = sample;
        if (tick == descriptor->expected_ticks) complete = sample;
        const bool overlaps = sample.kind == BALL_CONVEX_PENETRATION_3D_OVERLAP;
        if (recorder)
            (void)ball_rigid_collision_visual_recorder_3d_capture(
                recorder, tick, &probe, &target, sample.kind,
                sample.penetration, 0.0, 0.0, sample.target_children_mask,
                sample.deepest_target_child,
                overlaps && descriptor->base.fixture_id ==
                    BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT
                    ? BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_C4_FACET_04
                    : overlaps ? BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_WALL_CONTACT
                         : BALL_RIGID_COLLISION_VISUAL_SEMANTIC_3D_CAVITY_CLEAR);
        if (overlaps) {
            ++result.evidence.contact_ticks;
            result.evidence.contacted_target_children_mask |=
                sample.target_children_mask;
            if (!in_contact) {
                in_contact = true;
                ++result.evidence.contact_intervals;
                if (!have_first) {
                    have_first = true;
                    first = sample;
                    persist = sample;
                    result.evidence.first_contact_tick = tick;
                }
            }
            if (sample.penetration > result.evidence.maximum_penetration_m) {
                result.evidence.maximum_penetration_m = sample.penetration;
                result.evidence.maximum_compression_tick = tick;
                maximum = sample;
                copy_contact_id(view, sample.deepest_target_child,
                                result.evidence.maximum_contact_id);
            }
            result.evidence.last_contact_tick = tick;
        } else if (in_contact) {
            in_contact = false;
            if (!have_end) {
                have_end = true;
                end = sample;
                result.evidence.contact_end_tick = tick;
            }
        }
    }
    result.evidence.completion_tick = complete.tick;
    result.evidence.final_progress_m = complete.progress;
    const double start_progress = initial.progress;
    const double tolerance = fmax(1e-10, characteristic * 1e-9);
    if (initial.kind == BALL_CONVEX_PENETRATION_3D_SEPARATED &&
        fabs(start_progress + path_half) <= tolerance)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_INITIAL_STATE;
    ball_rigid_collision_scenario_trace_3d_init(&result.trace);
    ok = append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_INITIAL_STATE_VALIDATED,
            &initial, NULL) &&
         append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_APPROACH_STARTED,
            &approach, NULL);
    if (zero_passage) {
        ok = ok && append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_QUERY_CLASSIFIED,
            &center_sample, NULL) &&
            append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_POSTCONDITION_COMPLETE,
            &complete, NULL);
    } else {
        ok = ok && have_first && append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_BEGIN,
            &first, result.evidence.maximum_contact_id) &&
            append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_PERSIST,
            &persist, result.evidence.maximum_contact_id) &&
            append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_MAXIMUM_COMPRESSION,
            &maximum, result.evidence.maximum_contact_id) && have_end &&
            append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_CONTACT_END,
            &end, result.evidence.maximum_contact_id) &&
            append_event(&result.trace,
            BALL_RIGID_COLLISION_SCENARIO_EVENT_3D_POSTCONDITION_COMPLETE,
            &complete, NULL);
    }
    ok = ok && ball_rigid_collision_scenario_trace_3d_validate(&result.trace);
    const size_t expected_events = zero_passage ? 4 : 7;
    if (ok && result.trace.event_count == expected_events)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_EXPECTED_TRACE;
    const double relative_depth = result.evidence.maximum_penetration_m /
        characteristic;
    if ((zero_passage && result.evidence.maximum_penetration_m == 0.0) ||
        (!zero_passage &&
         relative_depth >= descriptor->minimum_wall_depth_relative &&
         relative_depth <= descriptor->maximum_wall_depth_relative))
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_DEPTH_BOUNDS;
    bool identity_ok = true;
    if (!zero_passage && descriptor->variant !=
        BALL_RIGID_COLLISION_SCENARIO_S5_3D_SINGLE_HULL_BLOCKED_CONTROL) {
        if (descriptor->base.representation_role ==
            BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE) {
            const uint64_t wall_bit = UINT64_C(1) <<
                descriptor->authored_wall_region_index;
            identity_ok =
                (result.evidence.contacted_target_children_mask & wall_bit) != 0 &&
                strstr(result.evidence.maximum_contact_id,
                       descriptor->base.fixture_id == BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT
                           ? "reference_region_04" : "reference_region_02") != NULL;
        } else {
            identity_ok = strstr(result.evidence.maximum_contact_id,
                                 "compiler_child_") != NULL;
        }
    } else if (descriptor->variant ==
               BALL_RIGID_COLLISION_SCENARIO_S5_3D_SINGLE_HULL_BLOCKED_CONTROL) {
        identity_ok = strstr(result.evidence.maximum_contact_id,
                             "single_hull_control") != NULL;
    }
    const bool cavity_oracle = zero_passage
        ? result.evidence.contact_ticks == 0 &&
          result.evidence.contact_intervals == 0 &&
          center_sample.kind == BALL_CONVEX_PENETRATION_3D_SEPARATED
        : result.evidence.contact_ticks > 0 &&
          result.evidence.contact_intervals <=
              descriptor->maximum_contact_intervals &&
          result.evidence.contact_intervals == 1 && have_first && have_end &&
          identity_ok;
    if (cavity_oracle)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_CAVITY_PASSAGE;
    if (complete.kind == BALL_CONVEX_PENETRATION_3D_SEPARATED &&
        fabs(result.evidence.final_progress_m - path_half) <= tolerance)
        result.acceptance.passed_checks |=
            BALL_RIGID_COLLISION_SCENARIO_CHECK_3D_POSTCONDITION;
    ball_rigid_collision_scenario_acceptance_3d_finalize(&result.acceptance);
    free_probe(&probe_asset);
    *output = result;
    return true;
}
