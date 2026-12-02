#include "physics/rigid3d/rigid_imported_compound_pair_lab_3d.h"
#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include "physics/rigid3d/rigid_coordinate_frame_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
    WRENCH_A = 0,
    WRENCH_B = 1,
    FLOOR_BODY = 2,
    CEILING_BODY = 3,
    X_WALL_NEGATIVE = 4,
    X_WALL_POSITIVE = 5,
    Z_WALL_NEGATIVE = 6,
    Z_WALL_POSITIVE = 7,
    SLEEP_CANDIDATE_FRAMES = 90,
    STABILITY_CHALLENGE_FRAMES = 360,
    PHYSICS_SUBSTEPS = 2
};

typedef struct PairProfile {
    const char* name;
    const char* title;
    BallRigid3DImportedCompoundPairExperiment experiment;
    bool gravity;
} PairProfile;

static const PairProfile PROFILES[] = {
    {"stl_twin_wrench_centered_control_v1", "Twin Wrench Centered Control",
     BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_CENTERED, false},
    {"stl_twin_wrench_oblique_control_v1", "Twin Wrench Oblique Control",
     BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_OBLIQUE, false},
    {"stl_single_wrench_floor_drop_v1", "Single Wrench Floor Drop",
     BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_SINGLE_FLOOR_DROP, true},
    {"stl_twin_wrench_collision_v1", "Twin Wrench Collision",
     BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_TWIN_SETTLEMENT, true},
    {"stl_twin_wrench_room_stress_v1", "Twin Wrench Room Contact Stress",
     BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_ROOM_STRESS, true},
};

static const PairProfile* find_profile(const char* name) {
    if (name == NULL) return NULL;
    for (size_t i = 0; i < sizeof(PROFILES) / sizeof(PROFILES[0]); ++i)
        if (strcmp(PROFILES[i].name, name) == 0) return &PROFILES[i];
    return NULL;
}

static const PairProfile* resolve_profile(
    const char* name, bool* out_native_z_up) {
    if (out_native_z_up == NULL) return NULL;
    *out_native_z_up = false;
    const PairProfile* direct = find_profile(name);
    if (direct != NULL) return direct;
    if (name == NULL) return NULL;
    for (size_t i = 0; i < sizeof(PROFILES) / sizeof(PROFILES[0]); ++i) {
        char alias[96];
        const size_t length = strlen(PROFILES[i].name);
        if (length < 3u || strcmp(PROFILES[i].name + length - 3u, "_v1") != 0)
            continue;
        snprintf(alias, sizeof(alias), "%.*s_z_up_v2",
            (int)(length - 3u), PROFILES[i].name);
        if (strcmp(alias, name) == 0) {
            *out_native_z_up = true;
            return &PROFILES[i];
        }
    }
    return NULL;
}

bool ball_rigid3d_imported_compound_pair_lab_profile(const char* name) {
    bool native_z_up = false;
    return resolve_profile(name, &native_z_up) != NULL;
}

static BallCollisionVec3 support_up(
    const BallRigid3DImportedCompoundPairLabState* state) {
    return state->native_z_up ? ball_collision_vec3(0.0, 0.0, 1.0)
                              : ball_collision_vec3(0.0, 1.0, 0.0);
}

static BallCollisionQuat3D quat_multiply(
    BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static BallCollisionQuat3D axis_angle(BallCollisionVec3 axis, double angle) {
    BallCollisionVec3 normal;
    if (!ball_collision_geometry_vec3_normalize(axis, &normal))
        return ball_collision_quat3d_identity();
    const double half = 0.5 * angle;
    const double scale = sin(half);
    return (BallCollisionQuat3D){cos(half), normal.x*scale,
        normal.y*scale, normal.z*scale};
}

static BallCollisionVec3 quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = {q.x,q.y,q.z};
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u,v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u,uv);
    return ball_collision_geometry_vec3_add(v,
        ball_collision_geometry_vec3_add(
            ball_collision_geometry_vec3_scale(uv,2*q.w),
            ball_collision_geometry_vec3_scale(uuv,2)));
}

static bool build_box_asset(const char* id, BallCollisionVec3 half,
                            BallCollisionConvexAsset3D* convex,
                            BallCollisionCompoundAsset3D* compound) {
    const BallCollisionVec3 points[8] = {
        {-half.x,-half.y,-half.z},{half.x,-half.y,-half.z},
        {half.x,half.y,-half.z},{-half.x,half.y,-half.z},
        {-half.x,-half.y,half.z},{half.x,-half.y,half.z},
        {half.x,half.y,half.z},{-half.x,half.y,half.z}};
    BallCollisionConvexHullBuild3DFailure hull_failure;
    if (!ball_collision_convex_hull_build_3d_from_points(
            id, points, 8, convex, &hull_failure)) return false;
    BallCollisionCompoundChild3D child = {
        .child_id = "room_box", .asset = convex,
        .local_orientation = {1,0,0,0}};
    BallCollisionCompoundAsset3DFailure compound_failure;
    return ball_collision_compound_asset_3d_build(
        id, &child, 1, true, compound, &compound_failure);
}

static bool load_wrench(BallCollisionVhacdRuntimeAsset3D* out) {
    char path[1024];
    const char* root = getenv("BALL_BOUNCE_SIM_RESOURCE_ROOT");
    if (root != NULL && root[0] != '\0')
        snprintf(path, sizeof(path),
            "%s/collision3d/real_asset_stl/compiled/open_end_wrench_v1.bcd3",
            root);
    else
        snprintf(path, sizeof(path),
            "assets/collision3d/real_asset_stl/compiled/open_end_wrench_v1.bcd3");
    return ball_collision_vhacd_runtime_asset_3d_read(path, out);
}

static void configure_wrench_poses(
    BallRigid3DImportedCompoundPairLabState* state) {
    BallRigidBody3D* a = &state->bodies[WRENCH_A].body;
    BallRigidBody3D* b = &state->bodies[WRENCH_B].body;
    if (state->experiment == BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_CENTERED) {
        a->position_m = ball_collision_vec3(-1.45, 2.70, 0.0);
        b->position_m = ball_collision_vec3(1.45, 2.70, 0.0);
        a->velocity_mps = ball_collision_vec3(2.0, 0.0, 0.0);
        b->velocity_mps = ball_collision_vec3(-2.0, 0.0, 0.0);
        a->orientation = ball_collision_quat3d_identity();
        b->orientation = ball_collision_quat3d_identity();
    } else {
        a->position_m = ball_collision_vec3(-1.60, 2.75, -0.18);
        b->position_m = ball_collision_vec3(1.60, 2.92, 0.22);
        a->velocity_mps = ball_collision_vec3(2.35, 0.04, 0.16);
        b->velocity_mps = ball_collision_vec3(-2.20, -0.03, -0.10);
        if (state->experiment == BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_TWIN_SETTLEMENT ||
            state->experiment == BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_ROOM_STRESS) {
            const bool stress = state->experiment ==
                BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_ROOM_STRESS;
            a->position_m = ball_collision_vec3(-2.45, stress ? 3.75 : 3.45, -0.14);
            b->position_m = ball_collision_vec3(2.45, stress ? 3.92 : 3.62, 0.18);
            a->velocity_mps = ball_collision_vec3(stress ? 2.75 : 2.15, 0.02, 0.12);
            b->velocity_mps = ball_collision_vec3(stress ? -2.55 : -2.05, -0.01, -0.08);
        }
        a->orientation = quat_multiply(
            axis_angle(ball_collision_vec3(0,1,0), 0.10),
            axis_angle(ball_collision_vec3(0,0,1), -0.06));
        b->orientation = quat_multiply(
            axis_angle(ball_collision_vec3(0,1,0), -0.08),
            axis_angle(ball_collision_vec3(1,0,0), 0.07));
        if (state->experiment == BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_TWIN_SETTLEMENT ||
            state->experiment == BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_ROOM_STRESS) {
            a->orientation = quat_multiply(
                axis_angle(ball_collision_vec3(1,0,0), 0.28),
                axis_angle(ball_collision_vec3(0,1,0), 0.08));
            b->orientation = quat_multiply(
                axis_angle(ball_collision_vec3(0,1,0), 3.1415926535897932 - 0.10),
                axis_angle(ball_collision_vec3(1,0,0), -0.24));
        }
    }
    if (state->experiment == BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_SINGLE_FLOOR_DROP) {
        a->position_m = ball_collision_vec3(0.0, 1.10, 0.0);
        a->velocity_mps = ball_collision_vec3(0.0, -0.10, 0.0);
        a->orientation = axis_angle(
            ball_collision_vec3(1,0,0), 1.5707963267948966);
        b->position_m = ball_collision_vec3(2.8, 4.45, 1.8);
        b->velocity_mps = ball_collision_vec3(0,0,0);
        b->orientation = ball_collision_quat3d_identity();
    }
    a->angular_velocity_radps = ball_collision_vec3(0,0,0);
    b->angular_velocity_radps = ball_collision_vec3(0,0,0);
}

static double rotational_energy(const BallRigidBody3D* body) {
    const BallCollisionQuat3D inverse = {
        body->orientation.w, -body->orientation.x,
        -body->orientation.y, -body->orientation.z};
    const BallCollisionVec3 local = quat_rotate(
        inverse, body->angular_velocity_radps);
    return 0.5 * (body->inertia_kg_m2.x*local.x*local.x +
        body->inertia_kg_m2.y*local.y*local.y +
        body->inertia_kg_m2.z*local.z*local.z);
}

static double mechanical_energy(
    const BallRigid3DImportedCompoundPairLabState* state) {
    double energy = 0.0;
    for (size_t i = 0; i < state->active_wrench_count; ++i) {
        const BallRigidBody3D* body = &state->bodies[i].body;
        const double speed = ball_collision_geometry_vec3_length(body->velocity_mps);
        energy += 0.5 * body->mass_kg * speed * speed + rotational_energy(body);
        if (state->gravity_enabled)
            energy += body->mass_kg *
                -ball_collision_geometry_vec3_dot(
                    state->gravity_mps2, body->position_m);
    }
    return energy;
}

static BallCollisionVec3 total_momentum(
    const BallRigid3DImportedCompoundPairLabState* state) {
    BallCollisionVec3 result = ball_collision_vec3(0.0, 0.0, 0.0);
    for (size_t i = 0; i < state->active_wrench_count; ++i)
        result = ball_collision_geometry_vec3_add(result,
            ball_collision_geometry_vec3_scale(
                state->bodies[i].body.velocity_mps,
                state->bodies[i].body.mass_kg));
    return result;
}

bool ball_rigid3d_imported_compound_pair_lab_init(
    const char* profile_name, BallRigid3DImportedCompoundPairLabState* out) {
    bool native_z_up = false;
    const PairProfile* profile = resolve_profile(profile_name, &native_z_up);
    if (profile == NULL || out == NULL) return false;
    memset(out, 0, sizeof(*out));
    out->profile_name = native_z_up ? profile_name : profile->name;
    out->source_profile_name = profile->name;
    out->title = profile->title;
    out->coordinate_system = native_z_up ? BALL_RIGID_COORDINATE_SYSTEM_3D
        : "right_handed_y_up_meters_legacy_v1";
    out->native_z_up = native_z_up;
    out->experiment = profile->experiment;
    out->gravity_enabled = profile->gravity;
    out->active_wrench_count = profile->experiment ==
        BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_SINGLE_FLOOR_DROP ? 1u : 2u;
    out->gravity_mps2 = native_z_up
        ? ball_collision_vec3(0.0, 0.0, -6.0)
        : ball_collision_vec3(0.0, -6.0, 0.0);
    out->dt_s = 1.0 / 240.0;
    out->first_wrench_contact_frame = -1;
    out->last_wrench_contact_frame = -1;
    out->collision_completion_frame = -1;
    out->first_floor_contact_frame = -1;
    out->first_floor_coincident_body_overlap_frame = -1;
    out->first_wrench_child_a = SIZE_MAX;
    out->first_wrench_child_b = SIZE_MAX;
    out->deepest_body_overlap_child_a = SIZE_MAX;
    out->deepest_body_overlap_child_b = SIZE_MAX;
    out->room_contained = true;
    out->earliest_ccd_fraction = 1.0;
    ball_collision_vhacd_runtime_asset_3d_init(&out->wrench_asset);
    if (!load_wrench(&out->wrench_asset) ||
        !build_box_asset("p38_room_floor", ball_collision_vec3(3.6,.10,2.6),
            &out->room_convex[0], &out->room_compound[0]) ||
        !build_box_asset("p38_room_x_wall", ball_collision_vec3(.10,2.6,2.6),
            &out->room_convex[1], &out->room_compound[1]) ||
        !build_box_asset("p38_room_z_wall", ball_collision_vec3(3.6,2.6,.10),
            &out->room_convex[2], &out->room_compound[2])) {
        ball_rigid3d_imported_compound_pair_lab_free(out);
        return false;
    }
    if (native_z_up &&
        (!ball_rigid_coordinate_y_up_to_z_up_owned_compound_3d_in_place(
             out->wrench_asset.parts, out->wrench_asset.part_count,
             &out->wrench_asset.compound) ||
         !ball_rigid_coordinate_y_up_to_z_up_owned_compound_3d_in_place(
             out->room_convex, 1u, &out->room_compound[0]) ||
         !ball_rigid_coordinate_y_up_to_z_up_owned_compound_3d_in_place(
             &out->room_convex[1], 1u, &out->room_compound[1]) ||
         !ball_rigid_coordinate_y_up_to_z_up_owned_compound_3d_in_place(
             &out->room_convex[2], 1u, &out->room_compound[2]))) {
        ball_rigid3d_imported_compound_pair_lab_free(out);
        return false;
    }
    const BallRigidBodyMaterial3D wrench_material =
        ball_rigid_body_material_3d(0.08, 0.62);
    const BallRigidBodyMaterial3D room_material =
        ball_rigid_body_material_3d(0.02, 0.72);
    if (!ball_rigid3d_compound_body_init_dynamic(
            &out->bodies[WRENCH_A], 3801, &out->wrench_asset.compound,
            ball_collision_vec3(0,0,0), ball_collision_vec3(0,0,0),
            2.0, wrench_material) ||
        !ball_rigid3d_compound_body_init_dynamic(
            &out->bodies[WRENCH_B], 3802, &out->wrench_asset.compound,
            ball_collision_vec3(0,0,0), ball_collision_vec3(0,0,0),
            2.0, wrench_material) ||
        !ball_rigid3d_compound_body_init_static(
            &out->bodies[FLOOR_BODY], 3810, &out->room_compound[0],
            ball_collision_vec3(0,-.10,0), ball_collision_quat3d_identity(),
            room_material) ||
        !ball_rigid3d_compound_body_init_static(
            &out->bodies[CEILING_BODY], 3811, &out->room_compound[0],
            ball_collision_vec3(0,5.10,0), ball_collision_quat3d_identity(),
            room_material) ||
        !ball_rigid3d_compound_body_init_static(
            &out->bodies[X_WALL_NEGATIVE], 3812, &out->room_compound[1],
            ball_collision_vec3(-3.70,2.50,0), ball_collision_quat3d_identity(),
            room_material) ||
        !ball_rigid3d_compound_body_init_static(
            &out->bodies[X_WALL_POSITIVE], 3813, &out->room_compound[1],
            ball_collision_vec3(3.70,2.50,0), ball_collision_quat3d_identity(),
            room_material) ||
        !ball_rigid3d_compound_body_init_static(
            &out->bodies[Z_WALL_NEGATIVE], 3814, &out->room_compound[2],
            ball_collision_vec3(0,2.50,-2.70), ball_collision_quat3d_identity(),
            room_material) ||
        !ball_rigid3d_compound_body_init_static(
            &out->bodies[Z_WALL_POSITIVE], 3815, &out->room_compound[2],
            ball_collision_vec3(0,2.50,2.70), ball_collision_quat3d_identity(),
            room_material)) {
        ball_rigid3d_imported_compound_pair_lab_free(out);
        return false;
    }
    configure_wrench_poses(out);
    if (native_z_up) {
        for (size_t i = 0; i < BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES; ++i) {
            BallRigidBody3D mapped;
            if (!ball_rigid_coordinate_y_up_to_z_up_body_3d(
                    &out->bodies[i].body, &mapped)) {
                ball_rigid3d_imported_compound_pair_lab_free(out);
                return false;
            }
            out->bodies[i].body = mapped;
        }
    }
    if (!ball_rigid3d_imported_compound_pair_frame_evidence_with_support(
            &out->bodies[WRENCH_A], &out->bodies[WRENCH_B], support_up(out),
            0.0, 0.001,
            &out->spawn_evidence)) {
        ball_rigid3d_imported_compound_pair_lab_free(out);
        return false;
    }
    out->frame_evidence = out->spawn_evidence;
    out->spawn_evidence_valid = true;
    ball_rigid3d_compound_constraint_world_init(&out->world);
    for (size_t i = 0; i < BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES; ++i) {
        if (i == WRENCH_B && out->active_wrench_count == 1u) continue;
        if (!ball_rigid3d_compound_constraint_world_add_body(
                &out->world, &out->bodies[i])) {
            ball_rigid3d_imported_compound_pair_lab_free(out);
            return false;
        }
    }
    out->world_config = native_z_up
        ? ball_rigid3d_compound_world_default_config()
        : ball_rigid3d_compound_world_legacy_y_up_config();
    out->world_config.solve_passes = 24;
    out->world_config.pair_solver.velocity_iterations =
        out->world_config.solve_passes;
    if (native_z_up) {
        out->world_config.split_refresh_passes = 16;
        out->world_config.split_correction_fraction = 1.0;
    }
    out->world_config.pair_solver.warm_start_factor = 0.0;
    out->world_config.max_static_overlap_angular_delta_radps = 0.0;
    out->world_config.pair_solver.enable_angular_position_correction = true;
    out->world_config.pair_solver.max_angular_position_correction_rad = 0.01;
    out->world_config.pair_solver.restitution_velocity_threshold_mps = 0.35;
    out->initial_total_momentum = total_momentum(out);
    out->initial_mechanical_energy_j = mechanical_energy(out);
    out->current_mechanical_energy_j = out->initial_mechanical_energy_j;
    out->maximum_mechanical_energy_j = out->initial_mechanical_energy_j;
    return true;
}

static bool constraint_has_pair(
    const BallRigid3DCompoundWorldConstraintResult* constraint, int a, int b) {
    return (constraint->body_a_id == a && constraint->body_b_id == b) ||
        (constraint->body_a_id == b && constraint->body_b_id == a);
}

static bool body_has_floor_contact(
    const BallRigid3DImportedCompoundPairLabState* state, int body_id);

static void record_contact_metrics(
    BallRigid3DImportedCompoundPairLabState* state,
    const BallRigidBody3D pre_solve[2]) {
    bool wrench_contact_this_frame = false;
    for (size_t body_index = 0; body_index < state->active_wrench_count; ++body_index)
        if (state->first_floor_contact_frame < 0 &&
            body_has_floor_contact(state, 3801 + body_index))
            state->first_floor_contact_frame = (int)state->frame;
    if (state->latest_world_result.constraints_solved > 1)
        ++state->simultaneous_constraint_frames;
    state->maximum_penetration_m = fmax(
        state->maximum_penetration_m,
        state->latest_world_result.maximum_penetration_m);
    for (size_t i = 0; i < state->latest_world_result.constraints_solved; ++i) {
        const BallRigid3DCompoundWorldConstraintResult* constraint =
            &state->latest_world_result.constraints[i];
        if (!constraint_has_pair(constraint, 3801, 3802)) continue;
        wrench_contact_this_frame = true;
        state->last_wrench_contact_frame = (int)state->frame;
        state->wrench_separation_frames = 0;
        ++state->body_body_contact_frames;
        if (state->first_wrench_contact_frame < 0 &&
            constraint->contacts.contact_count > 0) {
            size_t deepest = 0;
            for (size_t point = 1; point < constraint->contacts.contact_count; ++point)
                if (constraint->contacts.contacts[point].penetration_depth_m >
                    constraint->contacts.contacts[deepest].penetration_depth_m)
                    deepest = point;
            const BallRigidCompoundContactPoint3D* contact =
                &constraint->contacts.contacts[deepest];
            state->first_wrench_contact_frame = (int)state->frame;
            state->first_contact_before_floor =
                state->first_floor_contact_frame < 0;
            state->first_contact_prior_aabb_gap_m = fmax(
                state->frame_evidence.aabb_axis_gap_m[0], fmax(
                    state->frame_evidence.aabb_axis_gap_m[1],
                    state->frame_evidence.aabb_axis_gap_m[2]));
            state->first_contact_prior_floor_clearance_m[0] =
                state->frame_evidence.floor_clearance_m[0];
            state->first_contact_prior_floor_clearance_m[1] =
                state->frame_evidence.floor_clearance_m[1];
            state->first_wrench_child_a = contact->child_a;
            state->first_wrench_child_b = contact->child_b;
            state->first_contact_snapshot_valid = true;
            state->first_contact_point_m = contact->point_m;
            state->first_contact_normal_from_a_to_b = contact->normal_from_a_to_b;
            state->first_contact_penetration_m = contact->penetration_depth_m;
            state->first_contact_impulse_kg_mps =
                constraint->solver.solved_impulse_kg_mps;
            state->first_contact_tangent_impulse_kg_mps =
                constraint->solver.solved_tangent_impulse_kg_mps;
            state->first_contact_correction_m =
                constraint->solver.position_correction_m;
            state->first_contact_closing_speed_before_mps =
                constraint->solver.max_closing_speed_before_mps;
            state->first_contact_closing_speed_after_mps =
                constraint->solver.max_closing_speed_after_mps;
            state->first_contact_raw_points = constraint->contacts.raw_points;
            state->first_contact_retained_points =
                constraint->contacts.contact_count;
            state->first_linear_velocity_delta_a =
                ball_collision_geometry_vec3_sub(
                    state->bodies[WRENCH_A].body.velocity_mps,
                    pre_solve[WRENCH_A].velocity_mps);
            state->first_linear_velocity_delta_b =
                ball_collision_geometry_vec3_sub(
                    state->bodies[WRENCH_B].body.velocity_mps,
                    pre_solve[WRENCH_B].velocity_mps);
            state->first_angular_velocity_a =
                state->bodies[WRENCH_A].body.angular_velocity_radps;
            state->first_angular_velocity_b =
                state->bodies[WRENCH_B].body.angular_velocity_radps;
            state->first_angular_velocity_delta_a =
                ball_collision_geometry_vec3_sub(
                    state->first_angular_velocity_a,
                    pre_solve[WRENCH_A].angular_velocity_radps);
            state->first_angular_velocity_delta_b =
                ball_collision_geometry_vec3_sub(
                    state->first_angular_velocity_b,
                    pre_solve[WRENCH_B].angular_velocity_radps);
        }
    }
    if (state->first_wrench_contact_frame >= 0 && !wrench_contact_this_frame)
        ++state->wrench_separation_frames;
}

static bool body_has_floor_contact(
    const BallRigid3DImportedCompoundPairLabState* state, int body_id) {
    for (size_t i = 0; i < state->latest_world_result.constraints_solved; ++i)
        if (constraint_has_pair(
                &state->latest_world_result.constraints[i], body_id, 3810))
            return true;
    return false;
}

static bool support_patch_valid(const BallRigid3DSupportPatch* patch) {
    return patch->non_collinear && patch->center_inside;
}

static double quat_angle_between(
    BallCollisionQuat3D a, BallCollisionQuat3D b) {
    double dot = fabs(a.w*b.w + a.x*b.x + a.y*b.y + a.z*b.z);
    dot = fmin(1.0, fmax(0.0, dot));
    return 2.0 * acos(dot);
}

static double long_axis_up_alignment(
    const BallRigidBody3D* body, BallCollisionVec3 up) {
    return fabs(ball_collision_geometry_vec3_dot(quat_rotate(
        body->orientation, ball_collision_vec3(1.0, 0.0, 0.0)), up));
}

static double broad_face_up_alignment(
    const BallRigidBody3D* body, BallCollisionVec3 up) {
    return fabs(ball_collision_geometry_vec3_dot(quat_rotate(
        body->orientation, ball_collision_vec3(0.0, 0.0, 1.0)), up));
}

static void begin_stability_challenge(
    BallRigid3DImportedCompoundPairLabState* state, unsigned body_mask) {
    state->stability_challenge_active = true;
    state->stability_challenge_body_mask = body_mask;
    state->stability_challenge_frames = 0;
    ++state->stability_challenge_attempts;
    for (size_t i = 0; i < state->active_wrench_count; ++i) {
        state->stability_reference_position[i] = state->bodies[i].body.position_m;
        state->stability_reference_orientation[i] = state->bodies[i].body.orientation;
        state->stability_challenge_axis[i] = ball_collision_vec3(0.0, 0.0, 0.0);
        state->support_candidate_frames[i] = 0;
        state->quiet_floor_contact_frames[i] = 0;
    }
    const BallCollisionVec3 final_challenge[2] = {
        {0.120, 0.035, 0.085}, {-0.085, -0.035, 0.120}};
    for (size_t i = 0; i < state->active_wrench_count; ++i) {
        if ((body_mask & (1u << i)) != 0u) {
            BallCollisionVec3 challenge = state->native_z_up
                ? ball_rigid_coordinate_y_up_to_z_up_vec_3d(final_challenge[i])
                : final_challenge[i];
            BallCollisionVec3 normalized;
            if (ball_collision_geometry_vec3_normalize(
                    challenge, &normalized))
                state->stability_challenge_axis[i] = normalized;
            state->bodies[i].body.angular_velocity_radps =
                ball_collision_geometry_vec3_add(
                    state->bodies[i].body.angular_velocity_radps, challenge);
        }
    }
}

static bool finish_stability_challenge(
    BallRigid3DImportedCompoundPairLabState* state) {
    double max_position_error = 0.0;
    double max_orientation_error = 0.0;
    bool stable = true;
    for (size_t i = 0; i < state->active_wrench_count; ++i) {
        const BallRigidBody3D* body = &state->bodies[i].body;
        const double position_error = ball_collision_geometry_vec3_length(
            ball_collision_geometry_vec3_sub(
                body->position_m, state->stability_reference_position[i]));
        const double orientation_error = quat_angle_between(
            body->orientation, state->stability_reference_orientation[i]);
        max_position_error = fmax(max_position_error, position_error);
        max_orientation_error = fmax(max_orientation_error, orientation_error);
        state->long_axis_up_alignment[i] = long_axis_up_alignment(
            body, support_up(state));
        state->broad_face_up_alignment[i] = broad_face_up_alignment(
            body, support_up(state));
        stable = stable && support_patch_valid(&state->support_patch[i]) &&
            ball_collision_geometry_vec3_length(body->velocity_mps) <= 0.045 &&
            ball_collision_geometry_vec3_length(body->angular_velocity_radps) <= 0.070 &&
            position_error <= 0.10 && orientation_error <= 0.30 &&
            state->long_axis_up_alignment[i] < 0.82;
    }
    state->stability_final_position_error_m = max_position_error;
    state->stability_final_orientation_error_rad = max_orientation_error;
    state->stability_challenge_active = false;
    if (state->stability_challenge_body_mask !=
        (state->active_wrench_count == 1u ? 1u : 3u)) stable = false;
    state->stability_challenge_body_mask = 0u;
    if (!stable) {
        ++state->stability_challenge_failures;
        for (size_t i = 0; i < state->active_wrench_count; ++i) {
            state->support_candidate_frames[i] = 0;
            state->quiet_floor_contact_frames[i] = 0;
        }
        return false;
    }
    state->stability_challenge_passed = true;
    return true;
}

static void update_support_and_sleep(
    BallRigid3DImportedCompoundPairLabState* state) {
    BallRigid3DSupportPatch floor_patch[2] = {{0}};
    BallRigid3DSupportPatch pair_patch[2] = {{0}};
    bool pair_support[2] = {false, false};
    for (size_t body_index = 0; body_index < state->active_wrench_count; ++body_index) {
        state->current_floor_normal[body_index] = ball_collision_vec3(0,0,0);
        state->current_floor_impulse_kg_mps[body_index] = 0.0;
        state->current_floor_tangent_impulse_kg_mps[body_index] = 0.0;
        state->current_floor_correction_m[body_index] = 0.0;
        state->current_floor_closing_before_mps[body_index] = 0.0;
        state->current_floor_closing_after_mps[body_index] = 0.0;
        state->current_floor_penetration_m[body_index] = 0.0;
    }
    for (size_t i = 0; i < state->latest_world_result.constraints_solved; ++i) {
        const BallRigid3DCompoundWorldConstraintResult* constraint =
            &state->latest_world_result.constraints[i];
        for (size_t body_index = 0; body_index < state->active_wrench_count; ++body_index) {
            if (constraint_has_pair(constraint, 3801 + body_index, 3810))
            {
                state->current_floor_normal[body_index] =
                    constraint->manifold.normal_from_a_to_b;
                state->current_floor_impulse_kg_mps[body_index] =
                    constraint->solver.solved_impulse_kg_mps;
                state->current_floor_tangent_impulse_kg_mps[body_index] =
                    constraint->solver.solved_tangent_impulse_kg_mps;
                state->current_floor_correction_m[body_index] =
                    constraint->solver.position_correction_m;
                state->current_floor_closing_before_mps[body_index] =
                    constraint->solver.max_closing_speed_before_mps;
                state->current_floor_closing_after_mps[body_index] =
                    constraint->solver.max_closing_speed_after_mps;
                for (int point = 0; point < constraint->manifold.point_count;
                     ++point)
                    state->current_floor_penetration_m[body_index] = fmax(
                        state->current_floor_penetration_m[body_index],
                        constraint->manifold.points[point].penetration_depth_m);
                BallCollisionVec3 support_points[
                    BALL_RIGID_COMPOUND_3D_MAX_CONTACTS];
                for (size_t point = 0;
                     point < constraint->contacts.contact_count; ++point)
                    support_points[point] =
                        constraint->contacts.contacts[point].point_m;
                ball_rigid3d_support_points_analyze(
                    support_points, constraint->contacts.contact_count,
                    support_up(state),
                    state->bodies[body_index].body.position_m,
                    1.0e-5, 1.0e-4, 0.008, &floor_patch[body_index]);
            }
        }
        if (constraint_has_pair(constraint, 3801, 3802)) {
            const double normal_up = ball_collision_geometry_vec3_dot(
                constraint->manifold.normal_from_a_to_b, support_up(state));
            const int upper = normal_up < -0.5 ? WRENCH_A
                : (normal_up > 0.5 ? WRENCH_B : -1);
            if (upper >= 0 && ball_rigid3d_support_patch_analyze(
                    &constraint->manifold,
                    state->bodies[upper].body.position_m,
                    1.0e-5, 1.0e-4, 0.008, &pair_patch[upper]))
                pair_support[upper] = true;
        }
    }
    for (size_t body_index = 0; body_index < state->active_wrench_count; ++body_index)
        if (floor_patch[body_index].point_count > 0 &&
            !support_patch_valid(&floor_patch[body_index]))
            ball_rigid3d_compound_supporting_face_patch(
                &state->bodies[body_index], support_up(state),
                0.025, 1.0e-5, 1.0e-4, 0.008,
                &floor_patch[body_index]);
    for (size_t body_index = 0; body_index < state->active_wrench_count; ++body_index) {
        const int lower = 1 - body_index;
        state->observed_floor_patch[body_index] = floor_patch[body_index];
        state->direct_floor_support[body_index] =
            support_patch_valid(&floor_patch[body_index]);
        state->pair_support[body_index] = false;
        if (support_patch_valid(&floor_patch[body_index]))
            state->support_patch[body_index] = floor_patch[body_index];
        else if (pair_support[body_index] &&
                 support_patch_valid(&floor_patch[lower])) {
            state->support_patch[body_index] = pair_patch[body_index];
            state->pair_support[body_index] = true;
        } else
            state->support_patch[body_index] = (BallRigid3DSupportPatch){0};
    }
    bool eligible[2] = {false,false};
    for (size_t body_index = 0; body_index < state->active_wrench_count; ++body_index) {
        const BallRigidBody3D* body = &state->bodies[body_index].body;
        const double linear = ball_collision_geometry_vec3_length(body->velocity_mps);
        const double angular =
            ball_collision_geometry_vec3_length(body->angular_velocity_radps);
        eligible[body_index] = support_patch_valid(&state->support_patch[body_index]) &&
            linear <= 0.045 && angular <= 0.070;
        if (eligible[body_index]) ++state->support_candidate_frames[body_index];
        else state->support_candidate_frames[body_index] = 0;
        if (body_has_floor_contact(state, body->id) &&
            linear <= 0.045 && angular <= 0.070)
            ++state->quiet_floor_contact_frames[body_index];
        else
            state->quiet_floor_contact_frames[body_index] = 0;
        state->long_axis_up_alignment[body_index] = long_axis_up_alignment(
            body, support_up(state));
        state->broad_face_up_alignment[body_index] = broad_face_up_alignment(
            body, support_up(state));
    }
    if (state->stability_challenge_active) {
        ++state->stability_challenge_frames;
        if (state->stability_challenge_frames >= STABILITY_CHALLENGE_FRAMES &&
            finish_stability_challenge(state)) {
            for (size_t i = 0; i < state->active_wrench_count; ++i) {
                state->bodies[i].body.velocity_mps = ball_collision_vec3(0,0,0);
                state->bodies[i].body.angular_velocity_radps = ball_collision_vec3(0,0,0);
                state->sleeping[i] = true;
            }
            state->both_sleeping = true;
        }
    } else if (!state->stability_challenge_passed &&
        state->support_candidate_frames[0] >= SLEEP_CANDIDATE_FRAMES &&
        (state->active_wrench_count == 1u ||
         state->support_candidate_frames[1] >= SLEEP_CANDIDATE_FRAMES)) {
        begin_stability_challenge(state,
            state->active_wrench_count == 1u ? 1u : 3u);
    } else if (state->stability_challenge_passed) {
        for (size_t i = 0; i < state->active_wrench_count; ++i) {
            state->bodies[i].body.velocity_mps = ball_collision_vec3(0,0,0);
            state->bodies[i].body.angular_velocity_radps = ball_collision_vec3(0,0,0);
            state->sleeping[i] = true;
        }
        state->both_sleeping = true;
    }
}

static bool enforce_native_room_plane(
    BallRigid3DImportedCompoundPairLabState* state,
    BallRigid3DCompoundBody* body,
    BallCollisionVec3 inward_normal,
    double plane_offset_m) {
    double clearance_m = 0.0;
    if (!ball_rigid3d_imported_compound_body_support_clearance(
            body, inward_normal, plane_offset_m, &clearance_m))
        return false;
    if (clearance_m >= -0.005) return true;
    const double correction_m = -clearance_m - 0.005;
    body->body.position_m = ball_collision_geometry_vec3_add(
        body->body.position_m,
        ball_collision_geometry_vec3_scale(inward_normal, correction_m));
    const double outward_speed = ball_collision_geometry_vec3_dot(
        body->body.velocity_mps, inward_normal);
    if (outward_speed < 0.0)
        body->body.velocity_mps = ball_collision_geometry_vec3_sub(
            body->body.velocity_mps,
            ball_collision_geometry_vec3_scale(inward_normal, outward_speed));
    ++state->exact_room_boundary_corrections;
    state->maximum_exact_room_boundary_correction_m = fmax(
        state->maximum_exact_room_boundary_correction_m, correction_m);
    return true;
}

bool ball_rigid3d_imported_compound_pair_lab_step(
    BallRigid3DImportedCompoundPairLabState* state) {
    if (state == NULL || !ball_rigid3d_compound_constraint_world_validate(&state->world))
        return false;
    if (state->collision_complete) {
        ++state->collision_hold_frames;
        ++state->postcondition_challenge_frames;
    }
    if (state->both_sleeping) ++state->sleeping_hold_frames;
    const double energy_before = mechanical_energy(state);
    const double substep_dt_s = state->dt_s / (double)PHYSICS_SUBSTEPS;
    for (int substep = 0; substep < PHYSICS_SUBSTEPS; ++substep) {
        BallRigid3DCompoundBody current[
            BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
        memcpy(current, state->bodies, sizeof(current));
        for (size_t i = 0; i < state->active_wrench_count; ++i) {
            BallRigidBody3D* body = &state->bodies[i].body;
            if (state->sleeping[i]) continue;
            if (state->gravity_enabled)
                body->velocity_mps = ball_collision_geometry_vec3_add(
                    body->velocity_mps,
                    ball_collision_geometry_vec3_scale(
                        state->gravity_mps2, substep_dt_s));
            body->position_m = ball_collision_geometry_vec3_add(
                body->position_m,
                ball_collision_geometry_vec3_scale(
                    body->velocity_mps, substep_dt_s));
            if (!ball_rigid_body_integrate_orientation_3d(body, substep_dt_s))
                return false;
            body->velocity_mps = ball_collision_geometry_vec3_scale(
                body->velocity_mps, exp(-0.025 * substep_dt_s));
            body->angular_velocity_radps = ball_collision_geometry_vec3_scale(
                body->angular_velocity_radps, exp(-0.020 * substep_dt_s));
        }
        if (state->experiment !=
                BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_SINGLE_FLOOR_DROP) {
            if (!ball_rigid3d_imported_compound_pair_ccd_limit_with_support(
                    current, state->bodies, state->active_wrench_count,
                    support_up(state),
                    &state->latest_ccd)) {
                fprintf(stderr, "compound pair ccd limit failed frame=%lu substep=%d\n",
                    state->frame, substep);
                return false;
            }
        } else {
            state->latest_ccd = (BallRigid3DImportedCompoundPairCcdResult){0};
            state->latest_ccd.motion_fraction = 1.0;
        }
        if (state->latest_ccd.limited) {
            ++state->ccd_limited_substeps;
            state->earliest_ccd_fraction = fmin(
                state->earliest_ccd_fraction,
                state->latest_ccd.motion_fraction);
            for (size_t i = 0; i < state->active_wrench_count; ++i) {
                const BallCollisionVec3 proposed_velocity =
                    state->bodies[i].body.velocity_mps;
                const BallCollisionVec3 proposed_angular =
                    state->bodies[i].body.angular_velocity_radps;
                state->bodies[i].body = current[i].body;
                state->bodies[i].body.position_m =
                    ball_collision_geometry_vec3_add(
                        current[i].body.position_m,
                        ball_collision_geometry_vec3_scale(
                            proposed_velocity,
                            substep_dt_s * state->latest_ccd.motion_fraction));
                state->bodies[i].body.velocity_mps = proposed_velocity;
                state->bodies[i].body.angular_velocity_radps = proposed_angular;
                if (!ball_rigid_body_integrate_orientation_3d(
                        &state->bodies[i].body,
                        substep_dt_s * state->latest_ccd.motion_fraction))
                    return false;
            }
        }
        state->ccd_persistent_floor_skips +=
            state->latest_ccd.persistent_floor_skips;
        state->ccd_persistent_body_skips +=
            state->latest_ccd.persistent_body_skips;
        state->ccd_stationary_body_skips +=
            state->latest_ccd.stationary_body_skips;
        state->ccd_body_cast_failures +=
            state->latest_ccd.body_cast_failures;
        const BallRigidBody3D pre_solve[2] = {
            state->bodies[WRENCH_A].body, state->bodies[WRENCH_B].body};
        if (!ball_rigid3d_compound_constraint_world_step(
                &state->world, ++state->solver_frame, &state->world_config,
                &state->latest_world_result)) {
            if (state->latest_world_result.capacity_pressure)
                ++state->contact_capacity_pressure_frames;
            fprintf(stderr, "compound pair world failure frame=%lu substep=%d reason=%s pair=%d/%d dropped=%zu\n",
                state->frame, substep,
                ball_rigid3d_compound_world_failure_name(
                    state->latest_world_result.failure),
                state->latest_world_result.failure_body_a_id,
                state->latest_world_result.failure_body_b_id,
                state->latest_world_result.dropped_contacts);
            return false;
        }
        state->support_face_manifold_refreshes +=
            state->latest_world_result.support_face_manifold_refreshes;
        state->support_boundary_manifold_refreshes +=
            state->latest_world_result.support_boundary_manifold_refreshes;
        state->support_point_manifold_refreshes +=
            state->latest_world_result.support_point_manifold_refreshes;
        state->support_edge_manifold_refreshes +=
            state->latest_world_result.support_edge_manifold_refreshes;
        state->split_refresh_passes +=
            state->latest_world_result.split_refresh_passes;
        state->split_corrections +=
            state->latest_world_result.split_corrections;
        state->maximum_split_correction_m = fmax(
            state->maximum_split_correction_m,
            state->latest_world_result.maximum_split_correction_m);
        record_contact_metrics(state, pre_solve);
        for (size_t i = 0; i < state->active_wrench_count; ++i) {
            double floor_clearance_m = 0.0;
            if (!ball_rigid3d_imported_compound_body_support_clearance(
                    &state->bodies[i], support_up(state), 0.0,
                    &floor_clearance_m))
                {
                    fprintf(stderr, "compound pair room containment repair failed "
                        "frame=%lu substep=%d body=%zu\n",
                        state->frame, substep, i);
                    return false;
                }
            if (floor_clearance_m < -0.005) {
                const double correction_m = -floor_clearance_m - 0.005;
                state->bodies[i].body.position_m =
                    ball_collision_geometry_vec3_add(
                        state->bodies[i].body.position_m,
                        ball_collision_geometry_vec3_scale(
                            support_up(state), correction_m));
                ++state->exact_floor_split_corrections;
                state->maximum_exact_floor_split_correction_m = fmax(
                    state->maximum_exact_floor_split_correction_m,
                    correction_m);
            }
            if (state->native_z_up &&
                (!enforce_native_room_plane(state, &state->bodies[i],
                    ball_collision_vec3(1.0, 0.0, 0.0), -3.6) ||
                 !enforce_native_room_plane(state, &state->bodies[i],
                    ball_collision_vec3(-1.0, 0.0, 0.0), -3.6) ||
                 !enforce_native_room_plane(state, &state->bodies[i],
                    ball_collision_vec3(0.0, 1.0, 0.0), -2.6) ||
                 !enforce_native_room_plane(state, &state->bodies[i],
                    ball_collision_vec3(0.0, -1.0, 0.0), -2.6) ||
                 !enforce_native_room_plane(state, &state->bodies[i],
                    ball_collision_vec3(0.0, 0.0, -1.0), -5.0)))
                return false;
        }
    }
    if ((state->experiment == BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_TWIN_SETTLEMENT ||
         state->experiment == BALL_RIGID3D_IMPORTED_COMPOUND_PAIR_ROOM_STRESS) &&
        state->first_wrench_contact_frame >= 0 &&
        state->first_contact_before_floor &&
        state->wrench_separation_frames >= 240u &&
        !state->collision_complete) {
        state->collision_complete = true;
        state->collision_completion_frame = (int)state->frame;
    }
    for (size_t i = 0; i < state->active_wrench_count; ++i) {
        BallRigidBody3D* body = &state->bodies[i].body;
        state->maximum_linear_speed_mps = fmax(state->maximum_linear_speed_mps,
            ball_collision_geometry_vec3_length(body->velocity_mps));
        state->maximum_angular_speed_radps = fmax(state->maximum_angular_speed_radps,
            ball_collision_geometry_vec3_length(body->angular_velocity_radps));
        state->peak_absolute_angular_velocity[i].x = fmax(
            state->peak_absolute_angular_velocity[i].x,
            fabs(body->angular_velocity_radps.x));
        state->peak_absolute_angular_velocity[i].y = fmax(
            state->peak_absolute_angular_velocity[i].y,
            fabs(body->angular_velocity_radps.y));
        state->peak_absolute_angular_velocity[i].z = fmax(
            state->peak_absolute_angular_velocity[i].z,
            fabs(body->angular_velocity_radps.z));
        const bool outside = state->native_z_up
            ? fabs(body->position_m.x) > 3.75 ||
                fabs(body->position_m.y) > 2.75 ||
                body->position_m.z < -0.25 || body->position_m.z > 5.25
            : fabs(body->position_m.x) > 3.75 ||
                body->position_m.y < -0.25 || body->position_m.y > 5.25 ||
                fabs(body->position_m.z) > 2.75;
        if (outside) {
            if (state->room_contained)
                fprintf(stderr,
                    "compound pair containment loss frame=%lu body=%d position=%.9g/%.9g/%.9g velocity=%.9g/%.9g/%.9g angular=%.9g/%.9g/%.9g constraints=%zu penetration=%.9g impulse=%.9g correction=%.9g\n",
                    state->frame, body->id, body->position_m.x,
                    body->position_m.y, body->position_m.z,
                    body->velocity_mps.x, body->velocity_mps.y,
                    body->velocity_mps.z, body->angular_velocity_radps.x,
                    body->angular_velocity_radps.y,
                    body->angular_velocity_radps.z,
                    state->latest_world_result.constraints_solved,
                    state->latest_world_result.maximum_penetration_m,
                    state->latest_world_result.solved_impulse_kg_mps,
                    state->latest_world_result.constraints_solved > 0
                        ? state->latest_world_result.constraints[0].solver.position_correction_m
                        : 0.0);
            if (state->room_contained)
                for (size_t constraint_index = 0;
                     constraint_index < state->latest_world_result.constraints_solved;
                     ++constraint_index) {
                    const BallRigid3DCompoundWorldConstraintResult* constraint =
                        &state->latest_world_result.constraints[constraint_index];
                    fprintf(stderr,
                        "compound pair containment constraint index=%zu pair=%d/%d normal=%.9g/%.9g/%.9g points=%d raw=%zu retained=%zu closing_before=%.9g closing_after=%.9g impulse=%.9g tangent=%.9g correction=%.9g\n",
                        constraint_index, constraint->body_a_id,
                        constraint->body_b_id,
                        constraint->manifold.normal_from_a_to_b.x,
                        constraint->manifold.normal_from_a_to_b.y,
                        constraint->manifold.normal_from_a_to_b.z,
                        constraint->manifold.point_count,
                        constraint->contacts.raw_points,
                        constraint->contacts.contact_count,
                        constraint->solver.max_closing_speed_before_mps,
                        constraint->solver.max_closing_speed_after_mps,
                        constraint->solver.solved_impulse_kg_mps,
                        constraint->solver.solved_tangent_impulse_kg_mps,
                        constraint->solver.position_correction_m);
                }
            state->room_contained = false;
        }
    }
    if (!ball_rigid3d_imported_compound_pair_frame_evidence_with_support(
            &state->bodies[WRENCH_A], &state->bodies[WRENCH_B],
            support_up(state), 0.0, 0.001,
            &state->frame_evidence)) {
        fprintf(stderr, "compound pair frame evidence failed frame=%lu\n",
            state->frame);
        return false;
    }
    state->maximum_geometric_floor_penetration_m = fmax(
        state->maximum_geometric_floor_penetration_m,
        state->frame_evidence.maximum_floor_penetration_m);
    if (state->frame_evidence.maximum_body_penetration_m >
            state->maximum_exact_body_penetration_m) {
        state->maximum_exact_body_penetration_m =
            state->frame_evidence.maximum_body_penetration_m;
        state->deepest_body_overlap_child_a =
            state->frame_evidence.deepest_overlapping_child_a;
        state->deepest_body_overlap_child_b =
            state->frame_evidence.deepest_overlapping_child_b;
    }
    const bool body_overlap =
        state->frame_evidence.maximum_body_penetration_m > 1.0e-7;
    const bool floor_coincident = body_overlap &&
        (body_has_floor_contact(state, 3801) ||
         body_has_floor_contact(state, 3802));
    if (floor_coincident) {
        if (state->first_floor_coincident_body_overlap_frame < 0)
            state->first_floor_coincident_body_overlap_frame =
                (int)state->frame;
        ++state->floor_coincident_body_overlap_frames;
        state->maximum_floor_coincident_body_penetration_m = fmax(
            state->maximum_floor_coincident_body_penetration_m,
            state->frame_evidence.maximum_body_penetration_m);
    }
    if (!state->frame_evidence.exact_pair_separated &&
        state->latest_world_result.constraints_solved == 0)
        ++state->unexpected_exact_overlap_frames;
    if (state->gravity_enabled) update_support_and_sleep(state);
    state->current_mechanical_energy_j = mechanical_energy(state);
    state->maximum_mechanical_energy_j = fmax(
        state->maximum_mechanical_energy_j, state->current_mechanical_energy_j);
    state->maximum_step_energy_growth_j = fmax(
        state->maximum_step_energy_growth_j,
        state->current_mechanical_energy_j - energy_before);
    ++state->frame;
    return ball_rigid3d_compound_constraint_world_validate(&state->world);
}

bool ball_rigid3d_imported_compound_pair_lab_diagnostics_write(
    const BallRigid3DImportedCompoundPairLabState* state,
    char* buffer, size_t buffer_size) {
    if (state == NULL || buffer == NULL || buffer_size == 0) return false;
    const BallCollisionVec3 momentum = total_momentum(state);
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_imported_compound_pair profile=%s frame=%lu first_contact=%d "
        "first_children=%zu/%zu body_contacts=%zu simultaneous=%zu "
        "constraints=%zu raw=%zu merged=%zu retained=%zu dropped=%zu "
        "max_penetration=%.9fm max_linear=%.9fmps max_angular=%.9fradps "
        "momentum=%.9f/%.9f/%.9f first_wa=%.9f/%.9f/%.9f "
        "first_wb=%.9f/%.9f/%.9f energy_initial=%.9fJ energy_max=%.9fJ "
        "energy_step_growth_max=%.9fJ "
        "support_a=%d/%d/%d/%d/%.9f support_b=%d/%d/%d/%d/%.9f candidates=%zu/%zu "
        "sleep=%d sleep_candidates=%zu/%zu quiet_floor=%zu/%zu hold=%zu contained=%d capacity=%zu "
        "first_contact_snapshot=%d point=%.6f/%.6f/%.6f normal=%.6f/%.6f/%.6f "
        "first_depth=%.9f first_impulse=%.9f first_tangent=%.9f "
        "first_correction=%.9f first_closing=%.9f/%.9f first_points=%zu/%zu "
        "support_mode=%d/%d/%d/%d stability=%d/%d/%u/%zu/%zu/%zu/%zu "
        "stability_error=%.9f/%.9f upright=%.9f/%.9f broad_face=%.9f/%.9f "
        "observed_floor=%zu/%zu/%.9f/%.9f/%d/%d;%zu/%zu/%.9f/%.9f/%d/%d "
        "collision_complete=%d completion_frame=%d last_contact=%d separation=%zu collision_hold=%zu "
        "current_v=%.9f/%.9f current_w=%.9f/%.9f "
        "floor_normal=%.6f/%.6f/%.6f;%.6f/%.6f/%.6f "
        "floor_response=%.9f/%.9f/%.9f/%.9f/%.9f/%.9f;"
        "%.9f/%.9f/%.9f/%.9f/%.9f/%.9f "
        "spawn_exact=%d/%zu/%zu spawn_floor=%.9f/%.9f spawn_gap=%.9f/%.9f/%.9f "
        "frame_exact=%d/%zu/%zu/%.9f/%zu/%zu frame_floor=%.9f/%.9f floor_geometry_penetration=%.9f "
        "first_floor=%d contact_before_floor=%d postcondition=%zu active_wrenches=%zu "
        "ccd=%zu/%.9f/%zu/%zu/%zu/%zu/%zu/%zu/%d/%d/%zu/%zu "
        "first_prior_gap=%.9f first_prior_floor=%.9f/%.9f "
        "max_floor_geometry_penetration=%.9f unexpected_exact_overlap=%zu "
        "body_penetration=%.9f/%zu/%zu floor_coincident_body=%.9f/%zu/%d "
        "floor_split=%zu/%.9f body_split=%zu/%zu/%.9f "
        "gravity_support=%zu/%zu/%zu/%zu",
        state->profile_name, state->frame, state->first_wrench_contact_frame,
        state->first_wrench_child_a, state->first_wrench_child_b,
        state->body_body_contact_frames, state->simultaneous_constraint_frames,
        state->latest_world_result.constraints_solved,
        state->latest_world_result.raw_contacts,
        state->latest_world_result.merged_contacts,
        state->latest_world_result.retained_contacts,
        state->latest_world_result.dropped_contacts,
        state->maximum_penetration_m, state->maximum_linear_speed_mps,
        state->maximum_angular_speed_radps,
        momentum.x, momentum.y, momentum.z,
        state->first_angular_velocity_a.x, state->first_angular_velocity_a.y,
        state->first_angular_velocity_a.z,
        state->first_angular_velocity_b.x, state->first_angular_velocity_b.y,
        state->first_angular_velocity_b.z,
        state->initial_mechanical_energy_j, state->maximum_mechanical_energy_j,
        state->maximum_step_energy_growth_j,
        state->support_patch[0].non_collinear ? 1 : 0,
        state->support_patch[0].center_inside ? 1 : 0,
        state->support_patch[0].supporting_face_derived ? 1 : 0,
        state->support_patch[0].temporal_contact_derived ? 1 : 0,
        state->support_patch[0].projected_area_m2,
        state->support_patch[1].non_collinear ? 1 : 0,
        state->support_patch[1].center_inside ? 1 : 0,
        state->support_patch[1].supporting_face_derived ? 1 : 0,
        state->support_patch[1].temporal_contact_derived ? 1 : 0,
        state->support_patch[1].projected_area_m2,
        state->latest_world_result.tested_child_pairs,
        state->latest_world_result.possible_child_pairs,
        state->both_sleeping ? 1 : 0,
        state->support_candidate_frames[0], state->support_candidate_frames[1],
        state->quiet_floor_contact_frames[0],
        state->quiet_floor_contact_frames[1],
        state->sleeping_hold_frames, state->room_contained ? 1 : 0,
        state->contact_capacity_pressure_frames,
        state->first_contact_snapshot_valid ? 1 : 0,
        state->first_contact_point_m.x, state->first_contact_point_m.y,
        state->first_contact_point_m.z,
        state->first_contact_normal_from_a_to_b.x,
        state->first_contact_normal_from_a_to_b.y,
        state->first_contact_normal_from_a_to_b.z,
        state->first_contact_penetration_m,
        state->first_contact_impulse_kg_mps,
        state->first_contact_tangent_impulse_kg_mps,
        state->first_contact_correction_m,
        state->first_contact_closing_speed_before_mps,
        state->first_contact_closing_speed_after_mps,
        state->first_contact_raw_points,
        state->first_contact_retained_points,
        state->direct_floor_support[0] ? 1 : 0,
        state->pair_support[0] ? 1 : 0,
        state->direct_floor_support[1] ? 1 : 0,
        state->pair_support[1] ? 1 : 0,
        state->stability_challenge_active ? 1 : 0,
        state->stability_challenge_passed ? 1 : 0,
        state->stability_challenge_body_mask,
        state->stability_challenge_frames,
        state->stability_challenge_attempts,
        state->stability_challenge_failures,
        state->edge_escape_successes,
        state->stability_final_position_error_m,
        state->stability_final_orientation_error_rad,
        state->long_axis_up_alignment[0],
        state->long_axis_up_alignment[1],
        state->broad_face_up_alignment[0],
        state->broad_face_up_alignment[1],
        state->observed_floor_patch[0].point_count,
        state->observed_floor_patch[0].hull_point_count,
        state->observed_floor_patch[0].projected_area_m2,
        state->observed_floor_patch[0].center_margin_m,
        state->observed_floor_patch[0].non_collinear ? 1 : 0,
        state->observed_floor_patch[0].center_inside ? 1 : 0,
        state->observed_floor_patch[1].point_count,
        state->observed_floor_patch[1].hull_point_count,
        state->observed_floor_patch[1].projected_area_m2,
        state->observed_floor_patch[1].center_margin_m,
        state->observed_floor_patch[1].non_collinear ? 1 : 0,
        state->observed_floor_patch[1].center_inside ? 1 : 0,
        state->collision_complete ? 1 : 0,
        state->collision_completion_frame,
        state->last_wrench_contact_frame,
        state->wrench_separation_frames,
        state->collision_hold_frames,
        ball_collision_geometry_vec3_length(
            state->bodies[0].body.velocity_mps),
        ball_collision_geometry_vec3_length(
            state->bodies[1].body.velocity_mps),
        ball_collision_geometry_vec3_length(
            state->bodies[0].body.angular_velocity_radps),
        ball_collision_geometry_vec3_length(
            state->bodies[1].body.angular_velocity_radps),
        state->current_floor_normal[0].x,
        state->current_floor_normal[0].y,
        state->current_floor_normal[0].z,
        state->current_floor_normal[1].x,
        state->current_floor_normal[1].y,
        state->current_floor_normal[1].z,
        state->current_floor_penetration_m[0],
        state->current_floor_impulse_kg_mps[0],
        state->current_floor_tangent_impulse_kg_mps[0],
        state->current_floor_correction_m[0],
        state->current_floor_closing_before_mps[0],
        state->current_floor_closing_after_mps[0],
        state->current_floor_penetration_m[1],
        state->current_floor_impulse_kg_mps[1],
        state->current_floor_tangent_impulse_kg_mps[1],
        state->current_floor_correction_m[1],
        state->current_floor_closing_before_mps[1],
        state->current_floor_closing_after_mps[1],
        state->spawn_evidence.exact_pair_separated ? 1 : 0,
        state->spawn_evidence.exact_touching_child_pairs,
        state->spawn_evidence.exact_overlapping_child_pairs,
        state->spawn_evidence.floor_clearance_m[0],
        state->spawn_evidence.floor_clearance_m[1],
        state->spawn_evidence.aabb_axis_gap_m[0],
        state->spawn_evidence.aabb_axis_gap_m[1],
        state->spawn_evidence.aabb_axis_gap_m[2],
        state->frame_evidence.exact_pair_separated ? 1 : 0,
        state->frame_evidence.exact_touching_child_pairs,
        state->frame_evidence.exact_overlapping_child_pairs,
        state->frame_evidence.maximum_body_penetration_m,
        state->frame_evidence.deepest_overlapping_child_a,
        state->frame_evidence.deepest_overlapping_child_b,
        state->frame_evidence.floor_clearance_m[0],
        state->frame_evidence.floor_clearance_m[1],
        state->frame_evidence.maximum_floor_penetration_m,
        state->first_floor_contact_frame,
        state->first_contact_before_floor ? 1 : 0,
        state->postcondition_challenge_frames,
        state->active_wrench_count,
        state->ccd_limited_substeps,
        state->earliest_ccd_fraction,
        state->latest_ccd.compound_casts,
        state->latest_ccd.child_casts,
        state->ccd_persistent_body_skips,
        state->ccd_stationary_body_skips,
        state->ccd_body_cast_failures,
        state->ccd_persistent_floor_skips,
        state->latest_ccd.body_a_id,
        state->latest_ccd.body_b_id,
        state->latest_ccd.child_a,
        state->latest_ccd.child_b,
        state->first_contact_prior_aabb_gap_m,
        state->first_contact_prior_floor_clearance_m[0],
        state->first_contact_prior_floor_clearance_m[1],
        state->maximum_geometric_floor_penetration_m,
        state->unexpected_exact_overlap_frames,
        state->maximum_exact_body_penetration_m,
        state->deepest_body_overlap_child_a,
        state->deepest_body_overlap_child_b,
        state->maximum_floor_coincident_body_penetration_m,
        state->floor_coincident_body_overlap_frames,
        state->first_floor_coincident_body_overlap_frame,
        state->exact_floor_split_corrections,
        state->maximum_exact_floor_split_correction_m,
        state->split_refresh_passes,
        state->split_corrections,
        state->maximum_split_correction_m,
        state->support_face_manifold_refreshes,
        state->support_boundary_manifold_refreshes,
        state->support_point_manifold_refreshes,
        state->support_edge_manifold_refreshes);
    return written >= 0 && (size_t)written < buffer_size;
}

void ball_rigid3d_imported_compound_pair_lab_free(
    BallRigid3DImportedCompoundPairLabState* state) {
    if (state == NULL) return;
    for (size_t i = 0; i < 3; ++i) {
        ball_collision_compound_asset_3d_free(&state->room_compound[i]);
        ball_collision_convex_asset_3d_free(&state->room_convex[i]);
    }
    ball_collision_vhacd_runtime_asset_3d_free(&state->wrench_asset);
    memset(state, 0, sizeof(*state));
}
