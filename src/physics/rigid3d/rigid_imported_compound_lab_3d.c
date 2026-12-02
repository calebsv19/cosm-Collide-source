#include "physics/rigid3d/rigid_imported_compound_lab_3d.h"

#include "physics/collision3d/collision_convex_broadphase_3d.h"
#include "physics/collision3d/collision_decomposition_sidecar_3d.h"
#include "physics/rigid3d/rigid_compound_candidates_3d.h"
#include "physics/rigid3d/rigid_coordinate_frame_3d.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum {
    IMPORTED_COMPOUND_SLEEP_CANDIDATE_FRAMES = 45,
    IMPORTED_COMPOUND_VELOCITY_ITERATIONS = 24,
};

static const double IMPORTED_COMPOUND_RESTITUTION_THRESHOLD_MPS = 0.50;
static const double IMPORTED_COMPOUND_SLEEP_LINEAR_MPS = 0.040;
static const double IMPORTED_COMPOUND_SLEEP_ANGULAR_RADPS = 0.060;
static const double IMPORTED_COMPOUND_MINIMUM_SUPPORT_SPAN_M = 0.10;
static const double IMPORTED_COMPOUND_SUPPORT_POINT_EPSILON_M = 1.0e-5;
static const double IMPORTED_COMPOUND_MINIMUM_SUPPORT_AREA_M2 = 1.0e-4;
static const double IMPORTED_COMPOUND_SUPPORT_CONTAINMENT_TOLERANCE_M = 0.005;
static const double IMPORTED_COMPOUND_CORRECTION_GRAVITY_STEPS = 2.0;

static const char* const kZUpSuffix = "_z_up_v2";

static const BallRigid3DImportedCompoundProfile* resolve_profile(
    const char* name, bool* out_z_up) {
    const BallRigid3DImportedCompoundProfile* direct =
        ball_rigid3d_imported_compound_profile_find(name);
    if (direct != NULL) {
        if (out_z_up != NULL) *out_z_up = false;
        return direct;
    }
    if (name == NULL) return NULL;
    const size_t name_length = strlen(name);
    const size_t suffix_length = strlen(kZUpSuffix);
    if (name_length <= suffix_length ||
        strcmp(name + name_length - suffix_length, kZUpSuffix) != 0)
        return NULL;
    char legacy_name[96];
    const size_t stem_length = name_length - suffix_length;
    if (stem_length + strlen("_v1") + 1 > sizeof(legacy_name)) return NULL;
    memcpy(legacy_name, name, stem_length);
    memcpy(legacy_name + stem_length, "_v1", strlen("_v1") + 1);
    const BallRigid3DImportedCompoundProfile* legacy =
        ball_rigid3d_imported_compound_profile_find(legacy_name);
    if (legacy != NULL && out_z_up != NULL) *out_z_up = true;
    return legacy;
}

bool ball_rigid3d_imported_compound_lab_profile(const char* name) {
    return resolve_profile(name, NULL) != NULL;
}

static BallCollisionQuat3D quat_multiply(
    BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w,
    };
}

static BallCollisionQuat3D quat_conjugate(BallCollisionQuat3D value) {
    return (BallCollisionQuat3D){value.w, -value.x, -value.y, -value.z};
}

static BallCollisionQuat3D quat_axis_angle(BallCollisionVec3 axis, double angle) {
    BallCollisionVec3 normalized;
    if (!ball_collision_geometry_vec3_normalize(axis, &normalized))
        return ball_collision_quat3d_identity();
    const double half = angle * 0.5;
    const double scale = sin(half);
    return (BallCollisionQuat3D){
        cos(half), normalized.x * scale, normalized.y * scale, normalized.z * scale};
}

static BallCollisionVec3 quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = {q.x, q.y, q.z};
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u, uv);
    return ball_collision_geometry_vec3_add(
        v, ball_collision_geometry_vec3_add(
            ball_collision_geometry_vec3_scale(uv, 2.0 * q.w),
            ball_collision_geometry_vec3_scale(uuv, 2.0)));
}

static double body_minimum_world_support(
    const BallRigid3DCompoundBody* body, BallCollisionVec3 support_up) {
    double minimum = INFINITY;
    for (size_t child_index = 0u; child_index < body->compound->child_count; ++child_index) {
        const BallCollisionCompoundChild3D* child = &body->compound->children[child_index];
        const BallCollisionVec3 child_offset = ball_collision_geometry_vec3_sub(
            child->local_position_m, body->compound->local_center_of_mass_m);
        for (size_t vertex_index = 0u; vertex_index < child->asset->vertex_count;
             ++vertex_index) {
            const BallCollisionVec3 local = ball_collision_geometry_vec3_add(
                child_offset,
                quat_rotate(child->local_orientation,
                            child->asset->local_vertices[vertex_index]));
            const BallCollisionVec3 world = ball_collision_geometry_vec3_add(
                body->body.position_m,
                quat_rotate(body->body.orientation, local));
            minimum = fmin(minimum,
                ball_collision_geometry_vec3_dot(world, support_up));
        }
    }
    return minimum;
}

static bool map_decomposition_z_up(
    BallCollisionConvexDecomposition3D* decomposition) {
    return decomposition &&
        ball_rigid_coordinate_y_up_to_z_up_owned_compound_3d_in_place(
            decomposition->parts, decomposition->part_count,
            &decomposition->compound);
}

static int mapped_axis_z_up(int axis) {
    return axis == 0 ? 0 : axis == 1 ? 2 : 1;
}

static BallRigid3DImportedCompoundProfile map_profile_z_up(
    const BallRigid3DImportedCompoundProfile* source, const char* name) {
    BallRigid3DImportedCompoundProfile mapped = *source;
    mapped.name = name;
    mapped.position_m = ball_rigid_coordinate_y_up_to_z_up_vec_3d(
        source->position_m);
    mapped.velocity_mps = ball_rigid_coordinate_y_up_to_z_up_vec_3d(
        source->velocity_mps);
    mapped.angular_velocity_radps =
        ball_rigid_coordinate_y_up_to_z_up_vec_3d(
            source->angular_velocity_radps);
    mapped.static_position_m = ball_rigid_coordinate_y_up_to_z_up_vec_3d(
        source->static_position_m);
    mapped.initial_rotation_axis = ball_rigid_coordinate_y_up_to_z_up_vec_3d(
        source->initial_rotation_axis);
    mapped.initial_tilt_axis = ball_rigid_coordinate_y_up_to_z_up_vec_3d(
        source->initial_tilt_axis);
    mapped.framing_target_m = ball_rigid_coordinate_y_up_to_z_up_vec_3d(
        source->framing_target_m);
    mapped.framing_padding_y_m = source->framing_padding_z_m;
    mapped.framing_padding_z_m = source->framing_padding_y_m;
    mapped.intended_angular_axis = mapped_axis_z_up(
        source->intended_angular_axis);
    if (source->intended_angular_axis == 2)
        mapped.expected_first_angular_sign =
            -source->expected_first_angular_sign;
    return mapped;
}

static bool load_asset(const char* file, BallCollisionConvexDecomposition3D* out) {
    char path[1024];
    const char* root = getenv("BALL_BOUNCE_SIM_RESOURCE_ROOT");
    if (root != NULL && root[0] != '\0')
        snprintf(path, sizeof(path), "%s/collision3d/low_poly_stl/compiled/%s", root, file);
    else
        snprintf(path, sizeof(path), "assets/collision3d/low_poly_stl/compiled/%s", file);
    if (ball_collision_decomposition_sidecar_3d_read(path, out)) return true;
    fprintf(stderr, "Imported compound asset load failed: %s\n", path);
    return false;
}

static bool configure(BallRigid3DImportedCompoundLabState* state) {
    const BallRigid3DImportedCompoundProfile* selected = state->profile;
    if (selected == NULL) return false;
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(
        selected->restitution, selected->friction);
    BallCollisionVec3 dynamic_position = selected->position_m;
    if (strcmp(state->source_profile->name, "stl_arch_passage_v1") == 0) {
        if (state->native_z_up)
            dynamic_position.z = -0.2 -
                state->static_asset.compound.local_center_of_mass_m.z;
        else
            dynamic_position.y = -0.2 -
                state->static_asset.compound.local_center_of_mass_m.y;
    }
    if (!ball_rigid3d_compound_body_init_dynamic(
            &state->dynamic_body, 3601, &state->dynamic_asset.compound,
            dynamic_position, selected->velocity_mps, 2.0, material) ||
        !ball_rigid3d_compound_body_init_static(
            &state->static_body, 3602, &state->static_asset.compound,
            selected->static_position_m, ball_collision_quat3d_identity(), material)) return false;
    const BallCollisionQuat3D planar_orientation = quat_axis_angle(
        selected->initial_rotation_axis, selected->initial_rotation_rad);
    const BallCollisionQuat3D intended_orientation = quat_multiply(
        quat_axis_angle(selected->initial_tilt_axis, selected->initial_tilt_rad),
        planar_orientation);
    state->dynamic_body.body.orientation = selected->restore_dynamic_authoring_frame
        ? quat_multiply(intended_orientation, quat_conjugate(
              state->dynamic_asset.compound.children[0].local_orientation))
        : intended_orientation;
    if (selected->restore_static_authoring_frame) {
        state->static_body.body.orientation = quat_conjugate(
            state->static_asset.compound.children[0].local_orientation);
        const BallCollisionVec3 principal_offset = quat_rotate(
            state->static_body.body.orientation,
            state->static_asset.compound.children[0].local_position_m);
        state->static_body.body.position_m = ball_collision_geometry_vec3_sub(
            selected->static_position_m, principal_offset);
    }
    if (selected->initial_clearance_m >= 0.0) {
        const BallCollisionVec3 support_up = state->native_z_up
            ? ball_collision_vec3(0.0, 0.0, 1.0)
            : ball_collision_vec3(0.0, 1.0, 0.0);
        const double minimum = body_minimum_world_support(
            &state->dynamic_body, support_up);
        state->dynamic_body.body.position_m =
            ball_collision_geometry_vec3_add(
                state->dynamic_body.body.position_m,
                ball_collision_geometry_vec3_scale(support_up,
                    selected->static_support_height_m +
                    selected->initial_clearance_m - minimum));
    }
    state->dynamic_body.body.angular_velocity_radps = selected->angular_velocity_radps;
    if (selected->constrain_motion_plane &&
        !ball_rigid3d_motion_plane_constraint_init(
            &state->motion_plane_constraint,
            selected->motion_plane == BALL_RIGID3D_IMPORTED_COMPOUND_MOTION_PLANE_XY
                ? state->native_z_up ? BALL_RIGID3D_MOTION_PLANE_XZ
                                     : BALL_RIGID3D_MOTION_PLANE_XY
                : BALL_RIGID3D_MOTION_PLANE_YZ,
            &state->dynamic_body.body)) return false;
    ball_rigid3d_contact_cache_init(&state->contact_cache);
    ball_rigid3d_imported_compound_diagnostics_reset(
        &state->diagnostics, &state->dynamic_body.body, state->gravity_mps2);
    ball_rigid3d_imported_compound_semantics_reset(
        &state->semantics, selected, &state->dynamic_body.body);
    state->sleep_frame = -1;
    state->first_sleep_candidate_frame = -1;
    return true;
}

bool ball_rigid3d_imported_compound_lab_init(
    const char* name,
    BallRigid3DImportedCompoundLabState* out) {
    bool native_z_up = false;
    const BallRigid3DImportedCompoundProfile* selected =
        resolve_profile(name, &native_z_up);
    if (selected == NULL || out == NULL) return false;
    BallRigid3DImportedCompoundLabState state = {0};
    state.profile_name = native_z_up ? name : selected->name;
    state.title = selected->title;
    state.coordinate_system = native_z_up ? BALL_RIGID_COORDINATE_SYSTEM_3D
        : "right_handed_y_up_meters_legacy_v1";
    state.native_z_up = native_z_up;
    state.source_profile = selected;
    state.effective_profile = native_z_up
        ? map_profile_z_up(selected, name) : *selected;
    state.profile = &state.effective_profile;
    state.dt_s = 1.0/240.0;
    state.loop_frame_limit = selected->frame_limit;
    state.gravity_enabled = selected->gravity_enabled;
    state.expected_contact = selected->expected_contact;
    state.gravity_mps2 = native_z_up
        ? (BallCollisionVec3){0, 0, -7.0}
        : (BallCollisionVec3){0, -7.0, 0};
    ball_collision_convex_decomposition_3d_init(&state.dynamic_asset);
    ball_collision_convex_decomposition_3d_init(&state.static_asset);
    if (!load_asset(selected->dynamic_file, &state.dynamic_asset) ||
        !load_asset(selected->static_file, &state.static_asset)) {
        ball_rigid3d_imported_compound_lab_free(&state);
        return false;
    }
    *out = state;
    out->profile = &out->effective_profile;
    if (native_z_up &&
        (!map_decomposition_z_up(&out->dynamic_asset) ||
         !map_decomposition_z_up(&out->static_asset))) {
        ball_rigid3d_imported_compound_lab_free(out);
        return false;
    }
    if (!configure(out)) {
        ball_rigid3d_imported_compound_lab_free(out);
        return false;
    }
    return true;
}

bool ball_rigid3d_imported_compound_lab_reset(BallRigid3DImportedCompoundLabState* state) {
    if (state == NULL || state->profile == NULL) return false;
    state->frame = 0;
    state->candidate_pairs_last = 0;
    state->contacts_last = 0;
    state->contact_frames = 0;
    state->solver_responses = 0;
    state->maximum_penetration_m = 0.0;
    state->latest_manifold = (BallConvexSupportManifold3D){0};
    state->latest_contacts = (BallRigidCompoundContactSet3D){0};
    state->latest_manifold_adapter = (BallRigid3DCompoundManifoldAdapterResult){0};
    state->latest_solver_result = (BallRigid3DConvexManifoldSolverResult){0};
    state->latest_support_patch = (BallRigid3DSupportPatch){0};
    state->maximum_support_patch_area_m2 = 0.0;
    state->full3d_support_patch_frames = 0u;
    state->contact_signature_changes = 0;
    state->consecutive_contact_frames = 0;
    state->maximum_consecutive_contact_frames = 0;
    state->sleep_candidate_frames = 0;
    state->maximum_sleep_candidate_frames = 0;
    state->sleep_candidate_resets = 0;
    state->contact_signature = 0;
    state->contact_signature_initialized = false;
    state->sleeping = false;
    return configure(state);
}

bool ball_rigid3d_imported_compound_lab_should_loop_reset(
    const BallRigid3DImportedCompoundLabState* state) {
    return state != NULL && state->profile != NULL &&
        state->profile->allow_loop_reset &&
        state->frame >= state->loop_frame_limit &&
        !state->sleeping;
}

static unsigned long manifold_signature(const BallConvexSupportManifold3D* manifold) {
    unsigned long signature = (unsigned long)manifold->point_count;
    for (int i = 0; i < manifold->point_count; ++i)
        signature = signature * 16777619UL ^ (unsigned long)manifold->points[i].feature_id;
    return signature;
}

static void update_contact_run(BallRigid3DImportedCompoundLabState* state, bool contacted) {
    if (!contacted) {
        state->consecutive_contact_frames = 0;
        return;
    }
    ++state->contact_frames;
    ++state->consecutive_contact_frames;
    if (state->consecutive_contact_frames > state->maximum_consecutive_contact_frames)
        state->maximum_consecutive_contact_frames = state->consecutive_contact_frames;
}

static void update_sleep(BallRigid3DImportedCompoundLabState* state, bool supported) {
    BallRigidBody3D* body = &state->dynamic_body.body;
    const double linear_speed = ball_collision_geometry_vec3_length(body->velocity_mps);
    const double angular_speed = ball_collision_geometry_vec3_length(body->angular_velocity_radps);
    state->latest_support_patch = (BallRigid3DSupportPatch){0};
    const bool patch_analyzed = supported &&
        ball_rigid3d_support_patch_analyze(
            &state->latest_manifold, body->position_m,
            IMPORTED_COMPOUND_SUPPORT_POINT_EPSILON_M,
            IMPORTED_COMPOUND_MINIMUM_SUPPORT_AREA_M2,
            IMPORTED_COMPOUND_SUPPORT_CONTAINMENT_TOLERANCE_M,
            &state->latest_support_patch);
    if (patch_analyzed) {
        state->maximum_support_patch_area_m2 = fmax(
            state->maximum_support_patch_area_m2,
            state->latest_support_patch.projected_area_m2);
        if (state->latest_support_patch.non_collinear &&
            state->latest_support_patch.center_inside) {
            ++state->full3d_support_patch_frames;
        }
    }
    const bool support_geometry = state->profile->require_non_collinear_support_patch
        ? patch_analyzed && state->latest_support_patch.non_collinear &&
            state->latest_support_patch.center_inside
        : state->latest_manifold.point_count >= 2 &&
            state->latest_manifold_adapter.support_span_m >=
                IMPORTED_COMPOUND_MINIMUM_SUPPORT_SPAN_M;
    const bool eligible = supported && support_geometry &&
        linear_speed <= IMPORTED_COMPOUND_SLEEP_LINEAR_MPS &&
        angular_speed <= IMPORTED_COMPOUND_SLEEP_ANGULAR_RADPS;
    const bool quiet = linear_speed <= IMPORTED_COMPOUND_SLEEP_LINEAR_MPS &&
        angular_speed <= IMPORTED_COMPOUND_SLEEP_ANGULAR_RADPS;
    if (!supported || !quiet) {
        if (state->sleep_candidate_frames > 0) ++state->sleep_candidate_resets;
        state->sleep_candidate_frames = 0;
        return;
    }
    if (!eligible) {
        if (state->sleep_candidate_frames > 0) --state->sleep_candidate_frames;
        return;
    }
    if (state->sleep_candidate_frames == 0 && state->first_sleep_candidate_frame < 0)
        state->first_sleep_candidate_frame = state->frame;
    ++state->sleep_candidate_frames;
    if (state->sleep_candidate_frames > state->maximum_sleep_candidate_frames)
        state->maximum_sleep_candidate_frames = state->sleep_candidate_frames;
    if (state->sleep_candidate_frames < IMPORTED_COMPOUND_SLEEP_CANDIDATE_FRAMES) return;
    body->velocity_mps = ball_collision_vec3(0.0, 0.0, 0.0);
    body->angular_velocity_radps = ball_collision_vec3(0.0, 0.0, 0.0);
    state->sleeping = true;
    state->sleep_frame = state->frame;
}

static void apply_contact_damping(BallRigid3DImportedCompoundLabState* state) {
    BallRigidBody3D* body = &state->dynamic_body.body;
    BallCollisionVec3 normal;
    if (state->latest_manifold.point_count <= 0 ||
        !ball_collision_geometry_vec3_normalize(
            state->latest_manifold.normal_from_a_to_b, &normal)) return;
    const double energy_before =
        ball_rigid3d_imported_compound_kinetic_energy_j(body);
    const double normal_speed = ball_collision_geometry_vec3_dot(
        body->velocity_mps, normal);
    const BallCollisionVec3 normal_velocity =
        ball_collision_geometry_vec3_scale(normal, normal_speed);
    const BallCollisionVec3 tangent_velocity =
        ball_collision_geometry_vec3_sub(body->velocity_mps, normal_velocity);
    const double tangent_decay = exp(
        -state->profile->contact_tangent_damping_per_s * state->dt_s);
    const double angular_decay = exp(
        -state->profile->contact_angular_damping_per_s * state->dt_s);
    body->velocity_mps = ball_collision_geometry_vec3_add(
        normal_velocity,
        ball_collision_geometry_vec3_scale(tangent_velocity, tangent_decay));
    body->angular_velocity_radps = ball_collision_geometry_vec3_scale(
        body->angular_velocity_radps, angular_decay);
    const double energy_after =
        ball_rigid3d_imported_compound_kinetic_energy_j(body);
    const double removed = fmax(0.0, energy_before - energy_after);
    if (removed > 1.0e-12) {
        ++state->diagnostics.contact_damping_frames;
        state->diagnostics.contact_damping_energy_removed_j += removed;
    }
}

bool ball_rigid3d_imported_compound_lab_step(BallRigid3DImportedCompoundLabState* state) {
    if (state == NULL ||
        !ball_rigid3d_compound_body_validate(&state->dynamic_body) ||
        !ball_rigid3d_compound_body_validate(&state->static_body)) {
        fprintf(stderr, "compound lab invalid body frame=%d\n", state != NULL ? state->frame : -1);
        return false;
    }
    BallRigidBody3D* body = &state->dynamic_body.body;
    if (state->sleeping) {
        ball_rigid3d_imported_compound_semantics_hold(&state->semantics);
        return true;
    }

    if (state->gravity_enabled)
        body->velocity_mps = ball_collision_geometry_vec3_add(
            body->velocity_mps,
            ball_collision_geometry_vec3_scale(state->gravity_mps2, state->dt_s));
    body->position_m = ball_collision_geometry_vec3_add(
        body->position_m,
        ball_collision_geometry_vec3_scale(body->velocity_mps, state->dt_s));
    if (!ball_rigid_body_integrate_orientation_3d(body, state->dt_s)) {
        fprintf(stderr, "compound lab orientation failure frame=%d\n", state->frame);
        return false;
    }
    if (state->profile->constrain_motion_plane &&
        !ball_rigid3d_motion_plane_constraint_apply(
            &state->motion_plane_constraint, body)) return false;

    BallRigidCompoundCandidateSet3D candidates;
    if (!ball_rigid3d_compound_candidates_3d(
            &state->dynamic_body, &state->static_body, 0.002, &candidates)) {
        fprintf(stderr, "compound lab candidate failure frame=%d\n", state->frame);
        return false;
    }
    BallRigidCompoundContactSet3D contacts;
    if (!ball_rigid3d_compound_contacts_3d(
            &state->dynamic_body, &state->static_body, &candidates, &contacts)) {
        fprintf(stderr, "compound lab contact failure frame=%d candidates=%zu\n",
            state->frame, candidates.pair_count);
        return false;
    }
    state->candidate_pairs_last = candidates.pair_count;
    state->contacts_last = contacts.contact_count;
    state->latest_contacts = contacts;
    state->latest_manifold = (BallConvexSupportManifold3D){0};
    state->latest_manifold_adapter = (BallRigid3DCompoundManifoldAdapterResult){0};
    state->latest_solver_result = (BallRigid3DConvexManifoldSolverResult){0};
    bool contacted = contacts.contact_count > 0;
    update_contact_run(state, contacted);

    for (size_t i = 0; i < contacts.contact_count; ++i)
        state->maximum_penetration_m = fmax(
            state->maximum_penetration_m, contacts.contacts[i].penetration_depth_m);
    if (contacted) {
        if (!ball_rigid3d_compound_contacts_to_manifold(
                &contacts, 0.90, &state->latest_manifold,
                &state->latest_manifold_adapter)) {
            fprintf(stderr, "compound lab manifold adapter failure frame=%d contacts=%zu\n",
                state->frame, contacts.contact_count);
            return false;
        }
        const unsigned long signature = manifold_signature(&state->latest_manifold);
        if (state->contact_signature_initialized && signature != state->contact_signature)
            ++state->contact_signature_changes;
        state->contact_signature_initialized = true;
        state->contact_signature = signature;

        BallRigid3DConvexManifoldSolverConfig config =
            ball_rigid3d_convex_manifold_solver_default_config();
        config.velocity_iterations = IMPORTED_COMPOUND_VELOCITY_ITERATIONS;
        config.restitution = fmax(
            body->material.restitution, state->static_body.body.material.restitution);
        config.restitution_velocity_threshold_mps =
            IMPORTED_COMPOUND_RESTITUTION_THRESHOLD_MPS;
        config.enable_friction = true;
        config.friction_coefficient = sqrt(
            body->material.friction * state->static_body.body.material.friction);
        config.position_slop_m = 0.001;
        config.position_correction_fraction = 0.20;
        /* Bound geometric correction to two fixed-step gravity drifts. Larger
         * teleports were the measured source of late cube potential-energy
         * injection (2 kg * 7 m/s^2 * 0.005 m ~= 0.07 J per step). */
        config.max_position_correction_m =
            IMPORTED_COMPOUND_CORRECTION_GRAVITY_STEPS *
            ball_collision_geometry_vec3_length(state->gravity_mps2) *
            state->dt_s * state->dt_s;
        if (!ball_rigid3d_solve_convex_manifold(
                body, &state->static_body.body, &state->latest_manifold,
                &state->contact_cache, (unsigned long)state->frame, &config,
                &state->latest_solver_result)) {
            fprintf(stderr, "compound lab persistent solver failure frame=%d contacts=%zu\n",
                state->frame, contacts.contact_count);
            return false;
        }
        if (state->latest_solver_result.response_applied ||
            state->latest_solver_result.correction_applied) ++state->solver_responses;
        apply_contact_damping(state);
    } else if (!ball_rigid3d_contact_cache_advance(
                   &state->contact_cache, (unsigned long)state->frame)) {
        return false;
    }

    if (state->profile->constrain_motion_plane &&
        !ball_rigid3d_motion_plane_constraint_apply(
            &state->motion_plane_constraint, body)) return false;

    update_sleep(state, contacted);
    ball_rigid3d_imported_compound_diagnostics_sample(
        &state->diagnostics, body, state->gravity_mps2, state->frame,
        state->loop_frame_limit*3/4,
        state->latest_manifold.point_count,
        state->latest_manifold_adapter.support_span_m,
        contacted ? &state->latest_solver_result : NULL,
        &state->contact_cache);
    ball_rigid3d_imported_compound_semantics_sample(
        &state->semantics, state->profile, body,
        contacted ? &state->latest_contacts : NULL,
        state->frame, state->dt_s, state->native_z_up);
    ++state->frame;
    return ball_rigid3d_compound_body_validate(&state->dynamic_body);
}

bool ball_rigid3d_imported_compound_lab_diagnostics_write(
    const BallRigid3DImportedCompoundLabState* state,
    char* buffer,
    size_t buffer_size) {
    if (state == NULL || buffer == NULL || buffer_size == 0) return false;
    const BallRigid3DImportedCompoundDiagnostics* d = &state->diagnostics;
    const int written = snprintf(buffer, buffer_size,
        "rigid3d_imported_compound_r1 profile=%s frame=%d contacts=%zu contact_frames=%zu "
        "max_run=%zu manifold_frames=%zu multi_point=%zu max_points=%zu support_span=%.6fm "
        "support_points=%zu support_hull=%zu support_area=%.9fm2 support_area_max=%.9fm2 "
        "support_margin=%.6fm support_non_collinear=%d support_center_inside=%d support_frames=%zu "
        "warm_frames=%zu friction_frames=%zu stick=%zu slide=%zu clamped=%zu "
        "cache_exact=%zu cache_anchor=%zu cache_new=%zu normal_resets=%zu signature_changes=%zu "
        "energy_initial=%.9fJ energy_current=%.9fJ energy_min=%.9fJ energy_max=%.9fJ "
        "max_step_growth=%.9fJ growth_frames=%zu kinetic=%.9fJ peak_kinetic=%.9fJ "
        "linear=%.9fmps peak_linear=%.9fmps angular=%.9fradps peak_angular=%.9fradps "
        "late_peak_angular=%.9fradps correction_frames=%zu correction_total=%.9fm "
        "correction_max=%.9fm damping_frames=%zu damping_removed=%.9fJ "
        "solver_iterations=%d sleep_candidates=%zu sleep_max=%zu "
        "sleep_resets=%zu first_sleep_candidate=%d sleeping=%d sleep_frame=%d "
        "first_contact=%d first_dynamic_child=%zu first_static_child=%zu off_com=%.6fm "
        "first_axis_w=%.6fradps expected_child=%d expected_sign=%d "
        "dynamic_children=%zu static_children=%zu direction_changes=%d rocking_peaks=%zu "
        "axis_peak=%.6fradps out_plane_peak=%.6fradps out_plane_rotation=%.6frad "
        "z_forward=%.6fm z_backward_step=%.6fm z_net=%.6fm sleeping_hold=%zu "
        "plane_constraint=%d constraint_steps=%zu rejected_linear_peak=%.6fmps "
        "rejected_angular_peak=%.6fradps rejected_linear_sum=%.6f "
        "rejected_angular_sum=%.6f rocking_peak_values=%.6f/%.6f/%.6f/%.6f",
        state->profile_name, state->frame, state->contacts_last, state->contact_frames,
        state->maximum_consecutive_contact_frames, d->manifold_frames,
        d->multi_point_manifold_frames, d->maximum_manifold_points,
        d->maximum_support_span_m,
        state->latest_support_patch.unique_point_count,
        state->latest_support_patch.hull_point_count,
        state->latest_support_patch.projected_area_m2,
        state->maximum_support_patch_area_m2,
        state->latest_support_patch.center_margin_m,
        state->latest_support_patch.non_collinear ? 1 : 0,
        state->latest_support_patch.center_inside ? 1 : 0,
        state->full3d_support_patch_frames,
        d->warm_started_frames, d->friction_frames,
        d->sticking_points, d->sliding_points, d->friction_clamped_points,
        d->exact_cache_matches, d->anchor_cache_matches, d->new_cache_points,
        d->normal_resets, state->contact_signature_changes,
        d->initial_mechanical_energy_j, d->current_mechanical_energy_j,
        d->minimum_mechanical_energy_j, d->maximum_mechanical_energy_j,
        d->maximum_step_energy_growth_j, d->energy_growth_frames,
        d->current_kinetic_energy_j, d->peak_kinetic_energy_j,
        d->current_linear_speed_mps, d->peak_linear_speed_mps,
        d->current_angular_speed_radps, d->peak_angular_speed_radps,
        d->late_peak_angular_speed_radps, d->position_correction_frames,
        d->cumulative_position_correction_m, d->maximum_position_correction_m,
        d->contact_damping_frames, d->contact_damping_energy_removed_j,
        IMPORTED_COMPOUND_VELOCITY_ITERATIONS, state->sleep_candidate_frames,
        state->maximum_sleep_candidate_frames, state->sleep_candidate_resets,
        state->first_sleep_candidate_frame, state->sleeping ? 1 : 0,
        state->sleep_frame,
        state->semantics.first_contact_frame,
        state->semantics.first_dynamic_child,
        state->semantics.first_static_child,
        state->semantics.first_contact_off_com_m,
        state->semantics.first_contact_angular_component_radps,
        state->semantics.first_contact_expected_child ? 1 : 0,
        state->semantics.first_contact_expected_angular_sign ? 1 : 0,
        state->semantics.distinct_dynamic_children_contacted,
        state->semantics.distinct_static_children_contacted,
        state->semantics.angular_direction_changes,
        state->semantics.rocking_peak_count,
        state->semantics.peak_intended_angular_radps,
        state->semantics.peak_out_of_plane_angular_radps,
        state->semantics.cumulative_out_of_plane_rotation_rad,
        state->semantics.maximum_forward_z_progress_m,
        state->semantics.maximum_backward_z_step_m,
        state->semantics.net_z_progress_m,
        state->semantics.sleeping_hold_steps,
        state->profile->constrain_motion_plane ? 1 : 0,
        state->motion_plane_constraint.correction_steps,
        state->motion_plane_constraint.peak_rejected_linear_mps,
        state->motion_plane_constraint.peak_rejected_angular_radps,
        state->motion_plane_constraint.cumulative_rejected_linear_mps,
        state->motion_plane_constraint.cumulative_rejected_angular_radps,
        state->semantics.rocking_peak_radps[0],
        state->semantics.rocking_peak_radps[1],
        state->semantics.rocking_peak_radps[2],
        state->semantics.rocking_peak_radps[3]);
    return written >= 0 && (size_t)written < buffer_size;
}

void ball_rigid3d_imported_compound_lab_free(BallRigid3DImportedCompoundLabState* state) {
    if (state == NULL) return;
    ball_collision_convex_decomposition_3d_free(&state->dynamic_asset);
    ball_collision_convex_decomposition_3d_free(&state->static_asset);
    memset(state, 0, sizeof(*state));
}
