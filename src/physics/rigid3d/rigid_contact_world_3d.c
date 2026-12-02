#include "physics/rigid3d/rigid_contact_world_3d.h"

#include <stdio.h>
#include <string.h>

static bool foundation_append(char* buffer, size_t buffer_size, size_t* offset, const char* line) {
    if (buffer == NULL || offset == NULL || line == NULL || *offset >= buffer_size) {
        return false;
    }
    const int written = snprintf(buffer + *offset, buffer_size - *offset, "%s", line);
    if (written < 0 || (size_t)written >= buffer_size - *offset) {
        return false;
    }
    *offset += (size_t)written;
    return true;
}

bool ball_rigid3d_foundation_summary_init(
    const char* profile_name,
    BallRigid3DFoundationSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    const char* resolved_profile = profile_name != NULL && profile_name[0] != '\0' ? profile_name : "basic_z_up_v2";
    const bool z_up = strcmp(resolved_profile, "basic_z_up_v2") == 0;
    BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(0.25, 0.60);
    BallCollisionShape3D sphere = ball_collision_shape_3d_sphere(0.500);
    BallCollisionShape3D box = ball_collision_shape_3d_box(z_up
        ? ball_collision_vec3(0.500, 0.750, 0.250)
        : ball_collision_vec3(0.500, 0.250, 0.750));
    BallCollisionShape3D plane = ball_collision_shape_3d_plane(z_up
        ? ball_collision_vec3(0.0, 0.0, 1.0)
        : ball_collision_vec3(0.0, 1.0, 0.0), 0.0);
    BallRigidBody3D sphere_body;
    BallRigidBody3D box_body;
    const BallCollisionVec3 sample_points[1] = {z_up
        ? ball_collision_vec3(0.0, 0.0, 0.5)
        : ball_collision_vec3(0.0, 0.5, 0.0)};
    BallContactManifold3D sample_manifold;

    if (!ball_rigid_body_init_dynamic_3d(
            &sphere_body,
            8301,
            sphere,
            z_up ? ball_collision_vec3(0.0, 0.0, 2.0)
                 : ball_collision_vec3(0.0, 2.0, 0.0),
            z_up ? ball_collision_vec3(1.0, -0.5, -2.0)
                 : ball_collision_vec3(1.0, -2.0, 0.5),
            2.0,
            material) ||
        !ball_rigid_body_init_dynamic_3d(
            &box_body,
            8302,
            box,
            z_up ? ball_collision_vec3(1.0, 1.0, 3.0)
                 : ball_collision_vec3(1.0, 3.0, -1.0),
            z_up ? ball_collision_vec3(-0.5, 0.0, -1.0)
                 : ball_collision_vec3(-0.5, -1.0, 0.0),
            3.0,
            material) ||
        !ball_contact_manifold_3d_init(
            &sample_manifold,
            sphere_body.id,
            8399,
            sphere.kind,
            plane.kind,
            "foundation_sample_only",
            z_up ? ball_collision_vec3(0.0, 0.0, 1.0)
                 : ball_collision_vec3(0.0, 1.0, 0.0),
            0.125,
            sample_points,
            1)) {
        return false;
    }

    *out_summary = (BallRigid3DFoundationSummary){
        .profile_name = resolved_profile,
        .collision3d_ready = 1,
        .rigid3d_ready = 1,
        .contact_world3d_boundary_ready = 1,
        .body_count = 2,
        .shape_count = 3,
        .max_manifold_points = BALL_CONTACT_MAX_POINTS_3D,
        .contact_generation_deferred = 1,
        .solver_deferred = 1,
        .random_scene_deferred = 1,
        .sdl_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
        .sphere_body = sphere_body,
        .box_body = box_body,
        .plane_shape = plane,
        .sample_manifold = sample_manifold,
    };
    return true;
}

bool ball_rigid3d_foundation_summary_write(
    const BallRigid3DFoundationSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    char line[1024];
    char sphere_body[1024];
    char box_body[1024];
    char manifold[1024];
    size_t offset = 0;
    buffer[0] = '\0';

    if (!ball_rigid_body_write_summary_3d(&summary->sphere_body, sphere_body, sizeof(sphere_body)) ||
        !ball_rigid_body_write_summary_3d(&summary->box_body, box_body, sizeof(box_body)) ||
        !ball_contact_manifold_3d_write_summary(&summary->sample_manifold, manifold, sizeof(manifold))) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_foundation profile=%s collision3d=%d rigid3d=%d contact_world3d=%d bodies=%d shapes=%d max_manifold_points=%d\n",
        summary->profile_name != NULL ? summary->profile_name : "(null)",
        summary->collision3d_ready,
        summary->rigid3d_ready,
        summary->contact_world3d_boundary_ready,
        summary->body_count,
        summary->shape_count,
        summary->max_manifold_points);
    if (!foundation_append(buffer, buffer_size, &offset, line)) {
        return false;
    }
    snprintf(
        line,
        sizeof(line),
        "rigid3d_shapes sphere=1 box=1 plane=1 plane_normal=(%.3f,%.3f,%.3f) plane_offset=%.3fm\n",
        summary->plane_shape.data.plane.normal.x,
        summary->plane_shape.data.plane.normal.y,
        summary->plane_shape.data.plane.normal.z,
        summary->plane_shape.data.plane.offset_m);
    if (!foundation_append(buffer, buffer_size, &offset, line) ||
        !foundation_append(buffer, buffer_size, &offset, sphere_body) ||
        !foundation_append(buffer, buffer_size, &offset, "\n") ||
        !foundation_append(buffer, buffer_size, &offset, box_body) ||
        !foundation_append(buffer, buffer_size, &offset, "\n") ||
        !foundation_append(buffer, buffer_size, &offset, manifold) ||
        !foundation_append(buffer, buffer_size, &offset, "\n")) {
        return false;
    }
    snprintf(
        line,
        sizeof(line),
        "rigid3d_scope contact_generation=deferred solver=deferred random_scene=deferred sdl=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d/%d\n",
        summary->contact_generation_deferred,
        summary->solver_deferred,
        summary->random_scene_deferred,
        summary->sdl_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    return foundation_append(buffer, buffer_size, &offset, line);
}

bool ball_rigid3d_contact_world_summary_init(
    const char* profile_name,
    BallRigid3DContactWorldSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    const char* resolved_profile = profile_name != NULL && profile_name[0] != '\0' ? profile_name : "basic_z_up_v2";
    BallCollisionContactGenerationSummary3D contact_generation;
    if (!ball_collision_contact_generation_summary_3d_init(resolved_profile, &contact_generation)) {
        return false;
    }

    *out_summary = (BallRigid3DContactWorldSummary){
        .profile_name = resolved_profile,
        .mode_name = strcmp(resolved_profile, "sphere_sphere_v1") == 0 ?
            "rigid3d_contact_world_sphere_sphere_v1" :
            strcmp(resolved_profile, "sphere_sphere_z_up_v2") == 0 ?
                "rigid3d_contact_world_sphere_sphere_z_up_v2" :
            strcmp(resolved_profile,"basic_z_up_v2")==0 ?
                "rigid3d_contact_world_basic_z_up_v2" :
                "rigid3d_contact_world_basic_v1",
        .phase_shape_validation = 1,
        .phase_contact_generation = 1,
        .phase_manifold_preservation = 1,
        .phase_solver_deferred = 1,
        .phase_runtime_readback = 1,
        .candidate_pairs = contact_generation.candidate_pairs,
        .contacts = contact_generation.contacts,
        .contact_source_analytic_sphere_plane = contact_generation.analytic_sphere_plane_contacts,
        .contact_source_analytic_sphere_sphere = contact_generation.analytic_sphere_sphere_contacts,
        .contact_source_unsupported = contact_generation.unsupported_pairs,
        .manifold_point_count = contact_generation.selected_manifold.contact_point_count,
        .max_manifold_points = contact_generation.max_manifold_points,
        .solver_ready_points = contact_generation.selected_manifold.contact_point_count,
        .solver_prepared_points = 0,
        .solver_deferred = 1,
        .random_scene_deferred = 1,
        .sdl_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
        .contact_generation = contact_generation,
        .selected_manifold = contact_generation.selected_manifold,
    };
    return true;
}

bool ball_rigid3d_contact_world_summary_write(
    const BallRigid3DContactWorldSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    char line[1024];
    char contact_generation[4096];
    char manifold[1024];
    size_t offset = 0;
    buffer[0] = '\0';

    if (!ball_collision_contact_generation_summary_3d_write(
            &summary->contact_generation,
            contact_generation,
            sizeof(contact_generation)) ||
        !ball_contact_manifold_3d_write_summary(
            &summary->selected_manifold,
            manifold,
            sizeof(manifold))) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_contact_world profile=%s mode=%s candidate_pairs=%d contacts=%d manifold_points=%d max_manifold_points=%d solver_ready_points=%d solver_prepared_points=%d\n",
        summary->profile_name != NULL ? summary->profile_name : "(null)",
        summary->mode_name != NULL ? summary->mode_name : "(null)",
        summary->candidate_pairs,
        summary->contacts,
        summary->manifold_point_count,
        summary->max_manifold_points,
        summary->solver_ready_points,
        summary->solver_prepared_points);
    if (!foundation_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_contact_world_phases shape_validation=%d contact_generation=%d manifold_preservation=%d solver_deferred=%d runtime_readback=%d\n",
        summary->phase_shape_validation,
        summary->phase_contact_generation,
        summary->phase_manifold_preservation,
        summary->phase_solver_deferred,
        summary->phase_runtime_readback);
    if (!foundation_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    if (summary->contact_source_analytic_sphere_sphere > 0) {
        snprintf(
            line,
            sizeof(line),
            "rigid3d_contact_world_contact_source contacts=%d analytic_sphere_plane=%d analytic_sphere_sphere=%d unsupported=%d source_upgrade_ready=%d\n",
            summary->contacts,
            summary->contact_source_analytic_sphere_plane,
            summary->contact_source_analytic_sphere_sphere,
            summary->contact_source_unsupported,
            summary->contact_source_unsupported == 0 ? 1 : 0);
    } else {
        snprintf(
            line,
            sizeof(line),
            "rigid3d_contact_world_contact_source contacts=%d analytic_sphere_plane=%d unsupported=%d source_upgrade_ready=%d\n",
            summary->contacts,
            summary->contact_source_analytic_sphere_plane,
            summary->contact_source_unsupported,
            summary->contact_source_unsupported == 0 ? 1 : 0);
    }
    if (!foundation_append(buffer, buffer_size, &offset, line) ||
        !foundation_append(buffer, buffer_size, &offset, contact_generation) ||
        !foundation_append(buffer, buffer_size, &offset, "rigid3d_contact_world_contact[0]=") ||
        !foundation_append(buffer, buffer_size, &offset, manifold) ||
        !foundation_append(buffer, buffer_size, &offset, "\n")) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_contact_world_scope solver=deferred random_scene=deferred sdl=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d\n",
        summary->solver_deferred,
        summary->random_scene_deferred,
        summary->sdl_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    return foundation_append(buffer, buffer_size, &offset, line);
}
