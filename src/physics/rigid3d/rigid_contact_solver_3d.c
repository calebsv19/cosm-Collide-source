#include "physics/rigid3d/rigid_contact_solver_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool solver3d_append(char* buffer, size_t buffer_size, size_t* offset, const char* line) {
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

static BallCollisionVec3 solver3d_component_mul(BallCollisionVec3 lhs, BallCollisionVec3 rhs) {
    return ball_collision_vec3(lhs.x * rhs.x, lhs.y * rhs.y, lhs.z * rhs.z);
}

static bool solver3d_vec3_finite(BallCollisionVec3 value) {
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static double solver3d_display_zero(double value) {
    return fabs(value) < 0.0005 ? 0.0 : value;
}

bool ball_rigid3d_solver_response_summary_init(
    const char* profile_name,
    BallRigid3DSolverResponseSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    const char* resolved_profile = profile_name != NULL && profile_name[0] != '\0' ? profile_name : "basic_z_up_v2";
    const bool z_up=strcmp(resolved_profile,"basic_z_up_v2")==0;
    BallRigid3DContactWorldSummary contact_world;
    if (!ball_rigid3d_contact_world_summary_init(resolved_profile, &contact_world)) {
        return false;
    }

    const BallCollisionShape3D sphere = ball_collision_shape_3d_sphere(0.500);
    const BallCollisionShape3D plane = ball_collision_shape_3d_plane(
        z_up?ball_collision_vec3(0.0,0.0,1.0):ball_collision_vec3(0.0,1.0,0.0),0.0);
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(0.500, 0.000);
    BallRigidBody3D body_before;
    BallRigidBody3D body_after;
    BallRigidBody3D plane_body;
    if (!ball_rigid_body_init_dynamic_3d(
            &body_before,
            contact_world.contact_generation.sphere_plane_input.sphere_body_id,
            sphere,
            contact_world.contact_generation.sphere_plane_input.sphere_center_m,
            z_up?ball_collision_vec3(0.0,0.0,-1.0):ball_collision_vec3(0.0,-1.0,0.0),
            2.0,
            material) ||
        !ball_rigid_body_init_static_3d(
            &plane_body,
            contact_world.contact_generation.sphere_plane_input.plane_body_id,
            plane,
            ball_collision_vec3(0.0, 0.0, 0.0),
            ball_collision_quat3d_identity(),
            material)) {
        return false;
    }

    const BallContactManifold3D* manifold = &contact_world.contact_generation.sphere_plane_manifold;
    if (!ball_contact_manifold_3d_validate(manifold) || manifold->contact_point_count != 1) {
        return false;
    }

    const BallCollisionVec3 contact_point = manifold->contact_points_m[0];
    const BallCollisionVec3 normal = manifold->normal_from_a_to_b;
    const BallCollisionVec3 r_a = ball_collision_geometry_vec3_sub(contact_point, body_before.position_m);
    const BallCollisionVec3 r_cross_n = ball_collision_geometry_vec3_cross(r_a, normal);
    const BallCollisionVec3 angular_mass_vector = solver3d_component_mul(body_before.inverse_inertia, r_cross_n);
    const BallCollisionVec3 angular_term_vector = ball_collision_geometry_vec3_cross(angular_mass_vector, r_a);
    const double angular_term = ball_collision_geometry_vec3_dot(angular_term_vector, normal);
    const double inverse_mass_sum = body_before.inverse_mass + plane_body.inverse_mass + angular_term;
    if (!(inverse_mass_sum > 0.0) || !isfinite(inverse_mass_sum)) {
        return false;
    }

    const double normal_speed_before = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(body_before.velocity_mps, plane_body.velocity_mps),
        normal);
    const double effective_mass = 1.0 / inverse_mass_sum;
    const double normal_impulse = normal_speed_before < 0.0 ?
        -(1.0 + material.restitution) * normal_speed_before * effective_mass :
        0.0;
    const BallCollisionVec3 impulse_vector = ball_collision_geometry_vec3_scale(normal, normal_impulse);
    const BallCollisionVec3 linear_delta = ball_collision_geometry_vec3_scale(impulse_vector, body_before.inverse_mass);
    const BallCollisionVec3 angular_impulse = ball_collision_geometry_vec3_cross(r_a, impulse_vector);
    const BallCollisionVec3 angular_delta = solver3d_component_mul(body_before.inverse_inertia, angular_impulse);

    body_after = body_before;
    body_after.velocity_mps = ball_collision_geometry_vec3_add(body_before.velocity_mps, linear_delta);
    body_after.angular_velocity_radps = ball_collision_geometry_vec3_add(
        body_before.angular_velocity_radps,
        angular_delta);
    if (!ball_rigid_body_validate_3d(&body_after) ||
        !solver3d_vec3_finite(r_a) ||
        !solver3d_vec3_finite(angular_delta)) {
        return false;
    }

    const double normal_speed_after = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(body_after.velocity_mps, plane_body.velocity_mps),
        normal);

    *out_summary = (BallRigid3DSolverResponseSummary){
        .profile_name = resolved_profile,
        .mode_name = z_up?"rigid3d_solver_response_basic_z_up_v2":"rigid3d_solver_response_basic_v1",
        .phase_contact_world_input = 1,
        .phase_constraint_prepare = 1,
        .phase_normal_impulse_solve = 1,
        .phase_friction_deferred = 1,
        .phase_position_correction_deferred = 1,
        .phase_runtime_readback = 1,
        .contacts = contact_world.contacts,
        .points = contact_world.manifold_point_count,
        .prepared_points = 1,
        .normal_points = 1,
        .tangent_points = 0,
        .friction_points = 0,
        .position_corrections = 0,
        .manual_velocity_edits = 0,
        .manual_angular_edits = 0,
        .friction_deferred = 1,
        .position_correction_deferred = 1,
        .random_scene_deferred = 1,
        .sdl_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
        .restitution = material.restitution,
        .friction = material.friction,
        .restitution_threshold_mps = 0.0,
        .total_normal_impulse_kg_mps = normal_impulse,
        .total_abs_tangent_impulse_kg_mps = 0.0,
        .normal_speed_changed = normal_speed_after > normal_speed_before ? 1 : 0,
        .angular_velocity_changed = ball_collision_geometry_vec3_length(angular_delta) > 0.000001 ? 1 : 0,
        .contact_world = contact_world,
        .body_before = body_before,
        .body_after = body_after,
        .point = {
            .body_a_id = body_before.id,
            .body_b_id = plane_body.id,
            .contact_point_m = contact_point,
            .normal = normal,
            .r_a_m = r_a,
            .normal_speed_before_mps = normal_speed_before,
            .normal_speed_after_mps = normal_speed_after,
            .effective_mass_kg = effective_mass,
            .normal_impulse_kg_mps = normal_impulse,
            .linear_velocity_before_mps = body_before.velocity_mps,
            .linear_velocity_after_mps = body_after.velocity_mps,
            .angular_velocity_before_radps = body_before.angular_velocity_radps,
            .angular_velocity_after_radps = body_after.angular_velocity_radps,
            .angular_velocity_delta_radps = angular_delta,
        },
    };
    return true;
}

bool ball_rigid3d_solver_response_summary_write(
    const BallRigid3DSolverResponseSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    char line[1024];
    size_t offset = 0;
    buffer[0] = '\0';

    snprintf(
        line,
        sizeof(line),
        "rigid3d_solver_response profile=%s mode=%s contacts=%d points=%d prepared_points=%d normal_points=%d tangent_points=%d friction_points=%d position_corrections=%d\n",
        summary->profile_name != NULL ? summary->profile_name : "(null)",
        summary->mode_name != NULL ? summary->mode_name : "(null)",
        summary->contacts,
        summary->points,
        summary->prepared_points,
        summary->normal_points,
        summary->tangent_points,
        summary->friction_points,
        summary->position_corrections);
    if (!solver3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_solver_phases contact_world_input=%d constraint_prepare=%d normal_impulse_solve=%d friction_deferred=%d position_correction_deferred=%d runtime_readback=%d\n",
        summary->phase_contact_world_input,
        summary->phase_constraint_prepare,
        summary->phase_normal_impulse_solve,
        summary->phase_friction_deferred,
        summary->phase_position_correction_deferred,
        summary->phase_runtime_readback);
    if (!solver3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_solver_input contact_world_mode=%s contacts=%d solver_ready_points=%d solver_prepared_points_before=%d source=analytic_sphere_plane\n",
        summary->contact_world.mode_name,
        summary->contact_world.contacts,
        summary->contact_world.solver_ready_points,
        summary->contact_world.solver_prepared_points);
    if (!solver3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_solver_material restitution=%.3f friction=%.3f restitution_threshold=%.3fmps\n",
        summary->restitution,
        summary->friction,
        summary->restitution_threshold_mps);
    if (!solver3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_solver_body_before body=%d vel=(%.3f,%.3f,%.3f)mps angular=(%.3f,%.3f,%.3f)radps inv_mass=%.3f inv_inertia=(%.3f,%.3f,%.3f)\n",
        summary->body_before.id,
        summary->body_before.velocity_mps.x,
        summary->body_before.velocity_mps.y,
        summary->body_before.velocity_mps.z,
        summary->body_before.angular_velocity_radps.x,
        summary->body_before.angular_velocity_radps.y,
        summary->body_before.angular_velocity_radps.z,
        summary->body_before.inverse_mass,
        summary->body_before.inverse_inertia.x,
        summary->body_before.inverse_inertia.y,
        summary->body_before.inverse_inertia.z);
    if (!solver3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallRigid3DNormalImpulsePointSummary point = summary->point;
    snprintf(
        line,
        sizeof(line),
        "rigid3d_solver_point[0]=body_a=%d body_b=%d contact=(%.3f,%.3f,%.3f)m normal=(%.3f,%.3f,%.3f) rA=(%.3f,%.3f,%.3f)m normal_speed_before=%.3fmps normal_speed_after=%.3fmps effective_mass=%.3fkg normal_impulse=%.3fkg_mps angular_delta=(%.3f,%.3f,%.3f)radps\n",
        point.body_a_id,
        point.body_b_id,
        point.contact_point_m.x,
        point.contact_point_m.y,
        point.contact_point_m.z,
        point.normal.x,
        point.normal.y,
        point.normal.z,
        point.r_a_m.x,
        point.r_a_m.y,
        point.r_a_m.z,
        point.normal_speed_before_mps,
        point.normal_speed_after_mps,
        point.effective_mass_kg,
        point.normal_impulse_kg_mps,
        solver3d_display_zero(point.angular_velocity_delta_radps.x),
        solver3d_display_zero(point.angular_velocity_delta_radps.y),
        solver3d_display_zero(point.angular_velocity_delta_radps.z));
    if (!solver3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_solver_body_after body=%d vel=(%.3f,%.3f,%.3f)mps angular=(%.3f,%.3f,%.3f)radps manual_velocity_edits=%d manual_angular_edits=%d\n",
        summary->body_after.id,
        summary->body_after.velocity_mps.x,
        summary->body_after.velocity_mps.y,
        summary->body_after.velocity_mps.z,
        summary->body_after.angular_velocity_radps.x,
        summary->body_after.angular_velocity_radps.y,
        summary->body_after.angular_velocity_radps.z,
        summary->manual_velocity_edits,
        summary->manual_angular_edits);
    if (!solver3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_solver_totals total_normal_impulse=%.3fkg_mps total_abs_tangent_impulse=%.3fkg_mps normal_speed_changed=%d angular_velocity_changed=%d corrected_after_depth=deferred\n",
        summary->total_normal_impulse_kg_mps,
        summary->total_abs_tangent_impulse_kg_mps,
        summary->normal_speed_changed,
        summary->angular_velocity_changed);
    if (!solver3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_solver_scope friction=deferred position_correction=deferred random_scene=deferred sdl=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d/%d\n",
        summary->friction_deferred,
        summary->position_correction_deferred,
        summary->random_scene_deferred,
        summary->sdl_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    return solver3d_append(buffer, buffer_size, &offset, line);
}

bool ball_rigid3d_two_sphere_response_summary_init(
    const char* profile_name,
    BallRigid3DTwoSphereResponseSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : "sphere_sphere_z_up_v2";
    if (strcmp(resolved_profile, "sphere_sphere_v1") != 0 &&
        strcmp(resolved_profile, "sphere_sphere_z_up_v2") != 0) {
        return false;
    }

    BallRigid3DContactWorldSummary contact_world;
    if (!ball_rigid3d_contact_world_summary_init(resolved_profile, &contact_world) ||
        contact_world.contact_source_analytic_sphere_sphere != 1 ||
        !ball_contact_manifold_3d_validate(&contact_world.selected_manifold) ||
        contact_world.selected_manifold.contact_point_count != 1) {
        return false;
    }

    const BallSphereSphereContactInput3D input = contact_world.contact_generation.sphere_sphere_input;
    const BallRigidBodyMaterial3D material = ball_rigid_body_material_3d(1.000, 0.000);
    BallRigidBody3D body_a_before;
    BallRigidBody3D body_b_before;
    if (!ball_rigid_body_init_dynamic_3d(
            &body_a_before,
            input.body_a_id,
            input.shape_a,
            input.center_a_m,
            ball_collision_vec3(1.0, 0.0, 0.0),
            2.0,
            material) ||
        !ball_rigid_body_init_dynamic_3d(
            &body_b_before,
            input.body_b_id,
            input.shape_b,
            input.center_b_m,
            ball_collision_vec3(-1.0, 0.0, 0.0),
            2.0,
            material)) {
        return false;
    }

    const BallContactManifold3D* manifold = &contact_world.selected_manifold;
    const BallCollisionVec3 contact_point = manifold->contact_points_m[0];
    const BallCollisionVec3 normal = manifold->normal_from_a_to_b;
    const BallCollisionVec3 r_a = ball_collision_geometry_vec3_sub(contact_point, body_a_before.position_m);
    const BallCollisionVec3 r_b = ball_collision_geometry_vec3_sub(contact_point, body_b_before.position_m);
    const BallCollisionVec3 r_a_cross_n = ball_collision_geometry_vec3_cross(r_a, normal);
    const BallCollisionVec3 r_b_cross_n = ball_collision_geometry_vec3_cross(r_b, normal);
    const BallCollisionVec3 angular_a_mass = solver3d_component_mul(body_a_before.inverse_inertia, r_a_cross_n);
    const BallCollisionVec3 angular_b_mass = solver3d_component_mul(body_b_before.inverse_inertia, r_b_cross_n);
    const double angular_a = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_cross(angular_a_mass, r_a),
        normal);
    const double angular_b = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_cross(angular_b_mass, r_b),
        normal);
    const double inverse_mass_sum =
        body_a_before.inverse_mass + body_b_before.inverse_mass + angular_a + angular_b;
    if (!(inverse_mass_sum > 0.0) || !isfinite(inverse_mass_sum)) {
        return false;
    }

    const double normal_speed_before = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(body_a_before.velocity_mps, body_b_before.velocity_mps),
        normal);
    const double effective_mass = 1.0 / inverse_mass_sum;
    const double normal_impulse = normal_speed_before < 0.0 ?
        -(1.0 + material.restitution) * normal_speed_before * effective_mass :
        0.0;
    const BallCollisionVec3 impulse_vector = ball_collision_geometry_vec3_scale(normal, normal_impulse);
    const BallCollisionVec3 impulse_vector_b = ball_collision_geometry_vec3_scale(impulse_vector, -1.0);
    const BallCollisionVec3 linear_delta_a =
        ball_collision_geometry_vec3_scale(impulse_vector, body_a_before.inverse_mass);
    const BallCollisionVec3 linear_delta_b =
        ball_collision_geometry_vec3_scale(impulse_vector_b, body_b_before.inverse_mass);
    const BallCollisionVec3 angular_delta_a = solver3d_component_mul(
        body_a_before.inverse_inertia,
        ball_collision_geometry_vec3_cross(r_a, impulse_vector));
    const BallCollisionVec3 angular_delta_b = solver3d_component_mul(
        body_b_before.inverse_inertia,
        ball_collision_geometry_vec3_cross(r_b, impulse_vector_b));

    BallRigidBody3D body_a_after = body_a_before;
    BallRigidBody3D body_b_after = body_b_before;
    body_a_after.velocity_mps = ball_collision_geometry_vec3_add(body_a_before.velocity_mps, linear_delta_a);
    body_b_after.velocity_mps = ball_collision_geometry_vec3_add(body_b_before.velocity_mps, linear_delta_b);
    body_a_after.angular_velocity_radps =
        ball_collision_geometry_vec3_add(body_a_before.angular_velocity_radps, angular_delta_a);
    body_b_after.angular_velocity_radps =
        ball_collision_geometry_vec3_add(body_b_before.angular_velocity_radps, angular_delta_b);
    if (!ball_rigid_body_validate_3d(&body_a_after) ||
        !ball_rigid_body_validate_3d(&body_b_after) ||
        !solver3d_vec3_finite(r_a) ||
        !solver3d_vec3_finite(r_b) ||
        !solver3d_vec3_finite(angular_delta_a) ||
        !solver3d_vec3_finite(angular_delta_b)) {
        return false;
    }

    const double normal_speed_after = ball_collision_geometry_vec3_dot(
        ball_collision_geometry_vec3_sub(body_a_after.velocity_mps, body_b_after.velocity_mps),
        normal);

    *out_summary = (BallRigid3DTwoSphereResponseSummary){
        .profile_name = resolved_profile,
        .mode_name = "rigid3d_two_sphere_response_v1",
        .phase_contact_generation = 1,
        .phase_contact_world = 1,
        .phase_constraint_prepare = 1,
        .phase_normal_impulse_solve = 1,
        .phase_runtime_readback = 1,
        .candidate_pairs = contact_world.candidate_pairs,
        .contacts = contact_world.contacts,
        .points = contact_world.manifold_point_count,
        .prepared_points = 1,
        .same_frame_response = normal_speed_after > 0.0 ? 1 : 0,
        .manual_velocity_edits = 0,
        .manual_angular_edits = 0,
        .desktop_view_deferred = 1,
        .generalized_shapes_deferred = 1,
        .random_scene_deferred = 1,
        .shared_api_deferred = 1,
        .runtime_2d_unchanged = 1,
        .restitution = material.restitution,
        .total_normal_impulse_kg_mps = normal_impulse,
        .contact_world = contact_world,
        .body_a_before = body_a_before,
        .body_b_before = body_b_before,
        .body_a_after = body_a_after,
        .body_b_after = body_b_after,
        .point = {
            .body_a_id = body_a_before.id,
            .body_b_id = body_b_before.id,
            .contact_point_m = contact_point,
            .normal = normal,
            .r_a_m = r_a,
            .normal_speed_before_mps = normal_speed_before,
            .normal_speed_after_mps = normal_speed_after,
            .effective_mass_kg = effective_mass,
            .normal_impulse_kg_mps = normal_impulse,
            .linear_velocity_before_mps = body_a_before.velocity_mps,
            .linear_velocity_after_mps = body_a_after.velocity_mps,
            .angular_velocity_before_radps = body_a_before.angular_velocity_radps,
            .angular_velocity_after_radps = body_a_after.angular_velocity_radps,
            .angular_velocity_delta_radps = angular_delta_a,
        },
    };
    return true;
}

bool ball_rigid3d_two_sphere_response_summary_write(
    const BallRigid3DTwoSphereResponseSummary* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }
    char line[1024];
    char manifold[1024];
    size_t offset = 0;
    buffer[0] = '\0';

    if (!ball_contact_manifold_3d_write_summary(&summary->contact_world.selected_manifold, manifold, sizeof(manifold))) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_two_sphere profile=%s mode=%s candidate_pairs=%d contacts=%d points=%d prepared_points=%d source=analytic_sphere_sphere same_frame_response=%d\n",
        summary->profile_name != NULL ? summary->profile_name : "(null)",
        summary->mode_name != NULL ? summary->mode_name : "(null)",
        summary->candidate_pairs,
        summary->contacts,
        summary->points,
        summary->prepared_points,
        summary->same_frame_response);
    if (!solver3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallSphereSphereContactInput3D input = summary->contact_world.contact_generation.sphere_sphere_input;
    const BallRigid3DNormalImpulsePointSummary point = summary->point;
    snprintf(
        line,
        sizeof(line),
        "rigid3d_two_sphere_input body_a=%d body_b=%d center_a=(%.3f,%.3f,%.3f)m center_b=(%.3f,%.3f,%.3f)m radius_a=%.3fm radius_b=%.3fm center_distance=%.3fm penetration=%.3fm normal=(%.3f,%.3f,%.3f) contact=(%.3f,%.3f,%.3f)m\n",
        input.body_a_id,
        input.body_b_id,
        input.center_a_m.x,
        input.center_a_m.y,
        input.center_a_m.z,
        input.center_b_m.x,
        input.center_b_m.y,
        input.center_b_m.z,
        input.shape_a.data.sphere.radius_m,
        input.shape_b.data.sphere.radius_m,
        input.center_distance_m,
        input.penetration_depth_m,
        point.normal.x,
        point.normal.y,
        point.normal.z,
        point.contact_point_m.x,
        point.contact_point_m.y,
        point.contact_point_m.z);
    if (!solver3d_append(buffer, buffer_size, &offset, line) ||
        !solver3d_append(buffer, buffer_size, &offset, "rigid3d_two_sphere_contact=") ||
        !solver3d_append(buffer, buffer_size, &offset, manifold) ||
        !solver3d_append(buffer, buffer_size, &offset, "\n")) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_two_sphere_solver normal_speed_before=%.3fmps normal_speed_after=%.3fmps effective_mass=%.3fkg normal_impulse=%.3fkg_mps restitution=%.3f manual_velocity_edits=%d manual_angular_edits=%d\n",
        point.normal_speed_before_mps,
        point.normal_speed_after_mps,
        point.effective_mass_kg,
        point.normal_impulse_kg_mps,
        summary->restitution,
        summary->manual_velocity_edits,
        summary->manual_angular_edits);
    if (!solver3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_two_sphere_body[0]=body=%d vel_before=(%.3f,%.3f,%.3f)mps vel_after=(%.3f,%.3f,%.3f)mps angular_delta=(%.3f,%.3f,%.3f)radps\n",
        summary->body_a_before.id,
        summary->body_a_before.velocity_mps.x,
        summary->body_a_before.velocity_mps.y,
        summary->body_a_before.velocity_mps.z,
        summary->body_a_after.velocity_mps.x,
        summary->body_a_after.velocity_mps.y,
        summary->body_a_after.velocity_mps.z,
        solver3d_display_zero(point.angular_velocity_delta_radps.x),
        solver3d_display_zero(point.angular_velocity_delta_radps.y),
        solver3d_display_zero(point.angular_velocity_delta_radps.z));
    if (!solver3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    const BallCollisionVec3 angular_delta_b = ball_collision_geometry_vec3_sub(
        summary->body_b_after.angular_velocity_radps,
        summary->body_b_before.angular_velocity_radps);
    snprintf(
        line,
        sizeof(line),
        "rigid3d_two_sphere_body[1]=body=%d vel_before=(%.3f,%.3f,%.3f)mps vel_after=(%.3f,%.3f,%.3f)mps angular_delta=(%.3f,%.3f,%.3f)radps\n",
        summary->body_b_before.id,
        summary->body_b_before.velocity_mps.x,
        summary->body_b_before.velocity_mps.y,
        summary->body_b_before.velocity_mps.z,
        summary->body_b_after.velocity_mps.x,
        summary->body_b_after.velocity_mps.y,
        summary->body_b_after.velocity_mps.z,
        solver3d_display_zero(angular_delta_b.x),
        solver3d_display_zero(angular_delta_b.y),
        solver3d_display_zero(angular_delta_b.z));
    if (!solver3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_two_sphere_scope desktop_view=deferred generalized_shapes=deferred random_scene=deferred shared_api=deferred runtime_2d=unchanged flags=%d/%d/%d/%d/%d\n",
        summary->desktop_view_deferred,
        summary->generalized_shapes_deferred,
        summary->random_scene_deferred,
        summary->shared_api_deferred,
        summary->runtime_2d_unchanged);
    return solver3d_append(buffer, buffer_size, &offset, line);
}
