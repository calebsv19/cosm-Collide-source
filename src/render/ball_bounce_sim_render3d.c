#include "render/ball_scene_painter.h"
// SPDX-License-Identifier: Apache-2.0

#include "render/ball_bounce_sim_render3d.h"
#include "render/ball_bounce_sim_render3d_viewport_internal.h"

#include "app/ball_bounce_sim_types.h"

#include <math.h>
#include <stdio.h>

static bool render3d_append(char* buffer, size_t buffer_size, size_t* offset, const char* line) {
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

bool ball_render3d_view_summary_init(const char* profile_name, BallRender3DViewSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }
    const char* resolved_profile = profile_name != NULL && profile_name[0] != '\0' ? profile_name : "basic_box_v1";
    BallRender3DViewSummary summary = {
        .profile_name = resolved_profile,
        .mode_name = "rigid3d_view_basic_box_v1",
        .window_width_px = WINDOW_WIDTH,
        .window_height_px = WINDOW_HEIGHT,
        .margin_px = ROOM_MARGIN_PX,
        .room_width_m = 4.0,
        .room_height_m = 3.0,
        .room_depth_m = 4.0,
        .screen_center_px = {WINDOW_WIDTH / 2, WINDOW_HEIGHT / 2},
        .room_min_m = {-2.0, 0.0, -2.0},
        .room_max_m = {2.0, 3.0, 2.0},
        .axis_x_screen_x = 0.8660254037844386,
        .axis_x_screen_y = 0.5,
        .axis_y_screen_x = 0.0,
        .axis_y_screen_y = -1.0,
        .axis_z_screen_x = -0.8660254037844386,
        .axis_z_screen_y = 0.5,
        .corner_count = 8,
        .edge_count = 12,
        .floor_grid_lines = 10,
        .axis_lines = 3,
        .orthographic_parallel = 1,
        .perspective_enabled = 0,
        .wireframe_only = 1,
        .physics_step_deferred = 1,
        .solver_attach_deferred = 1,
        .random_scene_deferred = 1,
        .sdl_default_unchanged = 1,
        .runtime_2d_unchanged = 1,
    };
    if (!ball_render3d_view_recompute_fit(&summary)) {
        return false;
    }
    *out_summary = summary;
    return true;
}

bool ball_render3d_view_summary_native_z_up_init(
    BallCollisionVec3 min_m, BallCollisionVec3 max_m,
    BallRender3DViewSummary* out) {
    if (!out || !isfinite(min_m.x) || !isfinite(min_m.y) || !isfinite(min_m.z) ||
        !isfinite(max_m.x) || !isfinite(max_m.y) || !isfinite(max_m.z) ||
        !(max_m.x > min_m.x) || !(max_m.y > min_m.y) || !(max_m.z > min_m.z)) return false;
    BallRender3DViewSummary candidate;
    if (!ball_render3d_view_summary_init("native_z_up_bounded_family_v1", &candidate)) return false;
    candidate.mode_name = "native_z_up_bounded_family_v1";
    candidate.z_up_coordinates = 1;
    candidate.room_min_m = min_m; candidate.room_max_m = max_m;
    candidate.room_width_m = max_m.x - min_m.x;
    candidate.room_height_m = max_m.z - min_m.z;
    candidate.room_depth_m = max_m.y - min_m.y;
    candidate.axis_y_screen_x = -0.8660254037844386;
    candidate.axis_y_screen_y = 0.5;
    candidate.axis_z_screen_x = 0.0;
    candidate.axis_z_screen_y = -1.0;
    if (!ball_render3d_view_recompute_fit(&candidate)) return false;
    *out = candidate;
    return true;
}

bool ball_render3d_view_summary_write(
    const BallRender3DViewSummary* summary,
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
        "rigid3d_view profile=%s mode=%s window=%dx%d room=(%.3f,%.3f,%.3f)m projection=orthographic_parallel perspective=%d\n",
        summary->profile_name,
        summary->mode_name,
        summary->window_width_px,
        summary->window_height_px,
        summary->room_width_m,
        summary->room_height_m,
        summary->room_depth_m,
        summary->perspective_enabled);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_axes x=(%.3f,%.3f) y=(%.3f,%.3f) z=(%.3f,%.3f) handed=right parallel=%d\n",
        summary->axis_x_screen_x,
        summary->axis_x_screen_y,
        summary->axis_y_screen_x,
        summary->axis_y_screen_y,
        summary->axis_z_screen_x,
        summary->axis_z_screen_y,
        summary->orthographic_parallel);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_fit margin=%d scale=%.3fpx_per_m screen_center=(%d,%d) projected_bounds=(%d,%d)-(%d,%d)\n",
        summary->margin_px,
        summary->pixels_per_meter,
        summary->screen_center_px.x_px,
        summary->screen_center_px.y_px,
        summary->projected_min_x_px,
        summary->projected_min_y_px,
        summary->projected_max_x_px,
        summary->projected_max_y_px);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_box corners=%d edges=%d floor_grid_lines=%d axis_lines=%d wireframe_only=%d\n",
        summary->corner_count,
        summary->edge_count,
        summary->floor_grid_lines,
        summary->axis_lines,
        summary->wireframe_only);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_scope physics_step=deferred solver_attach=deferred random_scene=deferred sdl_default=unchanged runtime_2d=unchanged flags=%d/%d/%d/%d/%d\n",
        summary->physics_step_deferred,
        summary->solver_attach_deferred,
        summary->random_scene_deferred,
        summary->sdl_default_unchanged,
        summary->runtime_2d_unchanged);
    return render3d_append(buffer, buffer_size, &offset, line);
}

bool ball_render3d_fixture_summary_init(const char* profile_name, BallRender3DFixtureSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }
    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : "solver_fixture_v1";
    BallRender3DViewSummary view;
    BallRigid3DSolverResponseSummary solver;
    if (!ball_render3d_view_summary_init("basic_box_v1", &view) ||
        !ball_rigid3d_solver_response_summary_init("basic_v1", &solver)) {
        return false;
    }

    const BallCollisionVec3 contact_point = solver.point.contact_point_m;
    const BallCollisionVec3 contact_normal = solver.point.normal;
    const double normal_length = 0.750;
    const BallCollisionVec3 normal_end = ball_collision_vec3(
        contact_point.x + contact_normal.x * normal_length,
        contact_point.y + contact_normal.y * normal_length,
        contact_point.z + contact_normal.z * normal_length);

    *out_summary = (BallRender3DFixtureSummary){
        .profile_name = resolved_profile,
        .mode_name = "rigid3d_view_solver_fixture_v1",
        .view = view,
        .solver = solver,
        .attached_solver_fixture = 1,
        .solver_source_reused = 1,
        .physics_step_deferred = 1,
        .random_scene_deferred = 1,
        .default_runtime_unchanged = 1,
        .runtime_2d_unchanged = 1,
        .wireframe_only = 1,
        .sphere_wire_segments = 24,
        .sphere_axis_rings = 3,
        .plane_patch_corners = 4,
        .plane_wire_edges = 4,
        .contact_marker_segments = 4,
        .normal_line_segments = 1,
        .sphere_radius_m = solver.body_before.shape.data.sphere.radius_m,
        .plane_y_m = 0.0,
        .normal_length_m = normal_length,
        .sphere_center_m = solver.body_before.position_m,
        .contact_point_m = contact_point,
        .contact_normal = contact_normal,
        .normal_end_m = normal_end,
        .sphere_center_px = ball_render3d_project_point(&view, solver.body_before.position_m),
        .contact_point_px = ball_render3d_project_point(&view, contact_point),
        .normal_end_px = ball_render3d_project_point(&view, normal_end),
    };
    return true;
}

bool ball_render3d_fixture_summary_write(
    const BallRender3DFixtureSummary* summary,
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
        "rigid3d_view_fixture profile=%s mode=%s view_profile=%s solver_profile=%s attached_solver_fixture=%d source=rigid3d_solver_response_basic_v1\n",
        summary->profile_name,
        summary->mode_name,
        summary->view.profile_name,
        summary->solver.profile_name,
        summary->attached_solver_fixture);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_fixture_sphere body=%d center=(%.3f,%.3f,%.3f)m radius=%.3fm screen_center=(%d,%d) wire_segments=%d axis_rings=%d\n",
        summary->solver.body_before.id,
        summary->sphere_center_m.x,
        summary->sphere_center_m.y,
        summary->sphere_center_m.z,
        summary->sphere_radius_m,
        summary->sphere_center_px.x_px,
        summary->sphere_center_px.y_px,
        summary->sphere_wire_segments,
        summary->sphere_axis_rings);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_fixture_plane body=%d y=%.3f normal=(%.3f,%.3f,%.3f) patch_corners=%d wire_edges=%d source=analytic_sphere_plane\n",
        summary->solver.point.body_b_id,
        summary->plane_y_m,
        summary->contact_normal.x,
        summary->contact_normal.y,
        summary->contact_normal.z,
        summary->plane_patch_corners,
        summary->plane_wire_edges);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_fixture_contact point=(%.3f,%.3f,%.3f)m screen=(%d,%d) normal_end=(%.3f,%.3f,%.3f)m normal_screen_end=(%d,%d) normal_segments=%d marker_segments=%d\n",
        summary->contact_point_m.x,
        summary->contact_point_m.y,
        summary->contact_point_m.z,
        summary->contact_point_px.x_px,
        summary->contact_point_px.y_px,
        summary->normal_end_m.x,
        summary->normal_end_m.y,
        summary->normal_end_m.z,
        summary->normal_end_px.x_px,
        summary->normal_end_px.y_px,
        summary->normal_line_segments,
        summary->contact_marker_segments);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_fixture_solver normal_speed_before=%.3fmps normal_speed_after=%.3fmps normal_impulse=%.3fkg_mps prepared_points=%d manual_velocity_edits=%d manual_angular_edits=%d\n",
        summary->solver.point.normal_speed_before_mps,
        summary->solver.point.normal_speed_after_mps,
        summary->solver.point.normal_impulse_kg_mps,
        summary->solver.prepared_points,
        summary->solver.manual_velocity_edits,
        summary->solver.manual_angular_edits);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_fixture_scope physics_step=deferred random_scene=deferred default_runtime=unchanged runtime_2d=unchanged wireframe_only=%d flags=%d/%d/%d/%d/%d\n",
        summary->wireframe_only,
        summary->physics_step_deferred,
        summary->random_scene_deferred,
        summary->default_runtime_unchanged,
        summary->runtime_2d_unchanged,
        summary->wireframe_only);
    return render3d_append(buffer, buffer_size, &offset, line);
}

bool ball_render3d_runtime_box_summary_init(const char* profile_name, BallRender3DRuntimeBoxSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : "bounded_box_v1";
    BallRender3DViewSummary view;
    BallRigid3DBoundedBoxRuntimeSummary runtime;
    BallRigid3DBoundedBoxRuntimeState state;
    if (!ball_render3d_view_summary_init("basic_box_v1", &view) ||
        !ball_rigid3d_bounded_box_runtime_summary_init(resolved_profile, &runtime) ||
        !ball_rigid3d_bounded_box_runtime_state_init(resolved_profile, &state)) {
        return false;
    }

    BallRender3DRuntimeBoxSummary summary = {
        .profile_name = resolved_profile,
        .mode_name = "rigid3d_view_runtime_bounded_box_v1",
        .view = view,
        .runtime = runtime,
        .dynamic_runtime_attached = 1,
        .sdl_opt_in_ready = 1,
        .default_runtime_unchanged = 1,
        .runtime_2d_unchanged = 1,
        .sample_count = 4,
        .sphere_wire_segments = 24,
        .sphere_axis_rings = 3,
    };

    static const int sample_frames[4] = {0, 60, 120, 180};
    int next_sample = 0;
    while (next_sample < 4) {
        if (state.frame == sample_frames[next_sample]) {
            summary.samples[next_sample] = (BallRender3DRuntimeBoxSample){
                .frame = state.frame,
                .position_m = state.body.position_m,
                .velocity_mps = state.body.velocity_mps,
                .screen_center_px = ball_render3d_project_point(&view, state.body.position_m),
            };
            next_sample += 1;
            continue;
        }
        if (!ball_rigid3d_bounded_box_runtime_state_step(&state) || state.frame > sample_frames[3]) {
            return false;
        }
    }

    *out_summary = summary;
    return true;
}

bool ball_render3d_runtime_box_summary_write(
    const BallRender3DRuntimeBoxSummary* summary,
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
        "rigid3d_view_runtime_box profile=%s mode=%s view_profile=%s runtime_profile=%s dynamic_runtime=%d sdl_opt_in=%d frames=%d samples=%d\n",
        summary->profile_name != NULL ? summary->profile_name : "(null)",
        summary->mode_name != NULL ? summary->mode_name : "(null)",
        summary->view.profile_name,
        summary->runtime.profile_name,
        summary->dynamic_runtime_attached,
        summary->sdl_opt_in_ready,
        summary->runtime.frames,
        summary->sample_count);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_runtime_box_motion contacts=%d reflections=%d containment_violations=%d final_inside=%d final_min_clearance=%.6fm\n",
        summary->runtime.contacts,
        summary->runtime.velocity_reflection_frames,
        summary->runtime.containment_violations,
        summary->runtime.final_inside_bounds,
        summary->runtime.final_min_clearance_m);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    for (int i = 0; i < summary->sample_count; ++i) {
        const BallRender3DRuntimeBoxSample sample = summary->samples[i];
        snprintf(
            line,
            sizeof(line),
            "rigid3d_view_runtime_box_sample[%d]=frame=%d pos=(%.3f,%.3f,%.3f)m vel=(%.3f,%.3f,%.3f)mps screen=(%d,%d)\n",
            i,
            sample.frame,
            sample.position_m.x,
            sample.position_m.y,
            sample.position_m.z,
            sample.velocity_mps.x,
            sample.velocity_mps.y,
            sample.velocity_mps.z,
            sample.screen_center_px.x_px,
            sample.screen_center_px.y_px);
        if (!render3d_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_runtime_box_render sphere_body=%d radius=%.3fm wire_segments=%d axis_rings=%d projection=orthographic_parallel\n",
        summary->runtime.body_initial.id,
        summary->runtime.sphere_radius_m,
        summary->sphere_wire_segments,
        summary->sphere_axis_rings);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_runtime_box_scope desktop_mode=opt_in default_runtime=unchanged runtime_2d=unchanged two_sphere=deferred generalized_shapes=deferred random_scene=deferred flags=%d/%d/%d/%d/%d\n",
        summary->sdl_opt_in_ready,
        summary->default_runtime_unchanged,
        summary->runtime_2d_unchanged,
        summary->runtime.two_sphere_deferred,
        summary->runtime.generalized_shapes_deferred);
    return render3d_append(buffer, buffer_size, &offset, line);
}

bool ball_render3d_two_sphere_view_summary_init(
    const char* profile_name,
    BallRender3DTwoSphereViewSummary* out_summary) {
    if (out_summary == NULL) {
        return false;
    }

    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : "sphere_sphere_v1";
    BallRender3DViewSummary view;
    BallRigid3DTwoSphereResponseSummary response;
    if (!ball_render3d_view_summary_init("basic_box_v1", &view) ||
        !ball_rigid3d_two_sphere_response_summary_init(resolved_profile, &response)) {
        return false;
    }

    const double normal_length = 0.650;
    const double velocity_arrow_length_s = 0.600;
    const BallCollisionVec3 contact_point = response.point.contact_point_m;
    const BallCollisionVec3 contact_normal = response.point.normal;
    const BallCollisionVec3 normal_end = ball_collision_vec3(
        contact_point.x + contact_normal.x * normal_length,
        contact_point.y + contact_normal.y * normal_length,
        contact_point.z + contact_normal.z * normal_length);
    const BallCollisionVec3 body_a_velocity_after_end = ball_collision_geometry_vec3_add(
        response.body_a_before.position_m,
        ball_collision_geometry_vec3_scale(response.body_a_after.velocity_mps, velocity_arrow_length_s));
    const BallCollisionVec3 body_b_velocity_after_end = ball_collision_geometry_vec3_add(
        response.body_b_before.position_m,
        ball_collision_geometry_vec3_scale(response.body_b_after.velocity_mps, velocity_arrow_length_s));

    *out_summary = (BallRender3DTwoSphereViewSummary){
        .profile_name = resolved_profile,
        .mode_name = "rigid3d_view_two_sphere_v1",
        .view = view,
        .response = response,
        .sdl_opt_in_ready = 1,
        .default_runtime_unchanged = 1,
        .runtime_2d_unchanged = 1,
        .generalized_shapes_deferred = 1,
        .random_scene_deferred = 1,
        .shared_api_deferred = 1,
        .sphere_wire_segments = 24,
        .sphere_axis_rings = 3,
        .contact_marker_segments = 4,
        .normal_line_segments = 1,
        .velocity_lines = 2,
        .normal_length_m = normal_length,
        .velocity_arrow_length_s = velocity_arrow_length_s,
        .sphere_radius_m = response.body_a_before.shape.data.sphere.radius_m,
        .sphere_a_center_m = response.body_a_before.position_m,
        .sphere_b_center_m = response.body_b_before.position_m,
        .contact_point_m = contact_point,
        .contact_normal = contact_normal,
        .normal_end_m = normal_end,
        .body_a_velocity_after_end_m = body_a_velocity_after_end,
        .body_b_velocity_after_end_m = body_b_velocity_after_end,
        .sphere_a_center_px = ball_render3d_project_point(&view, response.body_a_before.position_m),
        .sphere_b_center_px = ball_render3d_project_point(&view, response.body_b_before.position_m),
        .contact_point_px = ball_render3d_project_point(&view, contact_point),
        .normal_end_px = ball_render3d_project_point(&view, normal_end),
        .body_a_velocity_after_end_px = ball_render3d_project_point(&view, body_a_velocity_after_end),
        .body_b_velocity_after_end_px = ball_render3d_project_point(&view, body_b_velocity_after_end),
    };
    return true;
}

bool ball_render3d_two_sphere_view_summary_write(
    const BallRender3DTwoSphereViewSummary* summary,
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
        "rigid3d_view_two_sphere profile=%s mode=%s view_profile=%s response_profile=%s sdl_opt_in=%d source=analytic_sphere_sphere contacts=%d points=%d\n",
        summary->profile_name,
        summary->mode_name,
        summary->view.profile_name,
        summary->response.profile_name,
        summary->sdl_opt_in_ready,
        summary->response.contacts,
        summary->response.points);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_two_sphere_body[0]=body=%d center=(%.3f,%.3f,%.3f)m radius=%.3fm screen=(%d,%d) vel_after=(%.3f,%.3f,%.3f)mps vel_after_screen_end=(%d,%d)\n",
        summary->response.body_a_before.id,
        summary->sphere_a_center_m.x,
        summary->sphere_a_center_m.y,
        summary->sphere_a_center_m.z,
        summary->sphere_radius_m,
        summary->sphere_a_center_px.x_px,
        summary->sphere_a_center_px.y_px,
        summary->response.body_a_after.velocity_mps.x,
        summary->response.body_a_after.velocity_mps.y,
        summary->response.body_a_after.velocity_mps.z,
        summary->body_a_velocity_after_end_px.x_px,
        summary->body_a_velocity_after_end_px.y_px);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_two_sphere_body[1]=body=%d center=(%.3f,%.3f,%.3f)m radius=%.3fm screen=(%d,%d) vel_after=(%.3f,%.3f,%.3f)mps vel_after_screen_end=(%d,%d)\n",
        summary->response.body_b_before.id,
        summary->sphere_b_center_m.x,
        summary->sphere_b_center_m.y,
        summary->sphere_b_center_m.z,
        summary->sphere_radius_m,
        summary->sphere_b_center_px.x_px,
        summary->sphere_b_center_px.y_px,
        summary->response.body_b_after.velocity_mps.x,
        summary->response.body_b_after.velocity_mps.y,
        summary->response.body_b_after.velocity_mps.z,
        summary->body_b_velocity_after_end_px.x_px,
        summary->body_b_velocity_after_end_px.y_px);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_two_sphere_contact point=(%.3f,%.3f,%.3f)m screen=(%d,%d) normal=(%.3f,%.3f,%.3f) normal_end=(%.3f,%.3f,%.3f)m normal_screen_end=(%d,%d) penetration=%.3fm normal_impulse=%.3fkg_mps\n",
        summary->contact_point_m.x,
        summary->contact_point_m.y,
        summary->contact_point_m.z,
        summary->contact_point_px.x_px,
        summary->contact_point_px.y_px,
        summary->contact_normal.x,
        summary->contact_normal.y,
        summary->contact_normal.z,
        summary->normal_end_m.x,
        summary->normal_end_m.y,
        summary->normal_end_m.z,
        summary->normal_end_px.x_px,
        summary->normal_end_px.y_px,
        summary->response.contact_world.contact_generation.selected_manifold.penetration_depth_m,
        summary->response.point.normal_impulse_kg_mps);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_two_sphere_solver normal_speed_before=%.3fmps normal_speed_after=%.3fmps restitution=%.3f same_frame_response=%d manual_velocity_edits=%d manual_angular_edits=%d\n",
        summary->response.point.normal_speed_before_mps,
        summary->response.point.normal_speed_after_mps,
        summary->response.restitution,
        summary->response.same_frame_response,
        summary->response.manual_velocity_edits,
        summary->response.manual_angular_edits);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_two_sphere_render sphere_wire_segments=%d axis_rings=%d contact_marker_segments=%d normal_segments=%d velocity_lines=%d projection=orthographic_parallel\n",
        summary->sphere_wire_segments,
        summary->sphere_axis_rings,
        summary->contact_marker_segments,
        summary->normal_line_segments,
        summary->velocity_lines);
    if (!render3d_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    snprintf(
        line,
        sizeof(line),
        "rigid3d_view_two_sphere_scope desktop_mode=opt_in default_runtime=unchanged runtime_2d=unchanged generalized_shapes=deferred random_scene=deferred shared_api=deferred flags=%d/%d/%d/%d/%d/%d\n",
        summary->sdl_opt_in_ready,
        summary->default_runtime_unchanged,
        summary->runtime_2d_unchanged,
        summary->generalized_shapes_deferred,
        summary->random_scene_deferred,
        summary->shared_api_deferred);
    return render3d_append(buffer, buffer_size, &offset, line);
}

static void render3d_draw_line(SDL_Renderer* renderer, BallRender3DProjectedPoint a, BallRender3DProjectedPoint b) {
    ball_scene_line(renderer, a.x_px, a.y_px, b.x_px, b.y_px);
}

static void render3d_draw_basic_box(SDL_Renderer* renderer, const BallRender3DViewSummary* summary) {
    if (renderer == NULL || summary == NULL) {
        return;
    }

    SDL_SetRenderDrawColor(renderer, 10, 13, 18, 255);
    ball_scene_clear(renderer);
    ball_bounce_sim_render3d_draw_basic_room(renderer, summary);
}

static void render3d_draw_wire_box_at(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    BallCollisionVec3 center,
    BallCollisionVec3 half_extents) {
    const BallCollisionVec3 min = ball_collision_vec3(
        center.x - half_extents.x,
        center.y - half_extents.y,
        center.z - half_extents.z);
    const BallCollisionVec3 max = ball_collision_vec3(
        center.x + half_extents.x,
        center.y + half_extents.y,
        center.z + half_extents.z);
    const BallCollisionVec3 corners[8] = {
        ball_collision_vec3(min.x, min.y, min.z),
        ball_collision_vec3(max.x, min.y, min.z),
        ball_collision_vec3(max.x, min.y, max.z),
        ball_collision_vec3(min.x, min.y, max.z),
        ball_collision_vec3(min.x, max.y, min.z),
        ball_collision_vec3(max.x, max.y, min.z),
        ball_collision_vec3(max.x, max.y, max.z),
        ball_collision_vec3(min.x, max.y, max.z),
    };
    static const int edges[12][2] = {
        {0, 1}, {1, 2}, {2, 3}, {3, 0},
        {4, 5}, {5, 6}, {6, 7}, {7, 4},
        {0, 4}, {1, 5}, {2, 6}, {3, 7},
    };
    BallRender3DProjectedPoint projected[8];
    for (int i = 0; i < 8; ++i) {
        projected[i] = ball_render3d_project_point(view, corners[i]);
    }
    for (int i = 0; i < 12; ++i) {
        render3d_draw_line(renderer, projected[edges[i][0]], projected[edges[i][1]]);
    }

    static const int face_guides[12][2] = {
        {0, 2}, {1, 3},
        {4, 6}, {5, 7},
        {0, 5}, {1, 4},
        {1, 6}, {2, 5},
        {2, 7}, {3, 6},
        {3, 4}, {0, 7},
    };
    for (int i = 0; i < 12; ++i) {
        render3d_draw_line(renderer, projected[face_guides[i][0]], projected[face_guides[i][1]]);
    }
}

static BallCollisionQuat3D render3d_quat_normalize(BallCollisionQuat3D q) {
    const double length = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (!(length > 0.0)) {
        return ball_collision_quat3d_identity();
    }
    return (BallCollisionQuat3D){q.w / length, q.x / length, q.y / length, q.z / length};
}

static BallCollisionQuat3D render3d_quat_mul(BallCollisionQuat3D lhs, BallCollisionQuat3D rhs) {
    return (BallCollisionQuat3D){
        lhs.w * rhs.w - lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z,
        lhs.w * rhs.x + lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y,
        lhs.w * rhs.y - lhs.x * rhs.z + lhs.y * rhs.w + lhs.z * rhs.x,
        lhs.w * rhs.z + lhs.x * rhs.y - lhs.y * rhs.x + lhs.z * rhs.w};
}

static BallCollisionVec3 render3d_quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionQuat3D n = render3d_quat_normalize(q);
    const BallCollisionQuat3D c = {n.w, -n.x, -n.y, -n.z};
    const BallCollisionQuat3D vq = {0.0, v.x, v.y, v.z};
    const BallCollisionQuat3D r = render3d_quat_mul(render3d_quat_mul(n, vq), c);
    return ball_collision_vec3(r.x, r.y, r.z);
}

static void render3d_draw_oriented_wire_box_at(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    BallCollisionVec3 center,
    BallCollisionVec3 half_extents,
    BallCollisionQuat3D orientation) {
    BallCollisionVec3 corners[8];
    int index = 0;
    for (int sx = -1; sx <= 1; sx += 2) {
        for (int sy = -1; sy <= 1; sy += 2) {
            for (int sz = -1; sz <= 1; sz += 2) {
                const BallCollisionVec3 local = ball_collision_vec3(
                    (double)sx * half_extents.x,
                    (double)sy * half_extents.y,
                    (double)sz * half_extents.z);
                corners[index++] = ball_collision_geometry_vec3_add(
                    center,
                    render3d_quat_rotate(orientation, local));
            }
        }
    }
    static const int edges[12][2] = {
        {0, 4}, {4, 6}, {6, 2}, {2, 0},
        {1, 5}, {5, 7}, {7, 3}, {3, 1},
        {0, 1}, {4, 5}, {6, 7}, {2, 3},
    };
    static const int face_guides[12][2] = {
        {0, 6}, {4, 2},
        {1, 7}, {5, 3},
        {0, 5}, {4, 1},
        {2, 7}, {6, 3},
        {0, 3}, {1, 2},
        {4, 7}, {5, 6},
    };
    BallRender3DProjectedPoint projected[8];
    for (int i = 0; i < 8; ++i) {
        projected[i] = ball_render3d_project_point(view, corners[i]);
    }
    for (int i = 0; i < 12; ++i) {
        render3d_draw_line(renderer, projected[edges[i][0]], projected[edges[i][1]]);
    }
    SDL_SetRenderDrawColor(renderer, 255, 207, 112, 255);
    for (int i = 0; i < 12; ++i) {
        render3d_draw_line(renderer, projected[face_guides[i][0]], projected[face_guides[i][1]]);
    }

    const BallCollisionVec3 axis_x = ball_collision_geometry_vec3_add(
        center,
        render3d_quat_rotate(orientation, ball_collision_vec3(half_extents.x * 1.25, 0.0, 0.0)));
    const BallCollisionVec3 axis_y = ball_collision_geometry_vec3_add(
        center,
        render3d_quat_rotate(orientation, ball_collision_vec3(0.0, half_extents.y * 1.45, 0.0)));
    const BallCollisionVec3 axis_z = ball_collision_geometry_vec3_add(
        center,
        render3d_quat_rotate(orientation, ball_collision_vec3(0.0, 0.0, half_extents.z * 1.35)));
    const BallRender3DProjectedPoint center_px = ball_render3d_project_point(view, center);
    SDL_SetRenderDrawColor(renderer, 255, 112, 112, 255);
    render3d_draw_line(renderer, center_px, ball_render3d_project_point(view, axis_x));
    SDL_SetRenderDrawColor(renderer, 112, 255, 148, 255);
    render3d_draw_line(renderer, center_px, ball_render3d_project_point(view, axis_y));
    SDL_SetRenderDrawColor(renderer, 112, 168, 255, 255);
    render3d_draw_line(renderer, center_px, ball_render3d_project_point(view, axis_z));
}

void ball_bounce_sim_render3d_draw_basic_box(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* summary) {
    if (renderer == NULL || summary == NULL) {
        return;
    }
    render3d_draw_basic_box(renderer, summary);
}

static void render3d_draw_fixture_sphere_ring(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    BallCollisionVec3 center,
    double radius,
    int ring_axis) {
    const int segments = 24;
    BallRender3DProjectedPoint previous = {0, 0};
    for (int i = 0; i <= segments; ++i) {
        const double angle = ((double)i / (double)segments) * 6.283185307179586;
        const double a = cos(angle) * radius;
        const double b = sin(angle) * radius;
        BallCollisionVec3 point = center;
        if (ring_axis == 0) {
            point.x += a;
            point.y += b;
        } else if (ring_axis == 1) {
            point.x += a;
            point.z += b;
        } else {
            point.y += a;
            point.z += b;
        }
        const BallRender3DProjectedPoint current = ball_render3d_project_point(view, point);
        if (i > 0) {
            render3d_draw_line(renderer, previous, current);
        }
        previous = current;
    }
}

void ball_bounce_sim_render3d_draw_runtime_box(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DBoundedBoxRuntimeState* state) {
    if (renderer == NULL || view == NULL || state == NULL) {
        return;
    }

    render3d_draw_basic_box(renderer, view);

    SDL_SetRenderDrawColor(renderer, 232, 202, 98, 255);
    for (int axis = 0; axis < 3; ++axis) {
        render3d_draw_fixture_sphere_ring(
            renderer,
            view,
            state->body.position_m,
            state->sphere_radius_m,
            axis);
    }

    const BallRender3DProjectedPoint center = ball_render3d_project_point(view, state->body.position_m);
    const int marker_px = 4;
    SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){center.x_px - marker_px, center.y_px},
        (BallRender3DProjectedPoint){center.x_px + marker_px, center.y_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){center.x_px, center.y_px - marker_px},
        (BallRender3DProjectedPoint){center.x_px, center.y_px + marker_px});

    if (state->last_contact.frame > 0) {
        const BallRender3DProjectedPoint contact = ball_render3d_project_point(view, state->last_contact.position_m);
        SDL_SetRenderDrawColor(renderer, 235, 108, 92, 255);
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact.x_px - marker_px, contact.y_px - marker_px},
            (BallRender3DProjectedPoint){contact.x_px + marker_px, contact.y_px + marker_px});
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact.x_px - marker_px, contact.y_px + marker_px},
            (BallRender3DProjectedPoint){contact.x_px + marker_px, contact.y_px - marker_px});
    }

}

void ball_bounce_sim_render3d_draw_two_sphere(
    SDL_Renderer* renderer,
    const BallRender3DTwoSphereViewSummary* summary) {
    if (renderer == NULL || summary == NULL) {
        return;
    }

    render3d_draw_basic_box(renderer, &summary->view);

    SDL_SetRenderDrawColor(renderer, 232, 202, 98, 255);
    for (int axis = 0; axis < 3; ++axis) {
        render3d_draw_fixture_sphere_ring(
            renderer,
            &summary->view,
            summary->sphere_a_center_m,
            summary->sphere_radius_m,
            axis);
    }

    SDL_SetRenderDrawColor(renderer, 92, 174, 235, 255);
    for (int axis = 0; axis < 3; ++axis) {
        render3d_draw_fixture_sphere_ring(
            renderer,
            &summary->view,
            summary->sphere_b_center_m,
            summary->sphere_radius_m,
            axis);
    }

    const double marker_m = 0.080;
    const BallCollisionVec3 contact = summary->contact_point_m;
    SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
    render3d_draw_line(
        renderer,
        ball_render3d_project_point(&summary->view, ball_collision_vec3(contact.x - marker_m, contact.y, contact.z)),
        ball_render3d_project_point(&summary->view, ball_collision_vec3(contact.x + marker_m, contact.y, contact.z)));
    render3d_draw_line(
        renderer,
        ball_render3d_project_point(&summary->view, ball_collision_vec3(contact.x, contact.y - marker_m, contact.z)),
        ball_render3d_project_point(&summary->view, ball_collision_vec3(contact.x, contact.y + marker_m, contact.z)));
    render3d_draw_line(
        renderer,
        ball_render3d_project_point(&summary->view, ball_collision_vec3(contact.x, contact.y, contact.z - marker_m)),
        ball_render3d_project_point(&summary->view, ball_collision_vec3(contact.x, contact.y, contact.z + marker_m)));
    render3d_draw_line(
        renderer,
        ball_render3d_project_point(&summary->view, ball_collision_vec3(contact.x - marker_m, contact.y, contact.z - marker_m)),
        ball_render3d_project_point(&summary->view, ball_collision_vec3(contact.x + marker_m, contact.y, contact.z + marker_m)));

    SDL_SetRenderDrawColor(renderer, 92, 210, 124, 255);
    render3d_draw_line(renderer, summary->contact_point_px, summary->normal_end_px);

    SDL_SetRenderDrawColor(renderer, 235, 108, 92, 255);
    render3d_draw_line(renderer, summary->sphere_a_center_px, summary->body_a_velocity_after_end_px);
    render3d_draw_line(renderer, summary->sphere_b_center_px, summary->body_b_velocity_after_end_px);

}

void ball_bounce_sim_render3d_draw_two_sphere_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DTwoSphereRuntimeState* state) {
    if (renderer == NULL || view == NULL || state == NULL) {
        return;
    }

    render3d_draw_basic_box(renderer, view);

    SDL_SetRenderDrawColor(renderer, 232, 202, 98, 255);
    for (int axis = 0; axis < 3; ++axis) {
        render3d_draw_fixture_sphere_ring(
            renderer,
            view,
            state->body_a.position_m,
            state->sphere_radius_m,
            axis);
    }

    SDL_SetRenderDrawColor(renderer, 92, 174, 235, 255);
    for (int axis = 0; axis < 3; ++axis) {
        render3d_draw_fixture_sphere_ring(
            renderer,
            view,
            state->body_b.position_m,
            state->sphere_radius_m,
            axis);
    }

    const BallRender3DProjectedPoint center_a = ball_render3d_project_point(view, state->body_a.position_m);
    const BallRender3DProjectedPoint center_b = ball_render3d_project_point(view, state->body_b.position_m);
    const int marker_px = 4;
    SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){center_a.x_px - marker_px, center_a.y_px},
        (BallRender3DProjectedPoint){center_a.x_px + marker_px, center_a.y_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){center_a.x_px, center_a.y_px - marker_px},
        (BallRender3DProjectedPoint){center_a.x_px, center_a.y_px + marker_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){center_b.x_px - marker_px, center_b.y_px},
        (BallRender3DProjectedPoint){center_b.x_px + marker_px, center_b.y_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){center_b.x_px, center_b.y_px - marker_px},
        (BallRender3DProjectedPoint){center_b.x_px, center_b.y_px + marker_px});

    if (state->last_sphere_contact.frame > 0) {
        const BallCollisionVec3 contact = state->last_sphere_contact.contact_point_m;
        const BallCollisionVec3 normal_end = ball_collision_geometry_vec3_add(
            contact,
            ball_collision_geometry_vec3_scale(state->last_sphere_contact.normal, 0.450));
        const BallRender3DProjectedPoint contact_px = ball_render3d_project_point(view, contact);
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px - marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px + marker_px});
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px + marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px - marker_px});
        SDL_SetRenderDrawColor(renderer, 92, 210, 124, 255);
        render3d_draw_line(renderer, contact_px, ball_render3d_project_point(view, normal_end));
    }

}

void ball_bounce_sim_render3d_draw_multi_sphere_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DMultiSphereRuntimeState* state) {
    if (renderer == NULL || view == NULL || state == NULL) {
        return;
    }

    static const SDL_Color colors[BALL_RIGID3D_MULTI_SPHERE_MAX_BODIES] = {
        {232, 202, 98, 255},
        {92, 174, 235, 255},
        {228, 112, 132, 255},
        {118, 214, 144, 255},
    };

    render3d_draw_basic_box(renderer, view);

    const int marker_px = 4;
    for (int i = 0; i < state->body_count; ++i) {
        const SDL_Color color = colors[i % BALL_RIGID3D_MULTI_SPHERE_MAX_BODIES];
        SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, color.a);
        for (int axis = 0; axis < 3; ++axis) {
            render3d_draw_fixture_sphere_ring(
                renderer,
                view,
                state->bodies[i].position_m,
                state->sphere_radius_m,
                axis);
        }
        const BallRender3DProjectedPoint center = ball_render3d_project_point(view, state->bodies[i].position_m);
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){center.x_px - marker_px, center.y_px},
            (BallRender3DProjectedPoint){center.x_px + marker_px, center.y_px});
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){center.x_px, center.y_px - marker_px},
            (BallRender3DProjectedPoint){center.x_px, center.y_px + marker_px});
    }

    if (state->last_sphere_contact.frame > 0) {
        const BallCollisionVec3 contact = state->last_sphere_contact.contact_point_m;
        const BallCollisionVec3 normal_end = ball_collision_geometry_vec3_add(
            contact,
            ball_collision_geometry_vec3_scale(state->last_sphere_contact.normal, 0.450));
        const BallRender3DProjectedPoint contact_px = ball_render3d_project_point(view, contact);
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px - marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px + marker_px});
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px + marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px - marker_px});
        SDL_SetRenderDrawColor(renderer, 92, 210, 124, 255);
        render3d_draw_line(renderer, contact_px, ball_render3d_project_point(view, normal_end));
    }

}

void ball_bounce_sim_render3d_draw_mixed_shape_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DMixedShapeRuntimeState* state) {
    if (renderer == NULL || view == NULL || state == NULL) {
        return;
    }

    static const SDL_Color colors[BALL_RIGID3D_MIXED_SHAPE_MAX_SPHERES] = {
        {232, 202, 98, 255},
        {92, 174, 235, 255},
        {228, 112, 132, 255},
    };

    render3d_draw_basic_box(renderer, view);

    SDL_SetRenderDrawColor(renderer, 186, 186, 196, 255);
    render3d_draw_wire_box_at(
        renderer,
        view,
        state->obstacle_box.position_m,
        state->obstacle_box.shape.data.box.half_extents_m);

    const int marker_px = 4;
    for (int i = 0; i < state->sphere_count; ++i) {
        const SDL_Color color = colors[i % BALL_RIGID3D_MIXED_SHAPE_MAX_SPHERES];
        SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, color.a);
        for (int axis = 0; axis < 3; ++axis) {
            render3d_draw_fixture_sphere_ring(
                renderer,
                view,
                state->spheres[i].position_m,
                state->sphere_radius_m,
                axis);
        }
        const BallRender3DProjectedPoint center = ball_render3d_project_point(view, state->spheres[i].position_m);
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){center.x_px - marker_px, center.y_px},
            (BallRender3DProjectedPoint){center.x_px + marker_px, center.y_px});
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){center.x_px, center.y_px - marker_px},
            (BallRender3DProjectedPoint){center.x_px, center.y_px + marker_px});
    }

    if (state->last_sphere_box_contact.frame > 0) {
        const BallCollisionVec3 contact = state->last_sphere_box_contact.contact_point_m;
        const BallCollisionVec3 normal_end = ball_collision_geometry_vec3_add(
            contact,
            ball_collision_geometry_vec3_scale(state->last_sphere_box_contact.normal, 0.450));
        const BallRender3DProjectedPoint contact_px = ball_render3d_project_point(view, contact);
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px - marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px + marker_px});
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px + marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px - marker_px});
        SDL_SetRenderDrawColor(renderer, 92, 210, 124, 255);
        render3d_draw_line(renderer, contact_px, ball_render3d_project_point(view, normal_end));
    }

}

void ball_bounce_sim_render3d_draw_dynamic_box_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DDynamicBoxRuntimeState* state) {
    if (renderer == NULL || view == NULL || state == NULL) {
        return;
    }

    render3d_draw_basic_box(renderer, view);

    SDL_SetRenderDrawColor(renderer, 235, 177, 92, 255);
    render3d_draw_wire_box_at(
        renderer,
        view,
        state->body.position_m,
        state->body.shape.data.box.half_extents_m);

    const int marker_px = 4;
    const BallRender3DProjectedPoint center = ball_render3d_project_point(view, state->body.position_m);
    SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){center.x_px - marker_px, center.y_px},
        (BallRender3DProjectedPoint){center.x_px + marker_px, center.y_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){center.x_px, center.y_px - marker_px},
        (BallRender3DProjectedPoint){center.x_px, center.y_px + marker_px});

    if (state->last_wall_contact.frame > 0) {
        const BallCollisionVec3 contact = state->last_wall_contact.position_after_m;
        const BallCollisionVec3 normal_end = ball_collision_geometry_vec3_add(
            contact,
            ball_collision_geometry_vec3_scale(state->last_wall_contact.normal, 0.450));
        const BallRender3DProjectedPoint contact_px = ball_render3d_project_point(view, contact);
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px - marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px + marker_px});
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px + marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px - marker_px});
        SDL_SetRenderDrawColor(renderer, 92, 210, 124, 255);
        render3d_draw_line(renderer, contact_px, ball_render3d_project_point(view, normal_end));
    }

}

void ball_bounce_sim_render3d_draw_rotating_dynamic_box_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DRotatingDynamicBoxRuntimeState* state) {
    if (renderer == NULL || view == NULL || state == NULL) {
        return;
    }

    render3d_draw_basic_box(renderer, view);

    SDL_SetRenderDrawColor(renderer, 235, 177, 92, 255);
    render3d_draw_oriented_wire_box_at(
        renderer,
        view,
        state->body.position_m,
        state->body.shape.data.box.half_extents_m,
        state->body.orientation);

    const int marker_px = 4;
    const BallRender3DProjectedPoint center = ball_render3d_project_point(view, state->body.position_m);
    SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){center.x_px - marker_px, center.y_px},
        (BallRender3DProjectedPoint){center.x_px + marker_px, center.y_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){center.x_px, center.y_px - marker_px},
        (BallRender3DProjectedPoint){center.x_px, center.y_px + marker_px});

    if (state->last_wall_contact.frame > 0) {
        const BallCollisionVec3 contact = state->last_wall_contact.contact_point_m;
        const BallCollisionVec3 normal_end = ball_collision_geometry_vec3_add(
            contact,
            ball_collision_geometry_vec3_scale(state->last_wall_contact.normal, 0.450));
        const BallCollisionVec3 offset_end = ball_collision_geometry_vec3_add(
            state->body.position_m,
            state->last_wall_contact.contact_offset_m);
        const BallRender3DProjectedPoint contact_px = ball_render3d_project_point(view, contact);
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px - marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px + marker_px});
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px + marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px - marker_px});
        SDL_SetRenderDrawColor(renderer, 92, 210, 124, 255);
        render3d_draw_line(renderer, contact_px, ball_render3d_project_point(view, normal_end));
        SDL_SetRenderDrawColor(renderer, 255, 207, 112, 255);
        render3d_draw_line(renderer, center, ball_render3d_project_point(view, offset_end));
    }

}

void ball_bounce_sim_render3d_draw_sphere_dynamic_box_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DSphereDynamicBoxRuntimeState* state) {
    if (renderer == NULL || view == NULL || state == NULL) {
        return;
    }

    render3d_draw_basic_box(renderer, view);

    SDL_SetRenderDrawColor(renderer, 235, 177, 92, 255);
    render3d_draw_wire_box_at(
        renderer,
        view,
        state->box.position_m,
        state->box.shape.data.box.half_extents_m);

    SDL_SetRenderDrawColor(renderer, 93, 184, 255, 255);
    for (int axis = 0; axis < 3; ++axis) {
        render3d_draw_fixture_sphere_ring(
            renderer,
            view,
            state->sphere.position_m,
            state->sphere.shape.data.sphere.radius_m,
            axis);
    }

    const int marker_px = 4;
    const BallRender3DProjectedPoint sphere_center = ball_render3d_project_point(view, state->sphere.position_m);
    const BallRender3DProjectedPoint box_center = ball_render3d_project_point(view, state->box.position_m);
    SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){sphere_center.x_px - marker_px, sphere_center.y_px},
        (BallRender3DProjectedPoint){sphere_center.x_px + marker_px, sphere_center.y_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){sphere_center.x_px, sphere_center.y_px - marker_px},
        (BallRender3DProjectedPoint){sphere_center.x_px, sphere_center.y_px + marker_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){box_center.x_px - marker_px, box_center.y_px},
        (BallRender3DProjectedPoint){box_center.x_px + marker_px, box_center.y_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){box_center.x_px, box_center.y_px - marker_px},
        (BallRender3DProjectedPoint){box_center.x_px, box_center.y_px + marker_px});

    if (state->last_sphere_box_contact.frame > 0) {
        const BallCollisionVec3 contact = state->last_sphere_box_contact.contact_point_m;
        const BallCollisionVec3 normal_end = ball_collision_geometry_vec3_add(
            contact,
            ball_collision_geometry_vec3_scale(state->last_sphere_box_contact.normal, 0.450));
        const BallRender3DProjectedPoint contact_px = ball_render3d_project_point(view, contact);
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px - marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px + marker_px});
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px + marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px - marker_px});
        SDL_SetRenderDrawColor(renderer, 92, 210, 124, 255);
        render3d_draw_line(renderer, contact_px, ball_render3d_project_point(view, normal_end));
    }

}

void ball_bounce_sim_render3d_draw_sphere_rotating_box_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DSphereRotatingBoxRuntimeState* state) {
    if (renderer == NULL || view == NULL || state == NULL) {
        return;
    }

    render3d_draw_basic_box(renderer, view);

    SDL_SetRenderDrawColor(renderer, 235, 177, 92, 255);
    render3d_draw_oriented_wire_box_at(
        renderer,
        view,
        state->box_runtime.body.position_m,
        state->box_runtime.body.shape.data.box.half_extents_m,
        state->box_runtime.body.orientation);

    SDL_SetRenderDrawColor(renderer, 93, 184, 255, 255);
    for (int axis = 0; axis < 3; ++axis) {
        render3d_draw_fixture_sphere_ring(
            renderer,
            view,
            state->sphere.position_m,
            state->sphere_radius_m,
            axis);
    }

    const int marker_px = 4;
    const BallRender3DProjectedPoint sphere_center = ball_render3d_project_point(view, state->sphere.position_m);
    const BallRender3DProjectedPoint box_center = ball_render3d_project_point(view, state->box_runtime.body.position_m);
    SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){sphere_center.x_px - marker_px, sphere_center.y_px},
        (BallRender3DProjectedPoint){sphere_center.x_px + marker_px, sphere_center.y_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){sphere_center.x_px, sphere_center.y_px - marker_px},
        (BallRender3DProjectedPoint){sphere_center.x_px, sphere_center.y_px + marker_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){box_center.x_px - marker_px, box_center.y_px},
        (BallRender3DProjectedPoint){box_center.x_px + marker_px, box_center.y_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){box_center.x_px, box_center.y_px - marker_px},
        (BallRender3DProjectedPoint){box_center.x_px, box_center.y_px + marker_px});

    const BallCollisionVec3 sphere_velocity_end = ball_collision_geometry_vec3_add(
        state->sphere.position_m,
        ball_collision_geometry_vec3_scale(state->sphere.velocity_mps, 0.180));
    SDL_SetRenderDrawColor(renderer, 93, 184, 255, 255);
    render3d_draw_line(renderer, sphere_center, ball_render3d_project_point(view, sphere_velocity_end));

    if (state->last_sphere_box_contact.frame > 0) {
        const BallCollisionVec3 contact = state->last_sphere_box_contact.contact_point_m;
        const BallCollisionVec3 normal_end = ball_collision_geometry_vec3_add(
            contact,
            ball_collision_geometry_vec3_scale(state->last_sphere_box_contact.normal_from_box_to_sphere, 0.450));
        const BallCollisionVec3 offset_end = ball_collision_geometry_vec3_add(
            state->box_runtime.body.position_m,
            state->last_sphere_box_contact.box_contact_offset_m);
        const BallRender3DProjectedPoint contact_px = ball_render3d_project_point(view, contact);
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px - marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px + marker_px});
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px + marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px - marker_px});
        SDL_SetRenderDrawColor(renderer, 92, 210, 124, 255);
        render3d_draw_line(renderer, contact_px, ball_render3d_project_point(view, normal_end));
        SDL_SetRenderDrawColor(renderer, 255, 207, 112, 255);
        render3d_draw_line(renderer, box_center, ball_render3d_project_point(view, offset_end));
    }

}

void ball_bounce_sim_render3d_draw_box_box_dynamic_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DBoxBoxDynamicRuntimeState* state) {
    if (renderer == NULL || view == NULL || state == NULL) {
        return;
    }

    render3d_draw_basic_box(renderer, view);

    SDL_SetRenderDrawColor(renderer, 235, 177, 92, 255);
    render3d_draw_oriented_wire_box_at(
        renderer,
        view,
        state->box_a_runtime.body.position_m,
        state->box_a_runtime.body.shape.data.box.half_extents_m,
        state->box_a_runtime.body.orientation);

    SDL_SetRenderDrawColor(renderer, 93, 184, 255, 255);
    render3d_draw_oriented_wire_box_at(
        renderer,
        view,
        state->box_b_runtime.body.position_m,
        state->box_b_runtime.body.shape.data.box.half_extents_m,
        state->box_b_runtime.body.orientation);

    const int marker_px = 4;
    const BallRender3DProjectedPoint center_a = ball_render3d_project_point(view, state->box_a_runtime.body.position_m);
    const BallRender3DProjectedPoint center_b = ball_render3d_project_point(view, state->box_b_runtime.body.position_m);
    SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){center_a.x_px - marker_px, center_a.y_px},
        (BallRender3DProjectedPoint){center_a.x_px + marker_px, center_a.y_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){center_a.x_px, center_a.y_px - marker_px},
        (BallRender3DProjectedPoint){center_a.x_px, center_a.y_px + marker_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){center_b.x_px - marker_px, center_b.y_px},
        (BallRender3DProjectedPoint){center_b.x_px + marker_px, center_b.y_px});
    render3d_draw_line(
        renderer,
        (BallRender3DProjectedPoint){center_b.x_px, center_b.y_px - marker_px},
        (BallRender3DProjectedPoint){center_b.x_px, center_b.y_px + marker_px});

    if (state->last_box_box_contact.frame > 0) {
        const BallCollisionVec3 contact = state->last_box_box_contact.contact_point_m;
        const BallCollisionVec3 normal_end = ball_collision_geometry_vec3_add(
            contact,
            ball_collision_geometry_vec3_scale(state->last_box_box_contact.normal_from_b_to_a, 0.450));
        const BallCollisionVec3 offset_a_end = ball_collision_geometry_vec3_add(
            state->box_a_runtime.body.position_m,
            state->last_box_box_contact.offset_a_m);
        const BallCollisionVec3 offset_b_end = ball_collision_geometry_vec3_add(
            state->box_b_runtime.body.position_m,
            state->last_box_box_contact.offset_b_m);
        const BallRender3DProjectedPoint contact_px = ball_render3d_project_point(view, contact);
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px - marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px + marker_px});
        render3d_draw_line(
            renderer,
            (BallRender3DProjectedPoint){contact_px.x_px - marker_px, contact_px.y_px + marker_px},
            (BallRender3DProjectedPoint){contact_px.x_px + marker_px, contact_px.y_px - marker_px});
        SDL_SetRenderDrawColor(renderer, 92, 210, 124, 255);
        render3d_draw_line(renderer, contact_px, ball_render3d_project_point(view, normal_end));
        SDL_SetRenderDrawColor(renderer, 255, 207, 112, 255);
        render3d_draw_line(renderer, center_a, ball_render3d_project_point(view, offset_a_end));
        SDL_SetRenderDrawColor(renderer, 93, 184, 255, 255);
        render3d_draw_line(renderer, center_b, ball_render3d_project_point(view, offset_b_end));
    }

}

void ball_bounce_sim_render3d_draw_multi_box_oriented_runtime(
    SDL_Renderer* renderer, const BallRender3DViewSummary* view, const BallRigid3DObbBodySet3D* state) {
    if (renderer == NULL || view == NULL || state == NULL) return;
    static const SDL_Color colors[BALL_RIGID3D_OBB_BODY_SET_CAPACITY] = {
        {235, 177, 92, 255}, {93, 184, 255, 255}, {218, 112, 145, 255}};
    render3d_draw_basic_box(renderer, view);
    for (int i=0;i<state->body_count;++i) {
        const BallRigidBody3D* body=&state->bodies[i].body;
        SDL_SetRenderDrawColor(renderer,colors[i].r,colors[i].g,colors[i].b,colors[i].a);
        render3d_draw_oriented_wire_box_at(renderer,view,body->position_m,body->shape.data.box.half_extents_m,body->orientation);
        const BallRender3DProjectedPoint c=ball_render3d_project_point(view,body->position_m);
        SDL_SetRenderDrawColor(renderer,255,255,255,255);
        render3d_draw_line(renderer,(BallRender3DProjectedPoint){c.x_px-3,c.y_px},(BallRender3DProjectedPoint){c.x_px+3,c.y_px});
        render3d_draw_line(renderer,(BallRender3DProjectedPoint){c.x_px,c.y_px-3},(BallRender3DProjectedPoint){c.x_px,c.y_px+3});
    }
    if (state->latest_pair_result.manifold_point_count > 0) {
        const BallCollisionVec3 point=state->latest_pair_result.contact_point_m;
        const BallRender3DProjectedPoint p=ball_render3d_project_point(view,point);
        const BallCollisionVec3 end=ball_collision_geometry_vec3_add(point,ball_collision_geometry_vec3_scale(state->latest_pair_result.normal_from_b_to_a,0.45));
        SDL_SetRenderDrawColor(renderer,255,255,255,255);
        render3d_draw_line(renderer,(BallRender3DProjectedPoint){p.x_px-4,p.y_px-4},(BallRender3DProjectedPoint){p.x_px+4,p.y_px+4});
        render3d_draw_line(renderer,(BallRender3DProjectedPoint){p.x_px-4,p.y_px+4},(BallRender3DProjectedPoint){p.x_px+4,p.y_px-4});
        SDL_SetRenderDrawColor(renderer,92,210,124,255);
        render3d_draw_line(renderer,p,ball_render3d_project_point(view,end));
    }
}

void ball_bounce_sim_render3d_draw_box_static_convex_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DBoxStaticConvexRuntimeState* state) {
    if (renderer == NULL || view == NULL || state == NULL) return;
    render3d_draw_basic_box(renderer, view);
    for (int f = 0; f < state->static_hull.face_count; ++f) {
        /* Gold is the intended ramp face; green is the other hull boundary. */
        if (f == 3) SDL_SetRenderDrawColor(renderer, 244, 198, 83, 255);
        else SDL_SetRenderDrawColor(renderer, 110, 205, 150, 255);
        const BallCollisionConvexHullFace3D* face = &state->static_hull.faces[f];
        for (int i = 0; i < face->vertex_count; ++i) {
            const BallCollisionVec3 a = ball_collision_geometry_vec3_add(state->static_hull_position_m, state->static_hull.local_vertices[face->vertex_indices[i]]);
            const BallCollisionVec3 b = ball_collision_geometry_vec3_add(state->static_hull_position_m, state->static_hull.local_vertices[face->vertex_indices[(i + 1) % face->vertex_count]]);
            render3d_draw_line(renderer, ball_render3d_project_point(view, a), ball_render3d_project_point(view, b));
        }
    }
    SDL_SetRenderDrawColor(renderer, 236, 170, 86, 255);
    render3d_draw_oriented_wire_box_at(renderer, view, state->dynamic_box.position_m, state->dynamic_box.shape.data.box.half_extents_m, state->dynamic_box.orientation);
    if (state->latest_contact.kind == BALL_CONVEX_PENETRATION_3D_OVERLAP) {
        const BallRender3DProjectedPoint p = ball_render3d_project_point(view, state->latest_contact.solver_point_m);
        const BallCollisionVec3 end = ball_collision_geometry_vec3_add(state->latest_contact.solver_point_m, ball_collision_geometry_vec3_scale(state->latest_contact.normal_from_a_to_b, 0.45));
        SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
        render3d_draw_line(renderer, (BallRender3DProjectedPoint){p.x_px-4,p.y_px-4}, (BallRender3DProjectedPoint){p.x_px+4,p.y_px+4});
        render3d_draw_line(renderer, (BallRender3DProjectedPoint){p.x_px-4,p.y_px+4}, (BallRender3DProjectedPoint){p.x_px+4,p.y_px-4});
        SDL_SetRenderDrawColor(renderer, 92, 210, 124, 255);
        render3d_draw_line(renderer, p, ball_render3d_project_point(view, end));
        const BallCollisionVec3 expected_end = ball_collision_geometry_vec3_add(
            state->latest_contact.solver_point_m,
            ball_collision_geometry_vec3_scale(state->expected_slope_normal_from_box, 0.45));
        SDL_SetRenderDrawColor(renderer, 92, 184, 230, 255);
        render3d_draw_line(renderer, p, ball_render3d_project_point(view, expected_end));
    }
}

static void render3d_draw_convex_hull_body(SDL_Renderer* renderer,const BallRender3DViewSummary* view,const BallRigid3DConvexBody* body,SDL_Color color){
    SDL_SetRenderDrawColor(renderer,color.r,color.g,color.b,color.a);
    for(int f=0;f<body->hull->face_count;++f){const BallCollisionConvexHullFace3D* face=&body->hull->faces[f];for(int i=0;i<face->vertex_count;++i){const BallCollisionVec3 local_a=ball_collision_geometry_vec3_sub(body->hull->local_vertices[face->vertex_indices[i]],body->hull->local_centroid_m);const BallCollisionVec3 local_b=ball_collision_geometry_vec3_sub(body->hull->local_vertices[face->vertex_indices[(i+1)%face->vertex_count]],body->hull->local_centroid_m);const BallCollisionVec3 a=ball_collision_geometry_vec3_add(body->body.position_m,render3d_quat_rotate(body->body.orientation,local_a));const BallCollisionVec3 b=ball_collision_geometry_vec3_add(body->body.position_m,render3d_quat_rotate(body->body.orientation,local_b));render3d_draw_line(renderer,ball_render3d_project_point(view,a),ball_render3d_project_point(view,b));}}
}
void ball_bounce_sim_render3d_draw_convex_pair_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DConvexPairRuntimeState* state) {
    if (renderer == NULL || view == NULL || state == NULL) return;
    render3d_draw_basic_box(renderer, view);
    render3d_draw_convex_hull_body(renderer, view, &state->body_a, (SDL_Color){242,176,84,255});
    render3d_draw_convex_hull_body(renderer, view, &state->body_b, (SDL_Color){106,201,232,255});
    if (state->contact_visual_frames_remaining > 0 && ball_convex_manifold_3d_validate(&state->latest_manifold)) {
        SDL_Color feature_color = {95,221,130,255};
        if (state->latest_manifold.feature_kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE)
            feature_color = (SDL_Color){224,116,238,255};
        else if (state->latest_manifold.feature_kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK)
            feature_color = (SDL_Color){245,205,84,255};
        SDL_SetRenderDrawColor(renderer, feature_color.r, feature_color.g, feature_color.b, feature_color.a);
        for (int i = 0; i < state->latest_manifold.point_count; ++i) {
            const BallRender3DProjectedPoint point = ball_render3d_project_point(
                view, state->latest_manifold.points[i].point_m);
            render3d_draw_line(renderer,
                (BallRender3DProjectedPoint){point.x_px-4,point.y_px-4},
                (BallRender3DProjectedPoint){point.x_px+4,point.y_px+4});
            render3d_draw_line(renderer,
                (BallRender3DProjectedPoint){point.x_px-4,point.y_px+4},
                (BallRender3DProjectedPoint){point.x_px+4,point.y_px-4});
        }
        const BallCollisionVec3 origin = state->latest_manifold.points[0].point_m;
        const BallCollisionVec3 end = ball_collision_geometry_vec3_add(origin,
            ball_collision_geometry_vec3_scale(state->latest_manifold.normal_from_a_to_b, 0.45));
        render3d_draw_line(renderer, ball_render3d_project_point(view, origin),
            ball_render3d_project_point(view, end));
    }
}

void ball_bounce_sim_render3d_draw_convex_world_runtime(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigid3DConvexWorldRuntimeState* state) {
    if (renderer == NULL || view == NULL || state == NULL) return;
    render3d_draw_basic_box(renderer, view);
    SDL_SetRenderDrawColor(renderer, 112, 122, 136, 255);
    render3d_draw_oriented_wire_box_at(renderer, view, state->floor.position_m,
        state->floor.shape.data.box.half_extents_m, state->floor.orientation);
    render3d_draw_convex_hull_body(renderer, view, &state->wedge,
        (SDL_Color){244, 198, 83, 255});
    render3d_draw_convex_hull_body(renderer, view, &state->lower_beveled,
        (SDL_Color){102, 205, 225, 255});
    SDL_SetRenderDrawColor(renderer, 235, 150, 102, 255);
    render3d_draw_oriented_wire_box_at(renderer, view, state->upper_box.position_m,
        state->upper_box.shape.data.box.half_extents_m, state->upper_box.orientation);
    SDL_SetRenderDrawColor(renderer, 218, 112, 175, 255);
    render3d_draw_oriented_wire_box_at(renderer, view, state->ramp_box.position_m,
        state->ramp_box.shape.data.box.half_extents_m, state->ramp_box.orientation);
    for (int manifold_index = 0;
        manifold_index < state->visual_manifold_count; ++manifold_index) {
        const BallConvexSupportManifold3D* manifold =
            &state->visual_manifolds[manifold_index];
        SDL_Color color = {95, 221, 130, 255};
        if (manifold->feature_kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE)
            color = (SDL_Color){224, 116, 238, 255};
        else if (manifold->feature_kind == BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK)
            color = (SDL_Color){245, 205, 84, 255};
        SDL_SetRenderDrawColor(renderer, color.r, color.g, color.b, color.a);
        for (int point_index = 0; point_index < manifold->point_count; ++point_index) {
            const BallRender3DProjectedPoint point = ball_render3d_project_point(
                view, manifold->points[point_index].point_m);
            render3d_draw_line(renderer,
                (BallRender3DProjectedPoint){point.x_px-3, point.y_px-3},
                (BallRender3DProjectedPoint){point.x_px+3, point.y_px+3});
            render3d_draw_line(renderer,
                (BallRender3DProjectedPoint){point.x_px-3, point.y_px+3},
                (BallRender3DProjectedPoint){point.x_px+3, point.y_px-3});
        }
    }
}

void ball_bounce_sim_render3d_draw_solver_fixture(
    SDL_Renderer* renderer,
    const BallRender3DFixtureSummary* summary) {
    if (renderer == NULL || summary == NULL) {
        return;
    }

    render3d_draw_basic_box(renderer, &summary->view);

    const BallRender3DViewSummary* view = &summary->view;
    const double marker_m = 0.080;
    const BallCollisionVec3 plane_corners[4] = {
        ball_collision_vec3(view->room_min_m.x, summary->plane_y_m, view->room_min_m.z),
        ball_collision_vec3(view->room_max_m.x, summary->plane_y_m, view->room_min_m.z),
        ball_collision_vec3(view->room_max_m.x, summary->plane_y_m, view->room_max_m.z),
        ball_collision_vec3(view->room_min_m.x, summary->plane_y_m, view->room_max_m.z),
    };
    SDL_SetRenderDrawColor(renderer, 82, 106, 132, 255);
    for (int i = 0; i < 4; ++i) {
        render3d_draw_line(
            renderer,
            ball_render3d_project_point(view, plane_corners[i]),
            ball_render3d_project_point(view, plane_corners[(i + 1) % 4]));
    }

    SDL_SetRenderDrawColor(renderer, 230, 195, 94, 255);
    for (int axis = 0; axis < 3; ++axis) {
        render3d_draw_fixture_sphere_ring(
            renderer,
            view,
            summary->sphere_center_m,
            summary->sphere_radius_m,
            axis);
    }

    SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
    const BallCollisionVec3 contact = summary->contact_point_m;
    render3d_draw_line(
        renderer,
        ball_render3d_project_point(view, ball_collision_vec3(contact.x - marker_m, contact.y, contact.z)),
        ball_render3d_project_point(view, ball_collision_vec3(contact.x + marker_m, contact.y, contact.z)));
    render3d_draw_line(
        renderer,
        ball_render3d_project_point(view, ball_collision_vec3(contact.x, contact.y - marker_m, contact.z)),
        ball_render3d_project_point(view, ball_collision_vec3(contact.x, contact.y + marker_m, contact.z)));
    render3d_draw_line(
        renderer,
        ball_render3d_project_point(view, ball_collision_vec3(contact.x, contact.y, contact.z - marker_m)),
        ball_render3d_project_point(view, ball_collision_vec3(contact.x, contact.y, contact.z + marker_m)));
    render3d_draw_line(
        renderer,
        ball_render3d_project_point(view, ball_collision_vec3(contact.x - marker_m, contact.y, contact.z - marker_m)),
        ball_render3d_project_point(view, ball_collision_vec3(contact.x + marker_m, contact.y, contact.z + marker_m)));

    SDL_SetRenderDrawColor(renderer, 92, 210, 124, 255);
    render3d_draw_line(renderer, summary->contact_point_px, summary->normal_end_px);

}
