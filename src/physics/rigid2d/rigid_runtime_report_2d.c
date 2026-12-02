// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_runtime_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool ball_rigid_runtime_report_append(char* buffer, size_t buffer_size, size_t* offset, const char* text) {
    if (buffer == NULL || offset == NULL || text == NULL || *offset >= buffer_size) {
        return false;
    }

    const int written = snprintf(buffer + *offset, buffer_size - *offset, "%s", text);
    if (written < 0 || (size_t)written >= buffer_size - *offset) {
        return false;
    }

    *offset += (size_t)written;
    return true;
}

static bool ball_rigid_runtime_report_is_finite_vec2(BallCollisionVec2 value) {
    return isfinite(value.x) && isfinite(value.y);
}

const char* ball_rigid_runtime_render_mode_name(int render_mode) {
    switch (render_mode) {
        case BALL_RIGID_RUNTIME_RENDER_COMPOUND:
            return "compound";
        case BALL_RIGID_RUNTIME_RENDER_POLYGON:
            return "polygon";
        case BALL_RIGID_RUNTIME_RENDER_BOX:
            return "box";
        case BALL_RIGID_RUNTIME_RENDER_OFF:
        default:
            return "off";
    }
}

int ball_rigid_runtime_parse_render_mode(const char* value, int* out_render_mode) {
    if (value == NULL || out_render_mode == NULL) {
        return 0;
    }
    if (strcmp(value, "off") == 0) {
        *out_render_mode = BALL_RIGID_RUNTIME_RENDER_OFF;
        return 1;
    }
    if (strcmp(value, "box") == 0) {
        *out_render_mode = BALL_RIGID_RUNTIME_RENDER_BOX;
        return 1;
    }
    if (strcmp(value, "polygon") == 0) {
        *out_render_mode = BALL_RIGID_RUNTIME_RENDER_POLYGON;
        return 1;
    }
    if (strcmp(value, "compound") == 0) {
        *out_render_mode = BALL_RIGID_RUNTIME_RENDER_COMPOUND;
        return 1;
    }
    return 0;
}

bool ball_rigid_runtime_write_summary(
    const BallRigidRuntime2D* runtime,
    char* buffer,
    size_t buffer_size) {
    if (!ball_rigid_runtime_validate(runtime) || buffer == NULL || buffer_size == 0) {
        return false;
    }

    size_t offset = 0;
    char world_summary[4096];
    BallRigidRuntimeContactSummary2D contact_summary;
    int written = snprintf(
        buffer,
        buffer_size,
        "rigid_runtime gate=%s mutation_owner=%s room=(%.3f,%.3f)m gravity_y=%.3fm/s2 drag=%.3f/s",
        runtime->gate_name,
        runtime->mutation_owner,
        runtime->room_width_m,
        runtime->room_height_m,
        runtime->gravity_y_mps2,
        runtime->linear_drag_per_second);
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }
    offset = (size_t)written;

    if (!ball_rigid_world_write_summary(&runtime->world, world_summary, sizeof(world_summary)) ||
        !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "\n") ||
        !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, world_summary)) {
        return false;
    }

    if (runtime->has_compound_body) {
        char compound_summary[2048];
        written = snprintf(
            compound_summary,
            sizeof(compound_summary),
            "\ncompound_body id=%d parts=%d pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s mass=%.3fkg inv_mass=%.3f inertia=%.3fkg_m2 inv_inertia=%.3f restitution=%.3f friction=%.3f local_com=(%.3f,%.3f)m local_aabb=(%.3f,%.3f)-(%.3f,%.3f)m",
            BALL_RIGID_RUNTIME_BODY_COMPOUND,
            runtime->compound_shape.part_count,
            runtime->compound_position_m.x,
            runtime->compound_position_m.y,
            runtime->compound_velocity_mps.x,
            runtime->compound_velocity_mps.y,
            runtime->compound_angle_rad,
            runtime->compound_angular_velocity_radps,
            runtime->compound_mass_properties.total_mass_kg,
            runtime->compound_mass_properties.inverse_mass,
            runtime->compound_mass_properties.inertia_kg_m2,
            runtime->compound_mass_properties.inverse_inertia,
            runtime->compound_material.restitution,
            runtime->compound_material.friction,
            runtime->compound_mass_properties.center_of_mass_m.x,
            runtime->compound_mass_properties.center_of_mass_m.y,
            runtime->compound_mass_properties.local_aabb.min_x,
            runtime->compound_mass_properties.local_aabb.min_y,
            runtime->compound_mass_properties.local_aabb.max_x,
            runtime->compound_mass_properties.local_aabb.max_y);
        if (written < 0 || (size_t)written >= sizeof(compound_summary) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, compound_summary)) {
            return false;
        }
    }

    if (!ball_rigid_runtime_generate_contacts(runtime, &contact_summary)) {
        return false;
    }

    char contact_count_summary[256];
    written = snprintf(
        contact_count_summary,
        sizeof(contact_count_summary),
        "\nruntime_contacts=%d\n"
        "runtime_wall_contacts=%d\n"
        "runtime_wall_left_contacts=%d\n"
        "runtime_wall_right_contacts=%d\n"
        "runtime_wall_floor_contacts=%d\n"
        "runtime_wall_ceiling_contacts=%d",
        contact_summary.total_count,
        contact_summary.total_count,
        contact_summary.wall_counts[BALL_ROOM_WALL_LEFT],
        contact_summary.wall_counts[BALL_ROOM_WALL_RIGHT],
        contact_summary.wall_counts[BALL_ROOM_WALL_FLOOR],
        contact_summary.wall_counts[BALL_ROOM_WALL_CEILING]);
    if (written < 0 || (size_t)written >= sizeof(contact_count_summary) ||
        !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, contact_count_summary)) {
        return false;
    }

    for (int i = 0; i < contact_summary.total_count; ++i) {
        char manifold_summary[512];
        if (!ball_contact_manifold_write_summary(
                &contact_summary.contacts[i],
                manifold_summary,
                sizeof(manifold_summary)) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "\n") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "runtime_contact[")) {
            return false;
        }

        char contact_prefix[32];
        written = snprintf(contact_prefix, sizeof(contact_prefix), "%d]=", i);
        if (written < 0 || (size_t)written >= sizeof(contact_prefix) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, contact_prefix) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, manifold_summary)) {
            return false;
        }
    }

    return true;
}

bool ball_rigid_runtime_write_solve_summary(
    const BallRigidRuntimeSolveSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        summary->contact_count < 0 ||
        !isfinite(summary->pre_position_m.x) ||
        !isfinite(summary->pre_position_m.y) ||
        !isfinite(summary->pre_velocity_mps.x) ||
        !isfinite(summary->pre_velocity_mps.y) ||
        !isfinite(summary->post_position_m.x) ||
        !isfinite(summary->post_position_m.y) ||
        !isfinite(summary->post_velocity_mps.x) ||
        !isfinite(summary->post_velocity_mps.y)) {
        return false;
    }

    size_t offset = 0;
    int written = snprintf(
        buffer,
        buffer_size,
        "box_pre pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s\n"
        "runtime_contacts=%d\n"
        "solved_contact_index=%d\n",
        summary->pre_position_m.x,
        summary->pre_position_m.y,
        summary->pre_velocity_mps.x,
        summary->pre_velocity_mps.y,
        summary->contact_count,
        summary->solved_contact_index);
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }
    offset = (size_t)written;

    if (summary->contact_count > 0) {
        char contact_summary[512];
        char solver_summary[512];
        if (!ball_contact_manifold_write_summary(&summary->contact, contact_summary, sizeof(contact_summary)) ||
            !ball_rigid_solver_result_write_summary(
                &summary->solver_result,
                summary->body_a_id,
                summary->body_b_id,
                solver_summary,
                sizeof(solver_summary)) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "runtime_contact[0]=") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, contact_summary) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "\n") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "runtime_solve[0]=") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, solver_summary) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "\n")) {
            return false;
        }
    }

    char post_summary[256];
    written = snprintf(
        post_summary,
        sizeof(post_summary),
        "box_post pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s\n"
        "box_angle=0.000rad angular_velocity=0.000rad/s\n"
        "runtime_friction_applied=0",
        summary->post_position_m.x,
        summary->post_position_m.y,
        summary->post_velocity_mps.x,
        summary->post_velocity_mps.y);
    if (written < 0 || (size_t)written >= sizeof(post_summary) ||
        !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, post_summary)) {
        return false;
    }

    return true;
}

bool ball_rigid_runtime_write_angular_solve_summary(
    const BallRigidRuntimeAngularSolveSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        summary->body_label == NULL ||
        summary->contact_count < 0 ||
        !isfinite(summary->pre_position_m.x) ||
        !isfinite(summary->pre_position_m.y) ||
        !isfinite(summary->pre_velocity_mps.x) ||
        !isfinite(summary->pre_velocity_mps.y) ||
        !isfinite(summary->pre_angle_rad) ||
        !isfinite(summary->pre_angular_velocity_radps) ||
        !isfinite(summary->post_position_m.x) ||
        !isfinite(summary->post_position_m.y) ||
        !isfinite(summary->post_velocity_mps.x) ||
        !isfinite(summary->post_velocity_mps.y) ||
        !isfinite(summary->post_angle_rad) ||
        !isfinite(summary->post_angular_velocity_radps)) {
        return false;
    }

    size_t offset = 0;
    int written = snprintf(
        buffer,
        buffer_size,
        "%s_pre pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s\n"
        "runtime_contacts=%d\n"
        "solved_contact_index=%d\n",
        summary->body_label,
        summary->pre_position_m.x,
        summary->pre_position_m.y,
        summary->pre_velocity_mps.x,
        summary->pre_velocity_mps.y,
        summary->pre_angle_rad,
        summary->pre_angular_velocity_radps,
        summary->contact_count,
        summary->solved_contact_index);
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }
    offset = (size_t)written;

    if (summary->contact_count > 0) {
        char contact_summary[512];
        char solver_summary[1024];
        if (!ball_contact_manifold_write_summary(&summary->contact, contact_summary, sizeof(contact_summary)) ||
            !ball_rigid_solver_angular_result_write_summary(
                &summary->solver_result,
                summary->body_a_id,
                summary->body_b_id,
                solver_summary,
                sizeof(solver_summary)) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "runtime_contact[0]=") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, contact_summary) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "\n") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "runtime_angular_solve[0]=") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, solver_summary) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "\n")) {
            return false;
        }
    }

    char post_summary[256];
    written = snprintf(
        post_summary,
        sizeof(post_summary),
        "%s_post pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s\n"
        "runtime_friction_applied=0",
        summary->body_label,
        summary->post_position_m.x,
        summary->post_position_m.y,
        summary->post_velocity_mps.x,
        summary->post_velocity_mps.y,
        summary->post_angle_rad,
        summary->post_angular_velocity_radps);
    if (written < 0 || (size_t)written >= sizeof(post_summary) ||
        !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, post_summary)) {
        return false;
    }

    return true;
}

bool ball_rigid_runtime_write_friction_solve_summary(
    const BallRigidRuntimeFrictionSolveSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        summary->body_label == NULL ||
        summary->contact_count < 0 ||
        !isfinite(summary->pre_position_m.x) ||
        !isfinite(summary->pre_position_m.y) ||
        !isfinite(summary->pre_velocity_mps.x) ||
        !isfinite(summary->pre_velocity_mps.y) ||
        !isfinite(summary->pre_angle_rad) ||
        !isfinite(summary->pre_angular_velocity_radps) ||
        !isfinite(summary->post_position_m.x) ||
        !isfinite(summary->post_position_m.y) ||
        !isfinite(summary->post_velocity_mps.x) ||
        !isfinite(summary->post_velocity_mps.y) ||
        !isfinite(summary->post_angle_rad) ||
        !isfinite(summary->post_angular_velocity_radps)) {
        return false;
    }

    size_t offset = 0;
    int written = snprintf(
        buffer,
        buffer_size,
        "%s_pre pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s\n"
        "runtime_contacts=%d\n"
        "solved_contact_index=%d\n",
        summary->body_label,
        summary->pre_position_m.x,
        summary->pre_position_m.y,
        summary->pre_velocity_mps.x,
        summary->pre_velocity_mps.y,
        summary->pre_angle_rad,
        summary->pre_angular_velocity_radps,
        summary->contact_count,
        summary->solved_contact_index);
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }
    offset = (size_t)written;

    if (summary->contact_count > 0) {
        char contact_summary[512];
        char angular_summary[1024];
        char friction_summary[1024];
        if (!ball_contact_manifold_write_summary(&summary->contact, contact_summary, sizeof(contact_summary)) ||
            !ball_rigid_solver_angular_result_write_summary(
                &summary->solver_result.normal,
                summary->body_a_id,
                summary->body_b_id,
                angular_summary,
                sizeof(angular_summary)) ||
            !ball_rigid_solver_friction_result_write_summary(
                &summary->solver_result,
                summary->body_a_id,
                summary->body_b_id,
                friction_summary,
                sizeof(friction_summary)) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "runtime_contact[0]=") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, contact_summary) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "\n") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "runtime_angular_solve[0]=") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, angular_summary) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "\n") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "runtime_friction_solve[0]=") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, friction_summary) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "\n")) {
            return false;
        }
    }

    char post_summary[256];
    written = snprintf(
        post_summary,
        sizeof(post_summary),
        "%s_post pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s\n"
        "runtime_friction_applied=%d",
        summary->body_label,
        summary->post_position_m.x,
        summary->post_position_m.y,
        summary->post_velocity_mps.x,
        summary->post_velocity_mps.y,
        summary->post_angle_rad,
        summary->post_angular_velocity_radps,
        summary->solver_result.friction_applied ? 1 : 0);
    if (written < 0 || (size_t)written >= sizeof(post_summary) ||
        !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, post_summary)) {
        return false;
    }

    return true;
}

bool ball_rigid_runtime_write_compound_friction_solve_summary(
    const BallRigidRuntimeCompoundFrictionSolveSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        summary->contact_count < 0 ||
        !ball_rigid_runtime_report_is_finite_vec2(summary->pre_position_m) ||
        !ball_rigid_runtime_report_is_finite_vec2(summary->pre_center_of_mass_m) ||
        !ball_rigid_runtime_report_is_finite_vec2(summary->pre_velocity_mps) ||
        !isfinite(summary->pre_angle_rad) ||
        !isfinite(summary->pre_angular_velocity_radps) ||
        !ball_rigid_runtime_report_is_finite_vec2(summary->post_position_m) ||
        !ball_rigid_runtime_report_is_finite_vec2(summary->post_center_of_mass_m) ||
        !ball_rigid_runtime_report_is_finite_vec2(summary->post_velocity_mps) ||
        !isfinite(summary->post_angle_rad) ||
        !isfinite(summary->post_angular_velocity_radps)) {
        return false;
    }

    size_t offset = 0;
    int written = snprintf(
        buffer,
        buffer_size,
        "compound_pre pos=(%.3f,%.3f)m com=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s\n"
        "compound_runtime_contacts=%d\n"
        "solved_contact_index=%d\n"
        "solved_part_index=%d\n"
        "solved_part_shape=%s\n",
        summary->pre_position_m.x,
        summary->pre_position_m.y,
        summary->pre_center_of_mass_m.x,
        summary->pre_center_of_mass_m.y,
        summary->pre_velocity_mps.x,
        summary->pre_velocity_mps.y,
        summary->pre_angle_rad,
        summary->pre_angular_velocity_radps,
        summary->contact_count,
        summary->solved_contact_index,
        summary->solved_part_index,
        ball_collision_shape_kind_name(summary->solved_part_shape_kind));
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }
    offset = (size_t)written;

    if (summary->contact_count > 0) {
        char contact_summary[512];
        char angular_summary[1024];
        char friction_summary[1024];
        if (!ball_contact_manifold_write_summary(
                &summary->contact_record.manifold,
                contact_summary,
                sizeof(contact_summary)) ||
            !ball_rigid_solver_angular_result_write_summary(
                &summary->solver_result.normal,
                summary->body_a_id,
                summary->body_b_id,
                angular_summary,
                sizeof(angular_summary)) ||
            !ball_rigid_solver_friction_result_write_summary(
                &summary->solver_result,
                summary->body_a_id,
                summary->body_b_id,
                friction_summary,
                sizeof(friction_summary)) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "compound_runtime_contact[0]=part=")) {
            return false;
        }

        char part_prefix[64];
        written = snprintf(
            part_prefix,
            sizeof(part_prefix),
            "%d part_shape=%s ",
            summary->contact_record.part_index,
            ball_collision_shape_kind_name(summary->contact_record.part_shape_kind));
        if (written < 0 || (size_t)written >= sizeof(part_prefix) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, part_prefix) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, contact_summary) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "\n") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "compound_runtime_angular_solve[0]=") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, angular_summary) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "\n") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "compound_runtime_friction_solve[0]=") ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, friction_summary) ||
            !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, "\n")) {
            return false;
        }
    }

    char post_summary[512];
    written = snprintf(
        post_summary,
        sizeof(post_summary),
        "compound_post pos=(%.3f,%.3f)m com=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_velocity=%.3frad/s\n"
        "compound_runtime_friction_applied=%d",
        summary->post_position_m.x,
        summary->post_position_m.y,
        summary->post_center_of_mass_m.x,
        summary->post_center_of_mass_m.y,
        summary->post_velocity_mps.x,
        summary->post_velocity_mps.y,
        summary->post_angle_rad,
        summary->post_angular_velocity_radps,
        summary->solver_result.friction_applied ? 1 : 0);
    if (written < 0 || (size_t)written >= sizeof(post_summary) ||
        !ball_rigid_runtime_report_append(buffer, buffer_size, &offset, post_summary)) {
        return false;
    }

    return true;
}
