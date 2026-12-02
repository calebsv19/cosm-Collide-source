// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_random_scene_2d.h"

#include <stdio.h>
#include <string.h>

static bool ball_rigid_random_scene_append(char* buffer, size_t buffer_size, size_t* offset, const char* text) {
    if (buffer == NULL || buffer_size == 0 || offset == NULL || text == NULL || *offset >= buffer_size) {
        return false;
    }
    const size_t remaining = buffer_size - *offset;
    const int written = snprintf(buffer + *offset, remaining, "%s", text);
    if (written < 0 || (size_t)written >= remaining) {
        return false;
    }
    *offset += (size_t)written;
    return true;
}

bool ball_rigid_random_scene_runtime_report_write(
    const BallRigidRandomSceneRuntime2D* runtime,
    const char* reason,
    char* buffer,
    size_t buffer_size) {
    if (runtime == NULL ||
        reason == NULL ||
        reason[0] == '\0' ||
        buffer == NULL ||
        buffer_size == 0 ||
        runtime->scene.body_count <= 0 ||
        strcmp(runtime->scene.config.profile_name, ball_rigid_random_scene_default_profile_name()) != 0) {
        return false;
    }

    size_t offset = 0;
    char line[1024];
    int written = snprintf(
        line,
        sizeof(line),
        "random_scene_run_report reason=%s profile=%s seed=0x%016llx frames=%d bodies=%d contacts=%d last_contacts=%d escaped_bodies=%d invalid_numbers=%d max_overlap=%.3fm total_normal_impulse=%.3fkg_mps total_correction_depth=%.3fm\n",
        reason,
        runtime->scene.config.profile_name,
        (unsigned long long)runtime->scene.config.seed,
        runtime->frame_index,
        runtime->scene.body_count,
        runtime->total_contacts_solved,
        runtime->last_contact_count,
        runtime->escaped_body_count,
        runtime->invalid_number_count,
        runtime->max_overlap_m,
        runtime->total_normal_impulse_kg_mps,
        runtime->total_correction_depth_m);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_run_exact_ccd_comparison_wall_resting_solver frames=%d contacts=%d multi_point=%d static_hold=%d angular_reduced=%d sleep_eligible=%d max_abs_angular_before=%.3fradps max_abs_angular_after=%.3fradps runtime_scope=explicit_exact_ccd_comparison_only\n",
        runtime->exact_ccd_wall_resting_solver_frame_count,
        runtime->exact_ccd_wall_resting_solver_contact_count,
        runtime->exact_ccd_wall_resting_solver_multi_point_count,
        runtime->exact_ccd_wall_resting_solver_static_hold_count,
        runtime->exact_ccd_wall_resting_solver_angular_reduced_count,
        runtime->exact_ccd_wall_resting_solver_sleep_eligible_count,
        runtime->exact_ccd_wall_resting_solver_max_abs_angular_before_radps,
        runtime->exact_ccd_wall_resting_solver_max_abs_angular_after_radps);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_run_exact_ccd_comparison_resting_scan candidates=%d no_contact=%d static_or_wall=%d penetration_too_deep=%d normal_speed_too_fast=%d relative_speed_too_fast=%d angular_too_fast=%d one_point_contacts=%d applied=%d max_abs_angular=%.3fradps runtime_scope=explicit_exact_ccd_comparison_only\n",
        runtime->exact_ccd_resting_scan_pair_candidates,
        runtime->exact_ccd_resting_scan_no_contact,
        runtime->exact_ccd_resting_scan_static_or_wall,
        runtime->exact_ccd_resting_scan_penetration_too_deep,
        runtime->exact_ccd_resting_scan_normal_speed_too_fast,
        runtime->exact_ccd_resting_scan_relative_speed_too_fast,
        runtime->exact_ccd_resting_scan_angular_too_fast,
        runtime->exact_ccd_resting_scan_one_point_contact,
        runtime->exact_ccd_resting_scan_applied,
        runtime->exact_ccd_resting_scan_max_abs_angular_radps);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_run_exact_ccd_comparison_resting_solver frames=%d contacts=%d warm_started=%d static_hold=%d sleep_eligible=%d runtime_scope=explicit_exact_ccd_comparison_only\n",
        runtime->exact_ccd_resting_solver_frame_count,
        runtime->exact_ccd_resting_solver_contact_count,
        runtime->exact_ccd_resting_solver_warm_start_count,
        runtime->exact_ccd_resting_solver_static_hold_count,
        runtime->exact_ccd_resting_solver_sleep_eligible_count);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_run_toi frames=%d toi_frames=%d toi_hit_frames=%d fallback_frames=%d current_frame=%d current_kind=%d current_body_a=%d current_body_b=%d current_wall=%d current_toi=%.6fs current_first_segment=%.6fs current_remaining=%.6fs current_contacts=%d worst_frame=%d worst_kind=%d worst_body_a=%d worst_body_b=%d worst_wall=%d worst_toi=%.6fs worst_score=%.3f\n",
        runtime->frame_index,
        runtime->toi_frame_count,
        runtime->toi_hit_frame_count,
        runtime->toi_fallback_frame_count,
        runtime->current_toi_frame.frame_index,
        runtime->current_toi_frame.hit_kind,
        runtime->current_toi_frame.body_a_id,
        runtime->current_toi_frame.body_b_id,
        runtime->current_toi_frame.wall_id,
        runtime->current_toi_frame.toi_s,
        runtime->current_toi_frame.first_segment_dt_s,
        runtime->current_toi_frame.remaining_dt_s,
        runtime->current_toi_frame.contact_count,
        runtime->worst_toi_frame.frame_index,
        runtime->worst_toi_frame.hit_kind,
        runtime->worst_toi_frame.body_a_id,
        runtime->worst_toi_frame.body_b_id,
        runtime->worst_toi_frame.wall_id,
        runtime->worst_toi_frame.toi_s,
        runtime->worst_toi_frame.risk_score);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_run_adaptive frames=%d escalated_frames=%d medium_frames=%d high_frames=%d total_substeps=%d max_substeps=%d last_substeps=%d current_frame=%d current_contacts=%d current_risk_score=%.3f current_requested_substeps=%d current_applied_substeps=%d worst_frame=%d worst_requested_substeps=%d worst_applied_substeps=%d worst_score=%.3f\n",
        runtime->frame_index,
        runtime->adaptive_frame_count,
        runtime->medium_adaptive_frame_count,
        runtime->high_adaptive_frame_count,
        runtime->adaptive_substep_total,
        runtime->max_adaptive_substeps,
        runtime->last_adaptive_substeps,
        runtime->current_adaptive_frame.frame_index,
        runtime->current_adaptive_frame.contact_count,
        runtime->current_adaptive_frame.risk_frame.worst_score,
        runtime->current_adaptive_frame.requested_substeps,
        runtime->current_adaptive_frame.applied_substeps,
        runtime->worst_adaptive_frame.frame_index,
        runtime->worst_adaptive_frame.requested_substeps,
        runtime->worst_adaptive_frame.applied_substeps,
        runtime->worst_adaptive_frame.risk_frame.worst_score);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_run_risk frames=%d medium_frames=%d high_frames=%d current_frame=%d current_kind=%d current_body_a=%d current_body_b=%d current_wall=%d current_score=%.3f current_substeps=%d worst_frame=%d worst_kind=%d worst_body_a=%d worst_body_b=%d worst_wall=%d worst_score=%.3f worst_substeps=%d worst_projected_overlap=%.3fm worst_current_overlap=%.3fm worst_relative_speed=%.3fm/s\n",
        runtime->risk_frame_count,
        runtime->medium_risk_frame_count,
        runtime->high_risk_frame_count,
        runtime->current_risk_frame.frame_index,
        runtime->current_risk_frame.worst_kind,
        runtime->current_risk_frame.worst_body_a_id,
        runtime->current_risk_frame.worst_body_b_id,
        runtime->current_risk_frame.worst_wall_id,
        runtime->current_risk_frame.worst_score,
        runtime->current_risk_frame.recommended_substeps,
        runtime->worst_risk_frame.frame_index,
        runtime->worst_risk_frame.worst_kind,
        runtime->worst_risk_frame.worst_body_a_id,
        runtime->worst_risk_frame.worst_body_b_id,
        runtime->worst_risk_frame.worst_wall_id,
        runtime->worst_risk_frame.worst_score,
        runtime->worst_risk_frame.recommended_substeps,
        runtime->worst_risk_frame.worst_projected_overlap_m,
        runtime->worst_risk_frame.worst_current_overlap_m,
        runtime->worst_risk_frame.max_relative_speed_mps);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_run_exact_ccd policy=%s attempts=%d solves=%d proxy_fallbacks=%d misses=%d current_exact_selected=%d current_proxy_guard=%d current_staged_contacts=%d current_staged_impulse=%.3fkg_mps current_staged_correction=%.3fm\n",
        runtime->exact_ccd_visual_policy_enabled ? "explicit_exact_ccd_comparison" : "contact_world_default",
        runtime->exact_ccd_attempt_frame_count,
        runtime->exact_ccd_solve_frame_count,
        runtime->exact_ccd_proxy_fallback_frame_count,
        runtime->exact_ccd_miss_frame_count,
        runtime->current_toi_frame.exact_source_selected,
        runtime->current_toi_frame.proxy_guard_selected,
        runtime->current_toi_frame.staged_contact_count,
        runtime->current_toi_frame.staged_solve_impulse_kg_mps,
        runtime->current_toi_frame.staged_solve_correction_m);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_run_feedback render_frames=%d last_ticks=%d max_ticks=%d max_ticks_per_render=%d slowdown_events=%d dropped_ticks=%d dropped_time=%.6fs last_dropped_time=%.6fs policy=bounded_catchup_drop_backlog visible_window_title=1 visible_effort_strip=1\n",
        runtime->feedback_render_frame_count,
        runtime->feedback_last_ticks_this_render,
        runtime->feedback_max_ticks_this_render,
        runtime->feedback_max_ticks_per_render,
        runtime->feedback_slowdown_event_count,
        runtime->feedback_dropped_tick_count,
        runtime->feedback_dropped_time_s,
        runtime->feedback_last_dropped_time_s);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_run_replay command=\"./build/clang/ball_bounce_sim --rigid-random-scene --rigid-random-seed=0x%016llx --rigid-random-profile=%s\"\n",
        (unsigned long long)runtime->scene.config.seed,
        runtime->scene.config.profile_name);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_run_step_replay command=\"./build/clang/ball_bounce_sim --rigid-random-scene-step-summary=%s --rigid-random-seed=0x%016llx --rigid-random-profile=%s\"\n",
        runtime->scene.config.profile_name,
        (unsigned long long)runtime->scene.config.seed,
        runtime->scene.config.profile_name);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    for (int i = 0; i < runtime->scene.body_count; ++i) {
        const BallRigidRandomSceneBodyDescriptor2D* initial = &runtime->scene.bodies[i];
        const BallRigidBody2D* current = &runtime->bodies[i];
        written = snprintf(
            line,
            sizeof(line),
            "random_scene_run_body[%d]=id=%d role=%s fixture=%s shape_family=%s initial_pos=(%.3f,%.3f)m initial_vel=(%.3f,%.3f)m/s initial_angle=%.3frad initial_angular_vel=%.3frad/s current_pos=(%.3f,%.3f)m current_vel=(%.3f,%.3f)m/s current_angle=%.3frad current_angular_vel=%.3frad/s mass=%.3fkg inertia=%.3fkg_m2 parts=%d vertices=%d\n",
            i,
            initial->body_id,
            initial->role,
            initial->fixture_label,
            initial->shape_family,
            initial->position_m.x,
            initial->position_m.y,
            initial->velocity_mps.x,
            initial->velocity_mps.y,
            initial->angle_rad,
            initial->angular_velocity_radps,
            current->position_m.x,
            current->position_m.y,
            current->velocity_mps.x,
            current->velocity_mps.y,
            current->angle_rad,
            current->angular_velocity_radps,
            initial->mass_kg,
            initial->inertia_kg_m2,
            initial->compound_part_count,
            initial->polygon_vertex_count);
        if (written < 0 || (size_t)written >= sizeof(line) ||
            !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    return ball_rigid_random_scene_append(
        buffer,
        buffer_size,
        &offset,
        "random_scene_run_report_scope trigger=quit_reset_or_suspicious local_private_output=1 worker=deferred shared_api=deferred runtime_default=contact_world_cutover runtime_behavior=contact_world_default_or_explicit_exact_ccd_comparison feedback=window_title_effort_strip_and_backlog_counters");
}

bool ball_rigid_random_scene_write_summary(
    const BallRigidRandomScene2D* scene,
    char* buffer,
    size_t buffer_size) {
    if (scene == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        scene->body_count <= 0 ||
        scene->body_count != scene->world.body_count ||
        strcmp(scene->config.profile_name, ball_rigid_random_scene_default_profile_name()) != 0) {
        return false;
    }

    size_t offset = 0;
    char line[1024];
    int written = snprintf(
        line,
        sizeof(line),
        "random_scene profile=%s seed=0x%016llx bodies=%d compounds=%d polygons=%d proxies=%d room=(%.3f,%.3f)m gravity=%.3fm/s2 fixed_dt=%.6fs restitution=%.3f friction=%.3f rng_final=0x%016llx\n",
        scene->config.profile_name,
        (unsigned long long)scene->config.seed,
        scene->body_count,
        scene->compound_body_count,
        scene->polygon_body_count,
        scene->proxy_shape_count,
        scene->config.room_width_m,
        scene->config.room_height_m,
        scene->config.gravity_y_mps2,
        scene->config.fixed_dt_s,
        scene->config.restitution,
        scene->config.friction,
        (unsigned long long)scene->generator_final_state);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    for (int i = 0; i < scene->body_count; ++i) {
        const BallRigidRandomSceneBodyDescriptor2D* body = &scene->bodies[i];
        written = snprintf(
            line,
            sizeof(line),
            "random_scene_body[%d]=id=%d role=%s fixture=%s shape_family=%s world_shape=%s parts=%d vertices=%d pos=(%.3f,%.3f)m vel=(%.3f,%.3f)m/s angle=%.3frad angular_vel=%.3frad/s mass=%.3fkg inertia=%.3fkg_m2 aabb=(%.3f,%.3f)-(%.3f,%.3f)m\n",
            i,
            body->body_id,
            body->role,
            body->fixture_label,
            body->shape_family,
            ball_collision_shape_kind_name(body->world_shape_kind),
            body->compound_part_count,
            body->polygon_vertex_count,
            body->position_m.x,
            body->position_m.y,
            body->velocity_mps.x,
            body->velocity_mps.y,
            body->angle_rad,
            body->angular_velocity_radps,
            body->mass_kg,
            body->inertia_kg_m2,
            body->local_aabb.min_x,
            body->local_aabb.min_y,
            body->local_aabb.max_x,
            body->local_aabb.max_y);
        if (written < 0 || (size_t)written >= sizeof(line) ||
            !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_replay command=\"./build/clang/ball_bounce_sim --rigid-random-scene --rigid-random-seed=0x%016llx --rigid-random-profile=%s\"\n",
        (unsigned long long)scene->config.seed,
        scene->config.profile_name);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    return ball_rigid_random_scene_append(
        buffer,
        buffer_size,
        &offset,
        "random_scene_scope contacts=deferred step=deferred sdl=deferred reports=deferred worker=deferred shared_api=deferred runtime_default=unchanged runtime_behavior=seeded_fixture_summary_only");
}

bool ball_rigid_random_scene_step_summary_write(
    const BallRigidRandomSceneStepSummary2D* summary,
    char* buffer,
    size_t buffer_size) {
    if (summary == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        summary->scene.body_count <= 0 ||
        summary->sample_count <= 0 ||
        summary->sample_count > BALL_RIGID_RANDOM_SCENE_STEP_MAX_SAMPLES ||
        strcmp(summary->scene.config.profile_name, ball_rigid_random_scene_default_profile_name()) != 0) {
        return false;
    }

    size_t offset = 0;
    char line[1024];
    int written = snprintf(
        line,
        sizeof(line),
        "random_scene_step profile=%s seed=0x%016llx frames=%d fixed_dt=%.6fs sample_stride=%d samples=%d bodies=%d contacts=%d frames_with_contacts=%d max_contacts=%d final_contacts=%d max_overlap=%.3fm total_normal_impulse=%.3fkg_mps total_correction_depth=%.3fm escaped_bodies=%d invalid_numbers=%d energy_initial=%.3fJ energy_final=%.3fJ energy_ratio=%.6f\n",
        summary->scene.config.profile_name,
        (unsigned long long)summary->scene.config.seed,
        summary->frame_count,
        summary->scene.config.fixed_dt_s,
        summary->sample_stride,
        summary->sample_count,
        summary->scene.body_count,
        summary->total_contacts_solved,
        summary->frames_with_contacts,
        summary->max_contacts_per_frame,
        summary->final_contact_count,
        summary->max_overlap_m,
        summary->total_normal_impulse_kg_mps,
        summary->total_correction_depth_m,
        summary->escaped_body_count,
        summary->invalid_number_count,
        summary->kinetic_energy_initial_j,
        summary->kinetic_energy_final_j,
        summary->kinetic_energy_ratio);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_step_risk frames=%d medium_frames=%d high_frames=%d worst_frame=%d worst_kind=%d worst_body_a=%d worst_body_b=%d worst_wall=%d worst_score=%.3f recommended_substeps=%d max_relative_speed=%.3fm/s max_motion_fraction=%.3f projected_overlap=%.3fm current_overlap=%.3fm smallest_extent=%.3fm\n",
        summary->risk_frame_count,
        summary->medium_risk_frame_count,
        summary->high_risk_frame_count,
        summary->worst_risk_frame.frame_index,
        summary->worst_risk_frame.worst_kind,
        summary->worst_risk_frame.worst_body_a_id,
        summary->worst_risk_frame.worst_body_b_id,
        summary->worst_risk_frame.worst_wall_id,
        summary->worst_risk_frame.worst_score,
        summary->worst_risk_frame.recommended_substeps,
        summary->worst_risk_frame.max_relative_speed_mps,
        summary->worst_risk_frame.max_motion_fraction,
        summary->worst_risk_frame.worst_projected_overlap_m,
        summary->worst_risk_frame.worst_current_overlap_m,
        summary->worst_risk_frame.smallest_extent_m);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_step_ccd_bridge runtime=contact_world_pair_toi frames=%d candidates=%d discrete_misses=%d toi_contacts=%d solver_contacts=%d proxy_box_contacts=%d exact_polygon_contacts=%d rotated_exact_polygon_contacts=%d mixed_shape_exact_polygon_contacts=%d compound_exact_polygon_contacts=%d compound_part_tests=%d compound_part_contacts=%d compound_stored_contacts=%d compound_reduced_contacts=%d compound_pending=%d\n",
        summary->contact_world_ccd_pair_frame_count,
        summary->contact_world_ccd_pair_candidate_count,
        summary->contact_world_ccd_pair_discrete_miss_count,
        summary->contact_world_ccd_pair_toi_contact_count,
        summary->contact_world_ccd_pair_solver_contact_count,
        summary->contact_world_ccd_pair_proxy_box_contact_count,
        summary->contact_world_ccd_pair_exact_polygon_contact_count,
        summary->contact_world_ccd_pair_rotated_exact_polygon_contact_count,
        summary->contact_world_ccd_pair_mixed_shape_exact_polygon_contact_count,
        summary->contact_world_ccd_pair_compound_exact_polygon_contact_count,
        summary->contact_world_ccd_pair_compound_part_test_count,
        summary->contact_world_ccd_pair_compound_part_contact_count,
        summary->contact_world_ccd_pair_compound_stored_contact_count,
        summary->contact_world_ccd_pair_compound_reduced_contact_count,
        summary->contact_world_ccd_pair_compound_pending_count);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_step_trace frames=%d stride=%d source=promoted_contact_world fields=contacts,risk,body_state\n",
        summary->trace_frame_count,
        summary->sample_stride);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }
    for (int i = 0; i < summary->trace_frame_count; ++i) {
        const BallRigidRandomSceneStepTraceFrame2D* trace = &summary->trace_frames[i];
        written = snprintf(
            line,
            sizeof(line),
            "random_scene_step_trace[%d]=frame=%d time=%.6fs contacts=%d risk_kind=%d risk_body_a=%d risk_body_b=%d risk_wall=%d risk_score=%.3f recommended_substeps=%d projected_overlap=%.3fm current_overlap=%.3fm b0_pos=(%.3f,%.3f)m b0_vel=(%.3f,%.3f)m/s b0_angle=%.3frad b0_angular_velocity=%.3frad/s blast_pos=(%.3f,%.3f)m blast_vel=(%.3f,%.3f)m/s blast_angle=%.3frad blast_angular_velocity=%.3frad/s\n",
            i,
            trace->frame_index,
            trace->time_s,
            trace->contact_count,
            trace->risk_kind,
            trace->risk_body_a_id,
            trace->risk_body_b_id,
            trace->risk_wall_id,
            trace->risk_score,
            trace->recommended_substeps,
            trace->projected_overlap_m,
            trace->current_overlap_m,
            trace->first_body_x_m,
            trace->first_body_y_m,
            trace->first_body_vx_mps,
            trace->first_body_vy_mps,
            trace->first_body_angle_rad,
            trace->first_body_angular_velocity_radps,
            trace->last_body_x_m,
            trace->last_body_y_m,
            trace->last_body_vx_mps,
            trace->last_body_vy_mps,
            trace->last_body_angle_rad,
            trace->last_body_angular_velocity_radps);
        if (written < 0 || (size_t)written >= sizeof(line) ||
            !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    for (int i = 0; i < summary->sample_count; ++i) {
        const BallRigidRandomSceneStepSample2D* sample = &summary->samples[i];
        written = snprintf(
            line,
            sizeof(line),
            "random_scene_step_sample[%d]=frame=%d time=%.6fs contacts=%d b0_pos=(%.3f,%.3f)m b0_vel=(%.3f,%.3f)m/s b0_angle=%.3frad b0_angular_velocity=%.3frad/s blast_pos=(%.3f,%.3f)m blast_vel=(%.3f,%.3f)m/s blast_angle=%.3frad blast_angular_velocity=%.3frad/s\n",
            i,
            sample->frame_index,
            sample->time_s,
            sample->contact_count,
            sample->first_body_position_m.x,
            sample->first_body_position_m.y,
            sample->first_body_velocity_mps.x,
            sample->first_body_velocity_mps.y,
            sample->first_body_angle_rad,
            sample->first_body_angular_velocity_radps,
            sample->last_body_position_m.x,
            sample->last_body_position_m.y,
            sample->last_body_velocity_mps.x,
            sample->last_body_velocity_mps.y,
            sample->last_body_angle_rad,
            sample->last_body_angular_velocity_radps);
        if (written < 0 || (size_t)written >= sizeof(line) ||
            !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
            return false;
        }
    }

    written = snprintf(
        line,
        sizeof(line),
        "random_scene_step_replay command=\"./build/clang/ball_bounce_sim --rigid-random-scene-step-summary=desktop_mixed_convex_v1 --rigid-random-seed=0x%016llx --rigid-random-profile=%s\"\n",
        (unsigned long long)summary->scene.config.seed,
        summary->scene.config.profile_name);
    if (written < 0 || (size_t)written >= sizeof(line) ||
        !ball_rigid_random_scene_append(buffer, buffer_size, &offset, line)) {
        return false;
    }

    return ball_rigid_random_scene_append(
        buffer,
        buffer_size,
        &offset,
        "random_scene_step_scope sdl=contact_world_default reports=contact_world_counters worker=deferred shared_api=deferred runtime_default=contact_world_cutover runtime_behavior=headless_contact_world_step_summary ccd=contact_world_pair_toi_runtime");
}
