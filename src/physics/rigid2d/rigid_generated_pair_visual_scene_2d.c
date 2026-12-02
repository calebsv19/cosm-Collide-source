// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_generated_pair_visual_scene_2d.h"

#include <stdio.h>
#include <string.h>

static const char* BALL_RIGID_GENERATED_PAIR_VISUAL_SCENE_NAME = "phase11_generated_visual_v1";
static const char* BALL_RIGID_GENERATED_PAIR_VISUAL_SET_NAME = "phase11_generated_v1";

bool ball_rigid_generated_pair_visual_scene_init(
    const char* scene_name,
    BallRigidGeneratedPairVisualScene2D* out_scene) {
    BallRigidGeneratedPairVisualScene2D scene = {0};

    if (!out_scene ||
        !scene_name ||
        strcmp(scene_name, BALL_RIGID_GENERATED_PAIR_VISUAL_SCENE_NAME) != 0) {
        return false;
    }

    if (!ball_rigid_generated_pair_response_summary_init(
            BALL_RIGID_GENERATED_PAIR_VISUAL_SET_NAME,
            &scene.response)) {
        return false;
    }

    scene.scene_name = BALL_RIGID_GENERATED_PAIR_VISUAL_SCENE_NAME;
    scene.fixture_name = scene.response.contact_summary.fixture_summary.fixture_name;
    scene.source_fixture_name = scene.response.contact_summary.fixture_summary.source_fixture_name;
    scene.generated_fixture_name = scene.response.contact_summary.fixture_summary.generated_fixture_name;
    scene.runtime_gate = "generated_pair_visual_scene_v1";
    scene.artifact_profile = "generated_pair_summary_preview_v1";
    scene.response_gate = "generated_pair_response_summary_v1";
    scene.visible_body_count = 2;
    scene.contact_marker_count = scene.response.contact_summary.contact.contact_point_count;
    scene.compound_shape = scene.response.contact_summary.fixture_summary.compound_shape;
    scene.compound_mass = scene.response.contact_summary.fixture_summary.compound_mass;

    *out_scene = scene;
    return true;
}

bool ball_rigid_generated_pair_visual_scene_write_summary(
    const BallRigidGeneratedPairVisualScene2D* scene,
    char* buffer,
    size_t buffer_size) {
    int written;

    if (!scene || !buffer || buffer_size == 0 || scene->visible_body_count <= 0) {
        return false;
    }

    written = snprintf(
        buffer,
        buffer_size,
        "rigid_generated_pair_visual_scene scene=%s fixture=%s source_fixture=%s generated_fixture=%s "
        "runtime_gate=%s artifact_profile=%s visible_bodies=%d contact_markers=%d response_gate=%s "
        "generated_body=%d box_body=%d selected_part=%d compound_parts=%d post_positions=(%.3f,%.3f)/(%.3f,%.3f) "
        "contact_depth=%.3fm impulse=%.3fkg_mps energy_ratio=%.6f runtime_behavior=gate_only",
        scene->scene_name,
        scene->fixture_name,
        scene->source_fixture_name,
        scene->generated_fixture_name,
        scene->runtime_gate,
        scene->artifact_profile,
        scene->visible_body_count,
        scene->contact_marker_count,
        scene->response_gate,
        scene->response.body_a_pre.id,
        scene->response.body_b_pre.id,
        scene->response.contact_summary.selected_part_index,
        scene->compound_shape.part_count,
        scene->response.body_a_post.position_m.x,
        scene->response.body_a_post.position_m.y,
        scene->response.body_b_post.position_m.x,
        scene->response.body_b_post.position_m.y,
        scene->response.contact_summary.contact.penetration_depth_m,
        scene->response.solver_result.normal_impulse_kg_mps,
        scene->response.kinetic_energy_ratio);

    return written > 0 && (size_t)written < buffer_size;
}
