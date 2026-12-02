// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_pair_visual_scene_2d.h"

#include <stdio.h>
#include <string.h>

static const char* BALL_RIGID_PAIR_VISUAL_SCENE_NAME = "p10_pair_response_visual_v1";

bool ball_rigid_pair_visual_scene_init(
    const char* scene_name,
    BallRigidPairVisualScene2D* out_scene) {
    BallRigidPairVisualScene2D scene = {0};

    if (!out_scene ||
        !scene_name ||
        strcmp(scene_name, BALL_RIGID_PAIR_VISUAL_SCENE_NAME) != 0) {
        return false;
    }

    if (!ball_rigid_pair_compound_response_summary_init(&scene.compound_response) ||
        !ball_collision_compound_shape_tumbler_fixture(&scene.compound_shape)) {
        return false;
    }

    scene.scene_name = BALL_RIGID_PAIR_VISUAL_SCENE_NAME;
    scene.fixture_name = scene.compound_response.fixture_name;
    scene.runtime_gate = "rigid_pair_visual_scene_v1";
    scene.artifact_profile = "summary_preview_v1";
    scene.response_gate_set =
        "rigid_pair_circle_response_v1,rigid_pair_square_response_v1,"
        "rigid_pair_hex_response_v1,rigid_pair_compound_response_v1";
    scene.visible_body_count = 2;
    scene.contact_marker_count = scene.compound_response.contact.contact_point_count;

    *out_scene = scene;
    return true;
}

bool ball_rigid_pair_visual_scene_write_summary(
    const BallRigidPairVisualScene2D* scene,
    char* buffer,
    size_t buffer_size) {
    int written;

    if (!scene || !buffer || buffer_size == 0 || scene->visible_body_count <= 0) {
        return false;
    }

    written = snprintf(
        buffer,
        buffer_size,
        "rigid_pair_visual_scene scene=%s fixture=%s runtime_gate=%s artifact_profile=%s "
        "visible_bodies=%d contact_markers=%d response_gates=%s "
        "compound_body=%d selected_part=%d post_positions=(%.3f,%.3f)/(%.3f,%.3f) "
        "contact_depth=%.3fm impulse=%.3fkg_mps energy_ratio=%.6f runtime_behavior=gate_only",
        scene->scene_name,
        scene->fixture_name,
        scene->runtime_gate,
        scene->artifact_profile,
        scene->visible_body_count,
        scene->contact_marker_count,
        scene->response_gate_set,
        scene->compound_response.compound_body_id,
        scene->compound_response.selected_part_index,
        scene->compound_response.body_a_post.position_m.x,
        scene->compound_response.body_a_post.position_m.y,
        scene->compound_response.body_b_post.position_m.x,
        scene->compound_response.body_b_post.position_m.y,
        scene->compound_response.contact.penetration_depth_m,
        scene->compound_response.solver_result.normal_impulse_kg_mps,
        scene->compound_response.kinetic_energy_ratio);

    return written > 0 && (size_t)written < buffer_size;
}
