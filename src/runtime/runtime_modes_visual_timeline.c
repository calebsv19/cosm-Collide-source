// SPDX-License-Identifier: Apache-2.0

#include "runtime/runtime_modes.h"

#include "artifacts/rigid_collision_timeline_artifacts.h"
#include "artifacts/rigid_pair_visual_scene_artifacts.h"
#include "physics/rigid2d/rigid_collision_timeline_2d.h"
#include "physics/rigid2d/rigid_pair_visual_scene_2d.h"
#include "runtime/runtime_summary_output.h"

#include <stdio.h>

int run_rigid_pair_visual_scene_mode(FILE* stream, const char* scene_name, const char* output_dir) {
    BallRigidPairVisualScene2D scene;
    char summary[2048];
    int artifact_result;

    if (!stream) {
        fprintf(stderr, "rigid pair visual scene mode requires an output stream\n");
        return 2;
    }
    if (!output_dir || output_dir[0] == '\0') {
        fprintf(stderr, "rigid pair visual scene mode requires --output-dir=dir\n");
        return 2;
    }
    if (!ball_rigid_pair_visual_scene_init(scene_name, &scene) ||
        !ball_rigid_pair_visual_scene_write_summary(&scene, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid pair visual scene failed for scene %s\n", scene_name ? scene_name : "(null)");
        return 1;
    }

    artifact_result = write_rigid_pair_visual_scene_artifacts(scene_name, output_dir);
    if (artifact_result != 0) {
        return artifact_result;
    }

    ball_runtime_summary_write_gate_header(
        stream,
        "rigid_pair_visual_scene",
        scene.scene_name,
        scene.runtime_gate);
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "artifact_profile=%s\n", scene.artifact_profile);
    fprintf(stream, "artifacts=summary.json,preview.bmp\n");
    return 0;
}

int run_rigid_collision_timeline_mode(FILE* stream, const char* profile_name, const char* output_dir) {
    BallRigidCollisionTimelineSummary2D timeline_summary;
    char summary[4096];

    if (!stream) {
        fprintf(stderr, "rigid collision timeline mode requires an output stream\n");
        return 2;
    }
    if (!output_dir || output_dir[0] == '\0') {
        fprintf(stderr, "rigid collision timeline mode requires --output-dir=dir\n");
        return 2;
    }
    if (!ball_rigid_collision_timeline_summary_init(profile_name, &timeline_summary) ||
        !ball_rigid_collision_timeline_write_text_summary(&timeline_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid collision timeline failed for profile %s\n", profile_name ? profile_name : "(null)");
        return 1;
    }
    const int artifact_result = write_rigid_collision_timeline_artifacts(&timeline_summary, output_dir);
    if (artifact_result != 0) {
        return artifact_result;
    }

    ball_runtime_summary_write_gate_header(
        stream,
        "rigid_collision_timeline",
        timeline_summary.profile_name,
        "rigid_collision_timeline_v1");
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "artifacts=timeline_summary.json,artifact_manifest.json,frames\n");
    return 0;
}
