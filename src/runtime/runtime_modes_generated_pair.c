// SPDX-License-Identifier: Apache-2.0

#include "runtime/runtime_modes.h"

#include "artifacts/rigid_pair_visual_scene_artifacts.h"
#include "runtime/runtime_summary_output.h"
#include "physics/rigid2d/rigid_generated_pair_response_2d.h"
#include "physics/rigid2d/rigid_generated_pair_visual_scene_2d.h"

#include <stdio.h>

int run_rigid_generated_pair_fixture_summary_mode(FILE* stream, const char* set_name) {
    BallRigidGeneratedPairFixtureSummary2D fixture_summary;
    char summary[4096];

    if (!stream) {
        fprintf(stderr, "rigid generated pair fixture summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_generated_pair_fixture_summary_init(set_name, &fixture_summary) ||
        !ball_rigid_generated_pair_fixture_write_summary(&fixture_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid generated pair fixture summary failed for set %s\n", set_name ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_generated_pair_fixture\n");
    fprintf(stream, "fixture_set=%s\n", fixture_summary.set_name);
    fprintf(stream, "runtime_gate=generated_pair_fixture_summary_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_generated_pair_contact_summary_mode(FILE* stream, const char* set_name) {
    BallRigidGeneratedPairContactSummary2D contact_summary;
    char summary[4096];

    if (!stream) {
        fprintf(stderr, "rigid generated pair contact summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_generated_pair_contact_summary_init(set_name, &contact_summary) ||
        !ball_rigid_generated_pair_contact_write_summary(&contact_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid generated pair contact summary failed for set %s\n", set_name ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_generated_pair_contact\n");
    fprintf(stream, "fixture_set=%s\n", contact_summary.fixture_summary.set_name);
    fprintf(stream, "runtime_gate=generated_pair_contact_summary_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_generated_pair_curated_contact_summary_mode(FILE* stream, const char* set_name) {
    BallRigidGeneratedPairCuratedContactSummary2D curated_summary;
    char summary[8192];

    if (!stream) {
        fprintf(stderr, "rigid generated pair curated contact summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_generated_pair_curated_contact_summary_init(set_name, &curated_summary) ||
        !ball_rigid_generated_pair_curated_contact_write_summary(&curated_summary, summary, sizeof(summary))) {
        fprintf(
            stderr,
            "Rigid generated pair curated contact summary failed for set %s\n",
            set_name ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_generated_pair_curated_contact\n");
    fprintf(stream, "fixture_set=%s\n", curated_summary.set_name);
    fprintf(stream, "runtime_gate=generated_pair_curated_contact_summary_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_generated_pair_response_summary_mode(FILE* stream, const char* set_name) {
    BallRigidGeneratedPairResponseSummary2D response_summary;
    char summary[4096];

    if (!stream) {
        fprintf(stderr, "rigid generated pair response summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_generated_pair_response_summary_init(set_name, &response_summary) ||
        !ball_rigid_generated_pair_response_write_summary(&response_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid generated pair response summary failed for set %s\n", set_name ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_generated_pair_response\n");
    fprintf(stream, "fixture_set=%s\n", response_summary.contact_summary.fixture_summary.set_name);
    fprintf(stream, "runtime_gate=generated_pair_response_summary_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_generated_pair_curated_response_summary_mode(FILE* stream, const char* set_name) {
    BallRigidGeneratedPairCuratedResponseSummary2D curated_summary;
    char summary[8192];

    if (!stream) {
        fprintf(stderr, "rigid generated pair curated response summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_generated_pair_curated_response_summary_init(set_name, &curated_summary) ||
        !ball_rigid_generated_pair_curated_response_write_summary(&curated_summary, summary, sizeof(summary))) {
        fprintf(
            stderr,
            "Rigid generated pair curated response summary failed for set %s\n",
            set_name ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_generated_pair_curated_response\n");
    fprintf(stream, "fixture_set=%s\n", curated_summary.set_name);
    fprintf(stream, "runtime_gate=generated_pair_curated_response_summary_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_generated_pair_visual_scene_mode(FILE* stream, const char* scene_name, const char* output_dir) {
    BallRigidGeneratedPairVisualScene2D scene;
    char summary[2048];
    int artifact_result;

    if (!stream) {
        fprintf(stderr, "rigid generated pair visual scene mode requires an output stream\n");
        return 2;
    }
    if (!output_dir || output_dir[0] == '\0') {
        fprintf(stderr, "rigid generated pair visual scene mode requires --output-dir=dir\n");
        return 2;
    }
    if (!ball_rigid_generated_pair_visual_scene_init(scene_name, &scene) ||
        !ball_rigid_generated_pair_visual_scene_write_summary(&scene, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid generated pair visual scene failed for scene %s\n", scene_name ? scene_name : "(null)");
        return 1;
    }

    artifact_result = write_rigid_generated_pair_visual_scene_artifacts(scene_name, output_dir);
    if (artifact_result != 0) {
        return artifact_result;
    }

    ball_runtime_summary_write_gate_header(
        stream,
        "rigid_generated_pair_visual_scene",
        scene.scene_name,
        scene.runtime_gate);
    fprintf(stream, "%s\n", summary);
    fprintf(stream, "artifacts=summary.json,preview.bmp\n");
    return 0;
}
