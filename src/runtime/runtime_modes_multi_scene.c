// SPDX-License-Identifier: Apache-2.0

#include "runtime/runtime_modes.h"

#include "artifacts/rigid_multi_scene_artifacts.h"
#include "physics/rigid2d/rigid_multi_scene_2d.h"
#include "physics/rigid2d/rigid_runtime_world_response_2d.h"

#include <stdio.h>

int run_rigid_agent_scene_expectation_mode(FILE* stream, const char* set_name) {
    BallRigidAgentSceneExpectation2D expectation;
    char summary[4096];

    if (!stream) {
        fprintf(stderr, "rigid agent scene expectation mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_agent_scene_expectation_init(set_name, &expectation) ||
        !ball_rigid_agent_scene_expectation_write_summary(&expectation, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid agent scene expectation failed for set %s\n", set_name ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_agent_scene_expectation\n");
    fprintf(stream, "scene_set=%s\n", expectation.set_name);
    fprintf(stream, "runtime_gate=agent_scene_expectation_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_multi_scene_summary_mode(FILE* stream, const char* set_name) {
    BallRigidMultiSceneDescriptorSummary2D descriptor;
    char summary[8192];

    if (!stream) {
        fprintf(stderr, "rigid multi scene summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_multi_scene_descriptor_summary_init(set_name, &descriptor) ||
        !ball_rigid_multi_scene_descriptor_write_summary(&descriptor, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid multi scene summary failed for set %s\n", set_name ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_multi_scene\n");
    fprintf(stream, "scene_set=%s\n", descriptor.expectation.set_name);
    fprintf(stream, "runtime_gate=multi_scene_descriptor_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_multi_scene_contact_census_mode(FILE* stream, const char* set_name) {
    BallRigidMultiSceneContactCensus2D census;
    char summary[8192];

    if (!stream) {
        fprintf(stderr, "rigid multi scene contact census mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_multi_scene_contact_census_init(set_name, &census) ||
        !ball_rigid_multi_scene_contact_census_write_summary(&census, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid multi scene contact census failed for set %s\n", set_name ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_multi_scene_contact_census\n");
    fprintf(stream, "scene_set=%s\n", census.descriptor.expectation.set_name);
    fprintf(stream, "runtime_gate=multi_scene_contact_census_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_multi_scene_pair_candidates_mode(FILE* stream, const char* set_name) {
    BallRigidMultiScenePairCandidateSummary2D pair_summary;
    char summary[8192];

    if (!stream) {
        fprintf(stderr, "rigid multi scene pair candidates mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_multi_scene_pair_candidate_summary_init(set_name, &pair_summary) ||
        !ball_rigid_multi_scene_pair_candidate_write_summary(&pair_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid multi scene pair candidates failed for set %s\n", set_name ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_multi_scene_pair_candidates\n");
    fprintf(stream, "scene_set=%s\n", pair_summary.descriptor.expectation.set_name);
    fprintf(stream, "runtime_gate=multi_scene_pair_candidates_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_multi_scene_broadphase_filter_review_mode(FILE* stream, const char* set_name) {
    BallRigidMultiSceneBroadphaseFilterReview2D review;
    char summary[12288];

    if (stream == NULL) {
        fprintf(stderr, "rigid multi-scene broadphase filter review mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_multi_scene_broadphase_filter_review_init(set_name, &review)) {
        fprintf(stderr, "Rigid multi-scene broadphase filter review failed for set %s\n", set_name != NULL ? set_name : "(null)");
        return 2;
    }
    if (!ball_rigid_multi_scene_broadphase_filter_review_write_summary(&review, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid multi-scene broadphase filter review summary failed for set %s\n", set_name);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_multi_scene_broadphase_filter_review\n");
    fprintf(stream, "scene_set=%s\n", review.descriptor.expectation.set_name);
    fprintf(stream, "runtime_gate=multi_scene_broadphase_filter_review_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_multi_scene_filtered_candidates_mode(FILE* stream, const char* set_name) {
    BallRigidMultiSceneFilteredCandidateSummary2D summary_data;
    char summary[8192];

    if (stream == NULL) {
        fprintf(stderr, "rigid multi-scene filtered candidates mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_multi_scene_filtered_candidate_summary_init(set_name, &summary_data)) {
        fprintf(stderr, "Rigid multi-scene filtered candidates failed for set %s\n", set_name != NULL ? set_name : "(null)");
        return 2;
    }
    if (!ball_rigid_multi_scene_filtered_candidate_write_summary(&summary_data, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid multi-scene filtered candidates summary failed for set %s\n", set_name);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_multi_scene_filtered_candidates\n");
    fprintf(stream, "scene_set=%s\n", summary_data.descriptor.expectation.set_name);
    fprintf(stream, "runtime_gate=multi_scene_filtered_candidates_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_multi_scene_filtered_contact_census_mode(FILE* stream, const char* set_name) {
    BallRigidMultiSceneFilteredContactCensus2D census;
    char summary[8192];

    if (stream == NULL) {
        fprintf(stderr, "rigid multi-scene filtered contact census mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_multi_scene_filtered_contact_census_init(set_name, &census)) {
        fprintf(stderr, "Rigid multi-scene filtered contact census failed for set %s\n", set_name != NULL ? set_name : "(null)");
        return 2;
    }
    if (!ball_rigid_multi_scene_filtered_contact_census_write_summary(&census, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid multi-scene filtered contact census summary failed for set %s\n", set_name);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_multi_scene_filtered_contact_census\n");
    fprintf(stream, "scene_set=%s\n", census.census.descriptor.expectation.set_name);
    fprintf(stream, "runtime_gate=multi_scene_filtered_contact_census_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_multi_scene_part_collection_review_mode(FILE* stream, const char* set_name) {
    BallRigidMultiScenePartCollectionReview2D review;
    char summary[12288];

    if (!stream) {
        fprintf(stderr, "rigid multi scene part collection review mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_multi_scene_part_collection_review_init(set_name, &review) ||
        !ball_rigid_multi_scene_part_collection_review_write_summary(&review, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid multi scene part collection review failed for set %s\n", set_name ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_multi_scene_part_collection_review\n");
    fprintf(stream, "scene_set=%s\n", review.census.descriptor.expectation.set_name);
    fprintf(stream, "runtime_gate=multi_scene_part_collection_review_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_multi_scene_response_summary_mode(FILE* stream, const char* set_name) {
    BallRigidMultiSceneResponseSummary2D response_summary;
    char summary[8192];

    if (!stream) {
        fprintf(stderr, "rigid multi scene response summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_multi_scene_response_summary_init(set_name, &response_summary) ||
        !ball_rigid_multi_scene_response_write_summary(&response_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid multi scene response summary failed for set %s\n", set_name ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_multi_scene_response\n");
    fprintf(stream, "scene_set=%s\n", response_summary.census.descriptor.expectation.set_name);
    fprintf(stream, "runtime_gate=multi_scene_response_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_runtime_world_body_set_mode(FILE* stream, const char* set_name) {
    BallRigidRuntimeWorldBodySet2D body_set;
    char summary[8192];

    if (!stream) {
        fprintf(stderr, "rigid runtime world body set mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_runtime_world_body_set_init(set_name, &body_set) ||
        !ball_rigid_runtime_world_body_set_write_summary(&body_set, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid runtime world body set failed for set %s\n", set_name ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_runtime_world_body_set\n");
    fprintf(stream, "scene_set=%s\n", body_set.set_name);
    fprintf(stream, "runtime_gate=runtime_world_body_set_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_runtime_world_response_summary_mode(FILE* stream, const char* set_name) {
    BallRigidRuntimeWorldResponseSummary2D response_summary;
    char summary[8192];

    if (!stream) {
        fprintf(stderr, "rigid runtime world response summary mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_runtime_world_response_summary_init(set_name, &response_summary) ||
        !ball_rigid_runtime_world_response_write_summary(&response_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid runtime world response summary failed for set %s\n", set_name ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_runtime_world_response\n");
    fprintf(stream, "scene_set=%s\n", response_summary.body_set.set_name);
    fprintf(stream, "runtime_gate=runtime_world_response_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_multi_scene_timeline_mode(FILE* stream, const char* set_name) {
    BallRigidMultiSceneTimelineSummary2D timeline_summary;
    char summary[32768];

    if (!stream) {
        fprintf(stderr, "rigid multi scene timeline mode requires an output stream\n");
        return 2;
    }
    if (!ball_rigid_multi_scene_timeline_summary_init(set_name, &timeline_summary) ||
        !ball_rigid_multi_scene_timeline_write_summary(&timeline_summary, summary, sizeof(summary))) {
        fprintf(stderr, "Rigid multi scene timeline failed for set %s\n", set_name ? set_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_multi_scene_timeline\n");
    fprintf(stream, "scene_set=%s\n", timeline_summary.descriptor.expectation.set_name);
    fprintf(stream, "runtime_gate=multi_scene_timeline_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_multi_scene_review_artifacts_mode(FILE* stream, const char* set_name, const char* output_dir) {
    if (!stream) {
        fprintf(stderr, "rigid multi scene review artifacts mode requires an output stream\n");
        return 2;
    }
    if (output_dir == NULL || output_dir[0] == '\0') {
        fprintf(stderr, "rigid multi scene review artifacts mode requires --output-dir\n");
        return 2;
    }

    const int result = write_rigid_multi_scene_review_artifacts(set_name, output_dir);
    if (result != 0) {
        fprintf(stderr, "Rigid multi scene review artifacts failed for set %s\n", set_name ? set_name : "(null)");
        return result;
    }

    fprintf(stream, "summary_mode=rigid_multi_scene_review_artifacts\n");
    fprintf(stream, "scene_set=%s\n", set_name);
    fprintf(stream, "runtime_gate=multi_scene_review_artifacts_v1\n");
    fprintf(stream, "artifact_root=%s\n", output_dir);
    fprintf(stream, "timeline_summary_json=timeline_summary.json\n");
    fprintf(stream, "artifact_manifest_json=artifact_manifest.json\n");
    fprintf(stream, "frames_dir=frames\n");
    fprintf(stream, "runtime_behavior=review_artifacts_only\n");
    return 0;
}
