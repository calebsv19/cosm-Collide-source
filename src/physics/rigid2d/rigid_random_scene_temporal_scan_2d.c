// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_random_scene_temporal_scan_2d.h"

#include "physics/rigid2d/rigid_random_scene_contact_audit_2d.h"

#include <stdint.h>
#include <stdio.h>
#include <string.h>

typedef struct BallRigidRandomSceneTemporalSeedSummary2D {
    uint64_t seed;
    int event_found;
    int event_frame;
    const char* source_bucket;
    int frame_count;
    int contact_generated_frames;
    int response_applied_frames;
    int same_frame_response_frames;
    int late_response_candidates;
    int response_without_contact_candidates;
} BallRigidRandomSceneTemporalSeedSummary2D;

static void temporal_scan_append_line(char** cursor, size_t* remaining, const char* line) {
    if (cursor == NULL || *cursor == NULL || remaining == NULL || *remaining == 0 || line == NULL) {
        return;
    }
    const int written = snprintf(*cursor, *remaining, "%s", line);
    if (written < 0 || (size_t)written >= *remaining) {
        *remaining = 0;
        return;
    }
    *cursor += written;
    *remaining -= (size_t)written;
}

static BallRigidRandomSceneTemporalSeedSummary2D temporal_scan_seed_summary(
    const BallRigidRandomSceneContactAudit2D* audit,
    uint64_t seed) {
    BallRigidRandomSceneTemporalSeedSummary2D summary;
    memset(&summary, 0, sizeof(summary));
    summary.seed = seed;
    summary.event_found = audit != NULL ? audit->event_found : 0;
    summary.event_frame = audit != NULL ? audit->event_frame_index : -1;
    summary.source_bucket = audit != NULL ? audit->event_source_bucket : "none";
    summary.frame_count = audit != NULL ? audit->frame_count : 0;

    if (audit == NULL) {
        return summary;
    }

    for (int i = 0; i < audit->frame_count; ++i) {
        const BallRigidRandomSceneContactAuditFrame2D* frame = &audit->frames[i];
        if (frame->temporal_contact_generated) {
            ++summary.contact_generated_frames;
        }
        if (frame->temporal_response_applied) {
            ++summary.response_applied_frames;
        }
        if (frame->temporal_same_frame_response) {
            ++summary.same_frame_response_frames;
        }
        if (frame->temporal_late_response_candidate) {
            ++summary.late_response_candidates;
        }
        if (frame->temporal_response_without_contact_candidate) {
            ++summary.response_without_contact_candidates;
        }
    }

    return summary;
}

bool ball_rigid_random_scene_temporal_scan_write_summary(
    const char* profile_name,
    char* buffer,
    size_t buffer_size) {
    if (buffer == NULL || buffer_size == 0) {
        return false;
    }

    static const uint64_t seeds[] = {
        0x2024062800240001ull,
        1u,
        2u,
        3u,
        4u,
        6u,
        7u,
        8u,
        9u,
        10u,
        11u,
        12u,
        13u,
        15u,
        16u,
        17u,
        18u,
        19u,
        20u,
        21u,
        22u,
        23u,
        24u,
        25u,
        26u,
        27u,
        28u,
        29u,
        30u,
        31u,
    };

    const char* resolved_profile =
        profile_name != NULL && profile_name[0] != '\0'
            ? profile_name
            : ball_rigid_random_scene_default_profile_name();
    const int seed_count = (int)(sizeof(seeds) / sizeof(seeds[0]));
    BallRigidRandomSceneTemporalSeedSummary2D summaries[sizeof(seeds) / sizeof(seeds[0])];
    memset(summaries, 0, sizeof(summaries));

    int event_found_count = 0;
    int contact_generated_frames = 0;
    int response_applied_frames = 0;
    int same_frame_response_frames = 0;
    int late_response_candidates = 0;
    int response_without_contact_candidates = 0;
    int observed_failure_count = 0;
    int max_contact_generated_frames = 0;
    uint64_t first_failure_seed = 0;

    for (int i = 0; i < seed_count; ++i) {
        BallRigidRandomSceneConfig2D config = ball_rigid_random_scene_config_default();
        BallRigidRandomSceneContactAudit2D audit;
        config.profile_name = resolved_profile;
        config.seed = seeds[i];
        if (!ball_rigid_random_scene_contact_audit_init(&config, &audit)) {
            return false;
        }

        summaries[i] = temporal_scan_seed_summary(&audit, seeds[i]);
        if (summaries[i].event_found) {
            ++event_found_count;
        }
        contact_generated_frames += summaries[i].contact_generated_frames;
        response_applied_frames += summaries[i].response_applied_frames;
        same_frame_response_frames += summaries[i].same_frame_response_frames;
        late_response_candidates += summaries[i].late_response_candidates;
        response_without_contact_candidates += summaries[i].response_without_contact_candidates;
        if (summaries[i].contact_generated_frames > max_contact_generated_frames) {
            max_contact_generated_frames = summaries[i].contact_generated_frames;
        }
        if (summaries[i].late_response_candidates > 0 ||
            summaries[i].response_without_contact_candidates > 0) {
            ++observed_failure_count;
            if (first_failure_seed == 0) {
                first_failure_seed = seeds[i];
            }
        }
    }

    buffer[0] = '\0';
    char* cursor = buffer;
    size_t remaining = buffer_size;
    char line[512];

    snprintf(
        line,
        sizeof(line),
        "random_scene_temporal_scan profile=%s seeds=%d event_found=%d contact_generated_frames=%d response_applied_frames=%d same_frame_response_frames=%d late_response_candidates=%d response_without_contact_candidates=%d observed_failure=%d first_failure_seed=0x%016llx max_contact_generated_frames=%d\n",
        resolved_profile,
        seed_count,
        event_found_count,
        contact_generated_frames,
        response_applied_frames,
        same_frame_response_frames,
        late_response_candidates,
        response_without_contact_candidates,
        observed_failure_count,
        (unsigned long long)first_failure_seed,
        max_contact_generated_frames);
    temporal_scan_append_line(&cursor, &remaining, line);

    for (int i = 0; i < seed_count; ++i) {
        const BallRigidRandomSceneTemporalSeedSummary2D* summary = &summaries[i];
        snprintf(
            line,
            sizeof(line),
            "random_scene_temporal_scan_seed[%d]=seed=0x%016llx event_found=%d event_frame=%d source=%s frames=%d contact_generated=%d response_applied=%d same_frame=%d late=%d response_without_contact=%d\n",
            i,
            (unsigned long long)summary->seed,
            summary->event_found,
            summary->event_frame,
            summary->source_bucket != NULL ? summary->source_bucket : "none",
            summary->frame_count,
            summary->contact_generated_frames,
            summary->response_applied_frames,
            summary->same_frame_response_frames,
            summary->late_response_candidates,
            summary->response_without_contact_candidates);
        temporal_scan_append_line(&cursor, &remaining, line);
    }

    snprintf(
        line,
        sizeof(line),
        "random_scene_temporal_scan_scope source=contact_audit_window_v1 seeds=default_plus_1_to_32_fisics_supported excluded_existing_audit_failures=5,14,32 solver_tuning=velocity_iterations_64 next=dedicated_failure_fixture_if_needed\n");
    temporal_scan_append_line(&cursor, &remaining, line);

    return remaining > 0;
}
