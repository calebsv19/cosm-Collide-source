// SPDX-License-Identifier: Apache-2.0

#include "runtime/runtime_modes.h"

#include "artifacts/rigid_random_scene_contact_audit_artifacts.h"
#include "physics/rigid2d/rigid_contact_lab_audit_2d.h"
#include "physics/rigid2d/rigid_contact_world_2d.h"
#include "physics/rigid2d/rigid_random_scene_2d.h"
#include "physics/rigid2d/rigid_random_scene_contact_audit_2d.h"
#include "physics/rigid2d/rigid_random_scene_temporal_scan_2d.h"

#include <stdint.h>
#include <stdio.h>

static int rigid_random_scene_apply_seed_profile(
    BallRigidRandomSceneConfig2D* config,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile) {
    uint64_t seed = 0;
    if (config == NULL) {
        return 2;
    }
    if (explicit_profile != NULL && explicit_profile[0] != '\0') {
        config->profile_name = explicit_profile;
    }
    if (explicit_seed != NULL && explicit_seed[0] != '\0') {
        if (!ball_rigid_random_scene_parse_seed(explicit_seed, &seed)) {
            fprintf(stderr, "Invalid rigid random scene seed %s\n", explicit_seed);
            return 2;
        }
        config->seed = seed;
    } else if (seed_or_profile != NULL && seed_or_profile[0] != '\0') {
        if (ball_rigid_random_scene_parse_seed(seed_or_profile, &seed)) {
            config->seed = seed;
        } else {
            config->profile_name = seed_or_profile;
        }
    }
    return 0;
}

int run_rigid_random_scene_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile) {
    BallRigidRandomSceneConfig2D config = ball_rigid_random_scene_config_default();
    BallRigidRandomScene2D scene;
    char summary[8192];

    if (!stream) {
        fprintf(stderr, "rigid random scene summary mode requires an output stream\n");
        return 2;
    }

    const int parse_result = rigid_random_scene_apply_seed_profile(
        &config,
        seed_or_profile,
        explicit_seed,
        explicit_profile);
    if (parse_result != 0) {
        return parse_result;
    }

    if (!ball_rigid_random_scene_init(&config, &scene) ||
        !ball_rigid_random_scene_write_summary(&scene, summary, sizeof(summary))) {
        fprintf(
            stderr,
            "Rigid random scene summary failed for profile %s seed 0x%016llx\n",
            config.profile_name != NULL ? config.profile_name : "(null)",
            (unsigned long long)config.seed);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_random_scene\n");
    fprintf(stream, "random_scene_profile=%s\n", scene.config.profile_name);
    fprintf(stream, "runtime_gate=random_scene_fixture_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_random_scene_step_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile) {
    BallRigidRandomSceneConfig2D config = ball_rigid_random_scene_config_default();
    BallRigidRandomSceneStepSummary2D step_summary;
    char summary[32768];

    if (!stream) {
        fprintf(stderr, "rigid random scene step summary mode requires an output stream\n");
        return 2;
    }

    const int parse_result = rigid_random_scene_apply_seed_profile(
        &config,
        seed_or_profile,
        explicit_seed,
        explicit_profile);
    if (parse_result != 0) {
        return parse_result;
    }

    if (!ball_rigid_random_scene_step_summary_init(&config, &step_summary) ||
        !ball_rigid_random_scene_step_summary_write(&step_summary, summary, sizeof(summary))) {
        fprintf(
            stderr,
            "Rigid random scene step summary failed for profile %s seed 0x%016llx\n",
            config.profile_name != NULL ? config.profile_name : "(null)",
            (unsigned long long)config.seed);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_random_scene_step\n");
    fprintf(stream, "random_scene_profile=%s\n", step_summary.scene.config.profile_name);
    fprintf(stream, "runtime_gate=random_scene_step_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_contact_world_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile) {
    BallRigidRandomSceneConfig2D config = ball_rigid_random_scene_config_default();
    BallRigidContactWorldSummary2D contact_world_summary;
    const char* failure_stage = "not_started";
    char summary[32768];

    if (!stream) {
        fprintf(stderr, "rigid contact world summary mode requires an output stream\n");
        return 2;
    }

    const int parse_result = rigid_random_scene_apply_seed_profile(
        &config,
        seed_or_profile,
        explicit_seed,
        explicit_profile);
    if (parse_result != 0) {
        return parse_result;
    }

    if (!ball_rigid_contact_world_summary_init_with_stage(&config, &contact_world_summary, &failure_stage)) {
        fprintf(
            stderr,
            "Rigid contact world summary init failed at stage %s for profile %s seed 0x%016llx\n",
            failure_stage != NULL ? failure_stage : "(null)",
            config.profile_name != NULL ? config.profile_name : "(null)",
            (unsigned long long)config.seed);
        return 1;
    }

    if (!ball_rigid_contact_world_summary_write(&contact_world_summary, summary, sizeof(summary))) {
        fprintf(
            stderr,
            "Rigid contact world summary write failed for profile %s seed 0x%016llx\n",
            config.profile_name != NULL ? config.profile_name : "(null)",
            (unsigned long long)config.seed);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_contact_world\n");
    fprintf(stream, "random_scene_profile=%s\n", contact_world_summary.scene.config.profile_name);
    fprintf(stream, "runtime_gate=rigid_contact_world_behavior_diagnostics_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_random_scene_contact_audit_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile,
    const char* output_dir) {
    BallRigidRandomSceneConfig2D config = ball_rigid_random_scene_config_default();
    BallRigidRandomSceneContactAudit2D audit;
    char summary[8192];
    const char* resolved_output_dir =
        output_dir != NULL && output_dir[0] != '\0'
            ? output_dir
            : "visual_artifacts/random_scene_contact_audit/latest";

    if (!stream) {
        fprintf(stderr, "rigid random scene contact audit mode requires an output stream\n");
        return 2;
    }

    const int parse_result = rigid_random_scene_apply_seed_profile(
        &config,
        seed_or_profile,
        explicit_seed,
        explicit_profile);
    if (parse_result != 0) {
        return parse_result;
    }

    if (!ball_rigid_random_scene_contact_audit_init(&config, &audit) ||
        !ball_rigid_random_scene_contact_audit_write_summary(&audit, summary, sizeof(summary))) {
        fprintf(
            stderr,
            "Rigid random scene contact audit failed for profile %s seed 0x%016llx\n",
            config.profile_name != NULL ? config.profile_name : "(null)",
            (unsigned long long)config.seed);
        return 1;
    }

    if (write_rigid_random_scene_contact_audit_artifacts(&audit, resolved_output_dir) != 0) {
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_random_scene_contact_audit\n");
    fprintf(stream, "random_scene_profile=%s\n", audit.profile_name);
    fprintf(stream, "runtime_gate=random_scene_contact_audit_v1\n");
    fprintf(stream, "artifact_root=%s\n", resolved_output_dir);
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_random_scene_temporal_scan_mode(FILE* stream, const char* profile_name) {
    char summary[32768];

    if (!stream) {
        fprintf(stderr, "rigid random scene temporal scan mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid_random_scene_temporal_scan_write_summary(profile_name, summary, sizeof(summary))) {
        fprintf(
            stderr,
            "Rigid random scene temporal scan failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_random_scene_temporal_scan\n");
    fprintf(
        stream,
        "random_scene_profile=%s\n",
        profile_name != NULL && profile_name[0] != '\0' ? profile_name : ball_rigid_random_scene_default_profile_name());
    fprintf(stream, "runtime_gate=random_scene_temporal_scan_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_contact_lab_audit_mode(FILE* stream, const char* lab_name, const char* output_dir) {
    BallRigidRandomSceneContactAudit2D audit;
    char summary[32768];
    const char* resolved_output_dir =
        output_dir != NULL && output_dir[0] != '\0'
            ? output_dir
            : "visual_artifacts/contact_lab_audit/latest";

    if (!stream) {
        fprintf(stderr, "rigid contact lab audit mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid_contact_lab_audit_init(lab_name, &audit)) {
        fprintf(
            stderr,
            "Rigid contact lab audit init failed for lab %s\n",
            lab_name != NULL ? lab_name : "(null)");
        return 1;
    }
    if (!ball_rigid_contact_lab_audit_write_summary(&audit, summary, sizeof(summary))) {
        fprintf(
            stderr,
            "Rigid contact lab audit summary failed for lab %s\n",
            lab_name != NULL ? lab_name : "(null)");
        return 1;
    }

    if (write_rigid_random_scene_contact_audit_artifacts(&audit, resolved_output_dir) != 0) {
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_contact_lab_audit\n");
    fprintf(stream, "contact_lab=%s\n", audit.profile_name);
    fprintf(stream, "runtime_gate=rigid_contact_lab_audit_v1\n");
    fprintf(stream, "artifact_root=%s\n", resolved_output_dir);
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_random_scene_risk_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile) {
    BallRigidRandomSceneConfig2D config = ball_rigid_random_scene_config_default();
    BallRigidRandomSceneRiskSummary2D risk_summary;
    char summary[8192];

    if (!stream) {
        fprintf(stderr, "rigid random scene risk summary mode requires an output stream\n");
        return 2;
    }

    const int parse_result = rigid_random_scene_apply_seed_profile(
        &config,
        seed_or_profile,
        explicit_seed,
        explicit_profile);
    if (parse_result != 0) {
        return parse_result;
    }

    if (!ball_rigid_random_scene_risk_summary_init(&config, &risk_summary) ||
        !ball_rigid_random_scene_risk_summary_write(&risk_summary, summary, sizeof(summary))) {
        fprintf(
            stderr,
            "Rigid random scene risk summary failed for profile %s seed 0x%016llx\n",
            config.profile_name != NULL ? config.profile_name : "(null)",
            (unsigned long long)config.seed);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_random_scene_risk\n");
    fprintf(stream, "random_scene_profile=%s\n", risk_summary.scene.config.profile_name);
    fprintf(stream, "runtime_gate=random_scene_risk_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_random_scene_adaptive_step_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile) {
    BallRigidRandomSceneConfig2D config = ball_rigid_random_scene_config_default();
    BallRigidRandomSceneAdaptiveSummary2D adaptive_summary;
    char summary[8192];

    if (!stream) {
        fprintf(stderr, "rigid random scene adaptive step summary mode requires an output stream\n");
        return 2;
    }

    const int parse_result = rigid_random_scene_apply_seed_profile(
        &config,
        seed_or_profile,
        explicit_seed,
        explicit_profile);
    if (parse_result != 0) {
        return parse_result;
    }

    if (!ball_rigid_random_scene_adaptive_summary_init(&config, &adaptive_summary) ||
        !ball_rigid_random_scene_adaptive_summary_write(&adaptive_summary, summary, sizeof(summary))) {
        fprintf(
            stderr,
            "Rigid random scene adaptive step summary failed for profile %s seed 0x%016llx\n",
            config.profile_name != NULL ? config.profile_name : "(null)",
            (unsigned long long)config.seed);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_random_scene_adaptive_step\n");
    fprintf(stream, "random_scene_profile=%s\n", adaptive_summary.scene.config.profile_name);
    fprintf(stream, "runtime_gate=random_scene_adaptive_step_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_random_scene_toi_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile) {
    BallRigidRandomSceneConfig2D config = ball_rigid_random_scene_config_default();
    BallRigidRandomSceneToiSummary2D toi_summary;
    char summary[8192];

    if (!stream) {
        fprintf(stderr, "rigid random scene TOI summary mode requires an output stream\n");
        return 2;
    }

    const int parse_result = rigid_random_scene_apply_seed_profile(
        &config,
        seed_or_profile,
        explicit_seed,
        explicit_profile);
    if (parse_result != 0) {
        return parse_result;
    }

    if (!ball_rigid_random_scene_toi_summary_init(&config, &toi_summary) ||
        !ball_rigid_random_scene_toi_summary_write(&toi_summary, summary, sizeof(summary))) {
        fprintf(
            stderr,
            "Rigid random scene TOI summary failed for profile %s seed 0x%016llx\n",
            config.profile_name != NULL ? config.profile_name : "(null)",
            (unsigned long long)config.seed);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_random_scene_toi\n");
    fprintf(stream, "random_scene_profile=%s\n", toi_summary.scene.config.profile_name);
    fprintf(stream, "runtime_gate=random_scene_toi_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_random_scene_feedback_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile) {
    BallRigidRandomSceneConfig2D config = ball_rigid_random_scene_config_default();
    BallRigidRandomSceneFeedbackSummary2D feedback_summary;
    char summary[8192];

    if (!stream) {
        fprintf(stderr, "rigid random scene feedback summary mode requires an output stream\n");
        return 2;
    }

    const int parse_result = rigid_random_scene_apply_seed_profile(
        &config,
        seed_or_profile,
        explicit_seed,
        explicit_profile);
    if (parse_result != 0) {
        return parse_result;
    }

    if (!ball_rigid_random_scene_feedback_summary_init(&config, &feedback_summary) ||
        !ball_rigid_random_scene_feedback_summary_write(&feedback_summary, summary, sizeof(summary))) {
        fprintf(
            stderr,
            "Rigid random scene feedback summary failed for profile %s seed 0x%016llx\n",
            config.profile_name != NULL ? config.profile_name : "(null)",
            (unsigned long long)config.seed);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_random_scene_feedback\n");
    fprintf(stream, "random_scene_profile=%s\n", feedback_summary.scene.config.profile_name);
    fprintf(stream, "runtime_gate=random_scene_feedback_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}

int run_rigid_random_scene_exact_ccd_summary_mode(
    FILE* stream,
    const char* seed_or_profile,
    const char* explicit_seed,
    const char* explicit_profile) {
    BallRigidRandomSceneConfig2D config = ball_rigid_random_scene_config_default();
    BallRigidRandomSceneExactCcdSummary2D exact_summary;
    char summary[32768];

    if (!stream) {
        fprintf(stderr, "rigid random scene exact CCD summary mode requires an output stream\n");
        return 2;
    }

    const int parse_result = rigid_random_scene_apply_seed_profile(
        &config,
        seed_or_profile,
        explicit_seed,
        explicit_profile);
    if (parse_result != 0) {
        return parse_result;
    }

    const bool init_ok = ball_rigid_random_scene_exact_ccd_summary_init(&config, &exact_summary);
    const bool write_ok = init_ok
        ? ball_rigid_random_scene_exact_ccd_summary_write(&exact_summary, summary, sizeof(summary))
        : false;
    if (!init_ok || !write_ok) {
        fprintf(
            stderr,
            "Rigid random scene exact CCD summary failed for profile %s seed 0x%016llx init_ok=%d write_ok=%d\n",
            config.profile_name != NULL ? config.profile_name : "(null)",
            (unsigned long long)config.seed,
            init_ok,
            write_ok);
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_random_scene_exact_ccd\n");
    fprintf(stream, "random_scene_profile=%s\n", exact_summary.scene.config.profile_name);
    fprintf(stream, "runtime_gate=random_scene_exact_ccd_source_v1\n");
    fprintf(stream, "%s\n", summary);
    return 0;
}
