// SPDX-License-Identifier: Apache-2.0

#include "runtime/runtime_modes.h"

#include "artifacts/rigid3d_view_artifacts.h"
#include "physics/collision3d/collision_contacts_3d.h"
#include "physics/rigid3d/rigid_box_box_dynamic_runtime_3d.h"
#include "physics/rigid3d/rigid_multi_box_oriented_runtime_3d.h"
#include "physics/rigid3d/rigid_contact_solver_3d.h"
#include "physics/rigid3d/rigid_contact_world_3d.h"
#include "physics/rigid3d/rigid_convex_world_runtime_3d.h"
#include "physics/rigid3d/rigid_convex_foundation_audit_3d.h"
#include "physics/rigid3d/rigid_convex_temporal_audit_3d.h"
#include "physics/rigid3d/rigid_convex_multibody_audit_3d.h"
#include "physics/rigid3d/rigid_convex_contact_churn_audit_3d.h"
#include "physics/rigid3d/rigid_convex_degeneracy_audit_3d.h"
#include "physics/rigid3d/rigid_convex_perturbation_audit_3d.h"
#include "physics/rigid3d/rigid_convex_differential_audit_3d.h"
#include "physics/rigid3d/rigid_sphere_polytope_differential_audit_3d.h"
#include "physics/rigid3d/rigid_sphere_polytope_witness_audit_3d.h"
#include "physics/rigid3d/rigid_polytope_manifold_audit_3d.h"
#include "physics/rigid3d/rigid_polytope_manifold_persistence_audit_3d.h"
#include "physics/rigid3d/rigid_polytope_persistence_trajectory_audit_3d.h"
#include "physics/rigid3d/rigid_convex_persistence_stress_audit_3d.h"
#include "physics/rigid3d/rigid_mixed_convex_persistence_audit_3d.h"
#include "physics/rigid3d/rigid_convex_motion_audit_3d.h"
#include "physics/rigid3d/rigid_convex_cast_audit_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_shadow_audit_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_response_audit_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_runtime_audit_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_rotation_stress_audit_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_rotation_runtime_stress_audit_3d.h"
#include "physics/rigid3d/rigid_convex_ccd_visual_compare_3d.h"
#include "physics/rigid3d/rigid_dynamic_box_runtime_3d.h"
#include "physics/rigid3d/rigid_mixed_shape_diagnostics_3d.h"
#include "physics/rigid3d/rigid_mixed_shape_runtime_3d.h"
#include "physics/rigid3d/rigid_multi_sphere_runtime_3d.h"
#include "physics/rigid3d/rigid_runtime_3d.h"
#include "physics/rigid3d/rigid_rotating_dynamic_box_runtime_3d.h"
#include "physics/rigid3d/rigid_sphere_dynamic_box_runtime_3d.h"
#include "physics/rigid3d/rigid_sphere_rotating_box_runtime_3d.h"
#include "render/ball_bounce_sim_render3d.h"

#include <stdio.h>

int run_rigid_3d_foundation_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DFoundationSummary summary;
    char text[8192];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d foundation summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid3d_foundation_summary_init(profile_name, &summary) ||
        !ball_rigid3d_foundation_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D foundation summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_foundation\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=rigid_3d_foundation_v1\n");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_contact_generation_summary_mode(FILE* stream, const char* profile_name) {
    BallCollisionContactGenerationSummary3D summary;
    char text[8192];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d contact generation summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_collision_contact_generation_summary_3d_init(profile_name, &summary) ||
        !ball_collision_contact_generation_summary_3d_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D contact generation summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_contact_generation\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=rigid_3d_contact_generation_v1\n");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_contact_world_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DContactWorldSummary summary;
    char text[12288];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d contact world summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid3d_contact_world_summary_init(profile_name, &summary) ||
        !ball_rigid3d_contact_world_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D contact world summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_contact_world\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=rigid_3d_contact_world_v1\n");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_solver_response_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DSolverResponseSummary summary;
    char text[12288];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d solver response summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid3d_solver_response_summary_init(profile_name, &summary) ||
        !ball_rigid3d_solver_response_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D solver response summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_solver_response\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=rigid_3d_solver_response_v1\n");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_two_sphere_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DTwoSphereResponseSummary summary;
    char text[12288];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d two-sphere summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid3d_two_sphere_response_summary_init(profile_name, &summary) ||
        !ball_rigid3d_two_sphere_response_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D two-sphere summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_two_sphere\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=rigid_3d_two_sphere_response_v1\n");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_view_summary_mode(FILE* stream, const char* profile_name) {
    BallRender3DViewSummary summary;
    char text[8192];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d view summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_render3d_view_summary_init(profile_name, &summary) ||
        !ball_render3d_view_summary_write(&summary, text, sizeof(text))) {
        fprintf(stderr, "Rigid 3D view summary failed for profile %s\n", profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_view\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=rigid_3d_view_static_box_v1\n");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_view_fixture_summary_mode(FILE* stream, const char* profile_name) {
    BallRender3DFixtureSummary summary;
    char text[12288];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d view fixture summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_render3d_fixture_summary_init(profile_name, &summary) ||
        !ball_render3d_fixture_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D view fixture summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_view_fixture\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=rigid_3d_view_solver_fixture_v1\n");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_runtime_view_summary_mode(FILE* stream, const char* profile_name) {
    BallRender3DRuntimeBoxSummary summary;
    char text[16384];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d runtime view summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_render3d_runtime_box_summary_init(profile_name, &summary) ||
        !ball_render3d_runtime_box_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D runtime view summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_runtime_view\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=rigid_3d_runtime_view_bounded_box_v1\n");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_two_sphere_view_summary_mode(FILE* stream, const char* profile_name) {
    BallRender3DTwoSphereViewSummary summary;
    char text[16384];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d two-sphere view summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_render3d_two_sphere_view_summary_init(profile_name, &summary) ||
        !ball_render3d_two_sphere_view_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D two-sphere view summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_two_sphere_view\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=rigid_3d_two_sphere_view_v1\n");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_view_artifact_mode(FILE* stream, const char* profile_name, const char* output_dir) {
    BallRender3DFixtureSummary summary;

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d view artifact mode requires an output stream\n");
        return 2;
    }
    if (output_dir == NULL || output_dir[0] == '\0') {
        fprintf(stderr, "rigid 3d view artifact mode requires --output-dir\n");
        return 2;
    }
    if (!ball_render3d_fixture_summary_init(profile_name, &summary)) {
        fprintf(
            stderr,
            "Rigid 3D view artifact summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }
    if (write_rigid3d_view_artifacts(summary.profile_name, output_dir) != 0) {
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_view_artifact\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=rigid_3d_view_artifact_v1\n");
    fprintf(stream, "runtime_behavior=artifact_only\n");
    fprintf(stream, "artifacts=summary.json,artifact_manifest.json,preview.bmp\n");
    return 0;
}

int run_rigid_3d_runtime_step_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DRuntimeStepSummary summary;
    char text[12288];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d runtime step summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid3d_runtime_step_summary_init(profile_name, &summary) ||
        !ball_rigid3d_runtime_step_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D runtime step summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_runtime_step\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=%s\n",
        strcmp(summary.coordinate_system,"right_handed_z_up_meters")==0
            ? "rigid_3d_runtime_step_z_up_v2" : "rigid_3d_runtime_step_v1");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_runtime_box_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DBoundedBoxRuntimeSummary summary;
    char text[16384];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d runtime box summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid3d_bounded_box_runtime_summary_init(profile_name, &summary) ||
        !ball_rigid3d_bounded_box_runtime_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D runtime box summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_runtime_box\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=%s\n",
        strcmp(summary.coordinate_system,"right_handed_z_up_meters")==0
            ? "rigid_3d_runtime_box_z_up_v2" : "rigid_3d_runtime_box_v1");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_two_sphere_runtime_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DTwoSphereRuntimeSummary summary;
    char text[24576];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d two-sphere runtime summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid3d_two_sphere_runtime_summary_init(profile_name, &summary) ||
        !ball_rigid3d_two_sphere_runtime_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D two-sphere runtime summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_two_sphere_runtime\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=%s\n",
        strcmp(summary.coordinate_system, "right_handed_z_up_meters") == 0
            ? "rigid_3d_two_sphere_runtime_z_up_v2"
            : "rigid_3d_two_sphere_runtime_v1");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_multi_sphere_runtime_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DMultiSphereRuntimeSummary summary;
    char text[32768];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d multi-sphere runtime summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid3d_multi_sphere_runtime_summary_init(profile_name, &summary) ||
        !ball_rigid3d_multi_sphere_runtime_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D multi-sphere runtime summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_multi_sphere_runtime\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=%s\n",
        strcmp(summary.coordinate_system, "right_handed_z_up_meters") == 0
            ? "rigid_3d_multi_sphere_runtime_z_up_v2"
            : "rigid_3d_multi_sphere_runtime_v1");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_mixed_shape_runtime_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DMixedShapeRuntimeSummary summary;
    char text[32768];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d mixed-shape runtime summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid3d_mixed_shape_runtime_summary_init(profile_name, &summary) ||
        !ball_rigid3d_mixed_shape_runtime_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D mixed-shape runtime summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_mixed_shape_runtime\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=%s\n",
        strcmp(summary.coordinate_system, "right_handed_z_up_meters") == 0
            ? "rigid_3d_mixed_shape_runtime_z_up_v2"
            : "rigid_3d_mixed_shape_runtime_v1");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_mixed_shape_diagnostic_mode(FILE* stream, const char* profile_name) {
    BallRigid3DMixedShapeDiagnosticSummary summary;
    char text[32768];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d mixed-shape diagnostic mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid3d_mixed_shape_diagnostic_summary_init(profile_name, &summary) ||
        !ball_rigid3d_mixed_shape_diagnostic_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D mixed-shape diagnostic failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_mixed_shape_diagnostic\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=rigid_3d_mixed_shape_diagnostic_v1\n");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_dynamic_box_runtime_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DDynamicBoxRuntimeSummary summary;
    char text[32768];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d dynamic-box runtime summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid3d_dynamic_box_runtime_summary_init(profile_name, &summary) ||
        !ball_rigid3d_dynamic_box_runtime_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D dynamic-box runtime summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_dynamic_box_runtime\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=%s\n",
        strcmp(summary.coordinate_system, "right_handed_z_up_meters") == 0
            ? "rigid_3d_dynamic_box_runtime_z_up_v2"
            : "rigid_3d_dynamic_box_runtime_v1");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_sphere_dynamic_box_runtime_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DSphereDynamicBoxRuntimeSummary summary;
    char text[32768];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d sphere-dynamic-box runtime summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid3d_sphere_dynamic_box_runtime_summary_init(profile_name, &summary) ||
        !ball_rigid3d_sphere_dynamic_box_runtime_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D sphere-dynamic-box runtime summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_sphere_dynamic_box_runtime\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=%s\n",
        strcmp(summary.coordinate_system, "right_handed_z_up_meters") == 0
            ? "rigid_3d_sphere_dynamic_box_runtime_z_up_v2"
            : "rigid_3d_sphere_dynamic_box_runtime_v1");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_rotating_dynamic_box_runtime_summary_mode(FILE* stream, const char* profile_name) {
    if (stream == NULL) {
        fprintf(stderr, "rigid 3d rotating-dynamic-box runtime summary mode requires an output stream\n");
        return 1;
    }
    BallRigid3DRotatingDynamicBoxRuntimeSummary summary;
    char text[32768];
    if (!ball_rigid3d_rotating_dynamic_box_runtime_summary_init(profile_name, &summary) ||
        !ball_rigid3d_rotating_dynamic_box_runtime_summary_write(&summary, text, sizeof(text))) {
        fprintf(stderr, "rigid 3d rotating-dynamic-box runtime summary init/write failed\n");
        return 1;
    }
    fprintf(stream, "summary_mode=rigid_3d_rotating_dynamic_box_runtime\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=%s\n",
        strcmp(summary.coordinate_system, "right_handed_z_up_meters") == 0
            ? "rigid_3d_rotating_dynamic_box_runtime_z_up_v2"
            : "rigid_3d_rotating_dynamic_box_runtime_v1");
    fputs(text, stream);
    return 0;
}

int run_rigid_3d_sphere_rotating_box_runtime_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DSphereRotatingBoxRuntimeSummary summary;
    char text[32768];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d sphere-rotating-box runtime summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid3d_sphere_rotating_box_runtime_summary_init(profile_name, &summary) ||
        !ball_rigid3d_sphere_rotating_box_runtime_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D sphere-rotating-box runtime summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_sphere_rotating_box_runtime\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=%s\n",
        strcmp(summary.coordinate_system, "right_handed_z_up_meters") == 0
            ? "rigid_3d_sphere_rotating_box_runtime_z_up_v2"
            : "rigid_3d_sphere_rotating_box_runtime_v1");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_box_box_dynamic_runtime_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DBoxBoxDynamicRuntimeSummary summary;
    char text[32768];

    if (stream == NULL) {
        fprintf(stderr, "rigid 3d box-box dynamic runtime summary mode requires an output stream\n");
        return 2;
    }

    if (!ball_rigid3d_box_box_dynamic_runtime_summary_init(profile_name, &summary) ||
        !ball_rigid3d_box_box_dynamic_runtime_summary_write(&summary, text, sizeof(text))) {
        fprintf(
            stderr,
            "Rigid 3D box-box dynamic runtime summary failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }

    fprintf(stream, "summary_mode=rigid_3d_box_box_dynamic_runtime\n");
    fprintf(stream, "rigid_3d_profile=%s\n", summary.profile_name);
    fprintf(stream, "runtime_gate=%s\n",
        strcmp(summary.coordinate_system, "right_handed_z_up_meters") == 0
            ? "rigid_3d_box_box_dynamic_runtime_z_up_v2"
            : "rigid_3d_box_box_dynamic_runtime_v1");
    fprintf(stream, "%s", text);
    return 0;
}

int run_rigid_3d_multi_box_oriented_runtime_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DMultiBoxOrientedRuntimeSummary summary;
    char text[4096];
    if (stream == NULL || !ball_rigid3d_multi_box_oriented_runtime_summary_init(profile_name, &summary) ||
        !ball_rigid3d_multi_box_oriented_runtime_summary_write(&summary, text, sizeof(text))) return 1;
    fprintf(stream, "summary_mode=rigid_3d_multi_box_oriented_runtime\nrigid_3d_profile=%s\nruntime_gate=%s\n%s", summary.profile_name,
        strcmp(summary.coordinate_system, "right_handed_z_up_meters") == 0
            ? "rigid_3d_multi_box_oriented_runtime_z_up_v2"
            : "rigid_3d_multi_box_oriented_runtime_v1", text);
    return 0;
}

int run_rigid_3d_convex_world_runtime_summary_mode(FILE* stream, const char* profile_name) {
    BallRigid3DConvexWorldRuntimeSummary summary;
    char text[4096];
    if (stream == NULL) return 2;
    if (!ball_rigid3d_convex_world_runtime_summary_init(profile_name, &summary)) {
        fprintf(stderr, "Rigid 3D convex world runtime summary init failed for profile %s\n",
            profile_name != NULL ? profile_name : "(null)");
        BallRigid3DConvexWorldRuntimeState diagnostic_state;
        char diagnostic_text[1024];
        if (ball_rigid3d_convex_world_runtime_state_init(profile_name, &diagnostic_state)) {
            for (int i = 0; i < 480; ++i) {
                if (!ball_rigid3d_convex_world_runtime_state_step(&diagnostic_state)) {
                    if (ball_rigid3d_convex_world_runtime_failure_write(
                            &diagnostic_state, diagnostic_text, sizeof(diagnostic_text)))
                        fprintf(stderr, "%s\n", diagnostic_text);
                    break;
                }
            }
        } else fprintf(stderr,
            "rigid3d_convex_world_runtime_failure profile=%s stage=state_init\n",
            profile_name != NULL ? profile_name : "(null)");
        return 1;
    }
    if (!ball_rigid3d_convex_world_runtime_summary_write(&summary, text, sizeof(text))) {
        fprintf(stderr, "Rigid 3D convex world runtime summary write failed\n");
        return 1;
    }
    fprintf(stream,
        "summary_mode=rigid_3d_convex_world_runtime\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=%s\n%s",
        summary.profile_name,
        strcmp(summary.coordinate_system,"right_handed_z_up_meters")==0
            ? "rigid_3d_convex_world_runtime_z_up_v2"
            : "rigid_3d_convex_world_runtime_v1", text);
    return 0;
}

int run_rigid_3d_convex_foundation_audit_mode(FILE* stream, const char* profile_name) {
    BallRigid3DConvexFoundationAuditSummary summary;
    char text[4096];
    if (stream == NULL || !ball_rigid3d_convex_foundation_audit_run(
            profile_name, &summary) ||
        !ball_rigid3d_convex_foundation_audit_summary_validate(&summary) ||
        !ball_rigid3d_convex_foundation_audit_summary_write(
            &summary, text, sizeof(text))) return 1;
    fprintf(stream,
        "summary_mode=rigid_3d_convex_foundation_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_convex_foundation_audit_v1\n%s",
        summary.profile_name, text);
    return summary.failures == 0 ? 0 : 1;
}

int run_rigid_3d_convex_temporal_audit_mode(FILE* stream, const char* profile_name) {
    BallRigid3DConvexTemporalAuditSummary summary;
    char text[4096];
    if (stream == NULL || !ball_rigid3d_convex_temporal_audit_run(
            profile_name, &summary) ||
        !ball_rigid3d_convex_temporal_audit_summary_validate(&summary) ||
        !ball_rigid3d_convex_temporal_audit_summary_write(
            &summary, text, sizeof(text))) return 1;
    fprintf(stream,
        "summary_mode=rigid_3d_convex_temporal_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=%s\n%s",
        summary.profile_name,
        strcmp(summary.profile_name, "convex_temporal_scale_z_up_v2") == 0
            ? "rigid_3d_convex_temporal_audit_z_up_v2"
            : "rigid_3d_convex_temporal_audit_v1",
        text);
    return summary.failures == 0 ? 0 : 1;
}

int run_rigid_3d_convex_multibody_audit_mode(FILE* stream, const char* profile_name) {
    BallRigid3DConvexMultibodyAuditSummary summary;
    char text[4096];
    if (stream == NULL || !ball_rigid3d_convex_multibody_audit_run(
            profile_name, &summary) ||
        !ball_rigid3d_convex_multibody_audit_summary_validate(&summary) ||
        !ball_rigid3d_convex_multibody_audit_summary_write(
            &summary, text, sizeof(text))) return 1;
    fprintf(stream,
        "summary_mode=rigid_3d_convex_multibody_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=%s\n%s",
        summary.profile_name,
        strcmp(summary.profile_name, "convex_multibody_stress_z_up_v2") == 0
            ? "rigid_3d_convex_multibody_audit_z_up_v2"
            : "rigid_3d_convex_multibody_audit_v1",
        text);
    return summary.failures == 0 ? 0 : 1;
}

int run_rigid_3d_convex_contact_churn_audit_mode(FILE* stream, const char* profile_name) {
    BallRigid3DConvexContactChurnAuditSummary summary;
    char text[4096];
    if (stream == NULL || !ball_rigid3d_convex_contact_churn_audit_run(
            profile_name, &summary) ||
        !ball_rigid3d_convex_contact_churn_audit_summary_validate(&summary) ||
        !ball_rigid3d_convex_contact_churn_audit_summary_write(
            &summary, text, sizeof(text))) return 1;
    fprintf(stream,
        "summary_mode=rigid_3d_convex_contact_churn_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_convex_contact_churn_audit_v1\n%s",
        summary.profile_name, text);
    return summary.failures == 0 ? 0 : 1;
}

int run_rigid_3d_convex_degeneracy_audit_mode(FILE* stream, const char* profile_name) {
    BallRigid3DConvexDegeneracyAuditSummary summary;
    char text[4096];
    if (stream == NULL || !ball_rigid3d_convex_degeneracy_audit_run(
            profile_name, &summary) ||
        !ball_rigid3d_convex_degeneracy_audit_summary_validate(&summary) ||
        !ball_rigid3d_convex_degeneracy_audit_summary_write(
            &summary, text, sizeof(text))) return 1;
    fprintf(stream,
        "summary_mode=rigid_3d_convex_degeneracy_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_convex_degeneracy_audit_v1\n%s",
        summary.profile_name, text);
    return summary.failures == 0 ? 0 : 1;
}

int run_rigid_3d_convex_perturbation_audit_mode(FILE* stream, const char* profile_name) {
    BallRigid3DConvexPerturbationAuditSummary summary;
    char summary_text[2048];
    if (stream == NULL || !ball_rigid3d_convex_perturbation_audit_run(
            profile_name, &summary) ||
        !ball_rigid3d_convex_perturbation_audit_summary_validate(&summary) ||
        !ball_rigid3d_convex_perturbation_audit_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_convex_perturbation_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_convex_perturbation_audit_v1\n%s",
        profile_name, summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_convex_differential_audit_mode(FILE* stream, const char* profile_name) {
    BallRigid3DConvexDifferentialAuditSummary summary;
    char summary_text[2048];
    if (stream == NULL || !ball_rigid3d_convex_differential_audit_run(
            profile_name, &summary) ||
        !ball_rigid3d_convex_differential_audit_summary_validate(&summary) ||
        !ball_rigid3d_convex_differential_audit_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_convex_differential_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_convex_differential_audit_v1\n%s",
        profile_name, summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_sphere_polytope_differential_audit_mode(FILE* stream,
    const char* profile_name) {
    BallRigid3DSpherePolytopeDifferentialSummary summary;
    char summary_text[4096];
    if (stream == NULL ||
        !ball_rigid3d_sphere_polytope_differential_audit_run(
            profile_name, &summary) ||
        !ball_rigid3d_sphere_polytope_differential_summary_validate(&summary) ||
        !ball_rigid3d_sphere_polytope_differential_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_sphere_polytope_differential_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_sphere_polytope_differential_audit_v1\n%s",
        profile_name, summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_sphere_polytope_witness_audit_mode(FILE* stream,
    const char* profile_name) {
    BallRigid3DSpherePolytopeWitnessSummary summary;
    char summary_text[4096];
    if (stream == NULL ||
        !ball_rigid3d_sphere_polytope_witness_audit_run(
            profile_name, &summary) ||
        !ball_rigid3d_sphere_polytope_witness_summary_validate(&summary) ||
        !ball_rigid3d_sphere_polytope_witness_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_sphere_polytope_witness_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_sphere_polytope_witness_audit_v1\n%s",
        profile_name, summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_polytope_manifold_audit_mode(FILE* stream,
    const char* profile_name) {
    BallRigid3DPolytopeManifoldAuditSummary summary;
    char summary_text[4096];
    if (stream == NULL ||
        !ball_rigid3d_polytope_manifold_audit_run(profile_name, &summary) ||
        !ball_rigid3d_polytope_manifold_audit_summary_validate(&summary) ||
        !ball_rigid3d_polytope_manifold_audit_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_polytope_manifold_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_polytope_manifold_audit_v1\n%s",
        profile_name, summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_polytope_manifold_persistence_audit_mode(FILE* stream,
    const char* profile_name) {
    BallRigid3DPolytopePersistenceAuditSummary summary;
    char summary_text[4096];
    if (stream == NULL ||
        !ball_rigid3d_polytope_persistence_audit_run(profile_name, &summary) ||
        !ball_rigid3d_polytope_persistence_audit_summary_validate(&summary) ||
        !ball_rigid3d_polytope_persistence_audit_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_polytope_manifold_persistence_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_polytope_manifold_persistence_audit_v1\n%s",
        profile_name, summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_polytope_persistence_trajectory_audit_mode(FILE* stream,
    const char* profile_name) {
    BallRigid3DPolytopeTrajectoryAuditSummary summary;
    char summary_text[4096];
    if (stream == NULL ||
        !ball_rigid3d_polytope_trajectory_audit_run(profile_name, &summary) ||
        !ball_rigid3d_polytope_trajectory_audit_summary_validate(&summary) ||
        !ball_rigid3d_polytope_trajectory_audit_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_polytope_persistence_trajectory_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_polytope_persistence_trajectory_audit_v1\n%s",
        profile_name, summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_convex_persistence_stress_audit_mode(FILE* stream,
    const char* profile_name) {
    BallRigid3DConvexPersistenceStressAuditSummary summary;
    char summary_text[4096];
    if (stream == NULL ||
        !ball_rigid3d_convex_persistence_stress_audit_run(profile_name, &summary) ||
        !ball_rigid3d_convex_persistence_stress_audit_summary_validate(&summary) ||
        !ball_rigid3d_convex_persistence_stress_audit_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_convex_persistence_stress_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=%s\n%s",
        profile_name,
        strcmp(profile_name, "heterogeneous_persistence_z_up_v2") == 0
            ? "rigid_3d_convex_persistence_stress_audit_z_up_v2"
            : "rigid_3d_convex_persistence_stress_audit_v1",
        summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_mixed_convex_persistence_audit_mode(FILE* stream,
    const char* profile_name) {
    BallRigid3DMixedConvexPersistenceAuditSummary summary;
    char summary_text[4096];
    if (stream == NULL ||
        !ball_rigid3d_mixed_convex_persistence_audit_run(profile_name, &summary) ||
        !ball_rigid3d_mixed_convex_persistence_audit_summary_validate(&summary) ||
        !ball_rigid3d_mixed_convex_persistence_audit_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_mixed_convex_persistence_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_mixed_convex_persistence_audit_v1\n%s",
        profile_name, summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_convex_motion_audit_mode(FILE* stream,
    const char* profile_name) {
    BallRigid3DConvexMotionAuditSummary summary;
    char summary_text[2048];
    if (stream == NULL ||
        !ball_rigid3d_convex_motion_audit_run(profile_name, &summary) ||
        !ball_rigid3d_convex_motion_audit_summary_validate(&summary) ||
        !ball_rigid3d_convex_motion_audit_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_convex_motion_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_convex_motion_audit_v1\n%s",
        profile_name, summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_convex_cast_audit_mode(FILE* stream,
    const char* profile_name) {
    BallRigid3DConvexCastAuditSummary summary;
    char summary_text[2048];
    if (stream == NULL ||
        !ball_rigid3d_convex_cast_audit_run(profile_name, &summary) ||
        !ball_rigid3d_convex_cast_audit_summary_validate(&summary) ||
        !ball_rigid3d_convex_cast_audit_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_convex_cast_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_convex_cast_audit_v1\n%s",
        profile_name, summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_convex_ccd_shadow_audit_mode(FILE* stream,
    const char* profile_name) {
    BallRigid3DConvexCcdShadowAuditSummary summary;
    char summary_text[4096];
    if (stream == NULL ||
        !ball_rigid3d_convex_ccd_shadow_audit_run(profile_name, &summary) ||
        !ball_rigid3d_convex_ccd_shadow_audit_summary_validate(&summary) ||
        !ball_rigid3d_convex_ccd_shadow_audit_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_convex_ccd_shadow_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_convex_ccd_shadow_audit_v1\n%s",
        profile_name, summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_convex_ccd_response_audit_mode(FILE* stream,
    const char* profile_name) {
    BallRigid3DConvexCcdResponseAuditSummary summary;
    char summary_text[2048];
    if (stream == NULL ||
        !ball_rigid3d_convex_ccd_response_audit_run(profile_name, &summary) ||
        !ball_rigid3d_convex_ccd_response_audit_summary_validate(&summary) ||
        !ball_rigid3d_convex_ccd_response_audit_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_convex_ccd_response_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_convex_ccd_response_audit_v1\n%s",
        profile_name, summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_convex_ccd_runtime_audit_mode(FILE* stream,
    const char* profile_name) {
    BallRigid3DConvexCcdRuntimeAuditSummary summary;
    char summary_text[2048];
    if (stream == NULL ||
        !ball_rigid3d_convex_ccd_runtime_audit_run(profile_name, &summary) ||
        !ball_rigid3d_convex_ccd_runtime_audit_summary_validate(&summary) ||
        !ball_rigid3d_convex_ccd_runtime_audit_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_convex_ccd_runtime_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=%s\n%s",
        profile_name,
        strcmp(profile_name, "convex_ccd_runtime_z_up_v2") == 0
            ? "rigid_3d_convex_ccd_runtime_audit_z_up_v2"
            : "rigid_3d_convex_ccd_runtime_audit_v1",
        summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_convex_ccd_rotation_stress_audit_mode(FILE* stream,
    const char* profile_name) {
    BallRigid3DRotationStressSummary summary;
    char summary_text[3072];
    if (stream == NULL ||
        !ball_rigid3d_rotation_stress_audit_run(profile_name, &summary) ||
        !ball_rigid3d_rotation_stress_summary_validate(&summary) ||
        !ball_rigid3d_rotation_stress_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_convex_ccd_rotation_stress_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_convex_ccd_rotation_stress_audit_v1\n%s",
        profile_name, summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_convex_ccd_rotation_runtime_stress_audit_mode(
    FILE* stream, const char* profile_name) {
    BallRigid3DRotationRuntimeStressSummary summary;
    char summary_text[3072];
    if (stream == NULL ||
        !ball_rigid3d_rotation_runtime_stress_audit_run(
            profile_name, &summary) ||
        !ball_rigid3d_rotation_runtime_stress_summary_validate(&summary) ||
        !ball_rigid3d_rotation_runtime_stress_summary_write(
            &summary, summary_text, sizeof(summary_text))) return 1;
    return fprintf(stream,
        "summary_mode=rigid_3d_convex_ccd_rotation_runtime_stress_audit\n"
        "rigid_3d_profile=%s\n"
        "runtime_gate=rigid_3d_convex_ccd_rotation_runtime_stress_audit_v1\n%s",
        profile_name, summary_text) < 0 ? 1 : 0;
}

int run_rigid_3d_convex_ccd_visual_compare_summary_mode(FILE* stream,
    const char* profile_name) {
    BallRigid3DCcdVisualCompareState state;
    char summary_text[2048];
    if (stream == NULL ||
        !ball_rigid3d_ccd_visual_compare_state_init(profile_name, &state))
        return 1;
    for (int frame = 0;
        frame < BALL_RIGID3D_CCD_VISUAL_COMPARE_PREVIEW_FRAMES; ++frame)
        if (!ball_rigid3d_ccd_visual_compare_state_step(&state)) return 1;
    if (!ball_rigid3d_ccd_visual_compare_state_validate(&state) ||
        !ball_rigid3d_ccd_visual_compare_summary_write(
            &state, summary_text, sizeof(summary_text))) return 1;
    if (fprintf(stream,
            "summary_mode=rigid_3d_convex_ccd_visual_compare\n"
            "rigid_3d_profile=%s\n"
            "runtime_gate=rigid_3d_convex_ccd_visual_compare_v1\n%s\n",
            profile_name, summary_text) < 0) return 1;
    for (int i = 0; i < BALL_RIGID3D_CCD_VISUAL_COMPARE_LANE_COUNT; ++i) {
        const BallRigid3DCcdVisualCompareLane* lane = &state.lanes[i];
        if (fprintf(stream,
                "lane=%d fixture=%s ccd=%d result=%s caught=%d tunneled=%d "
                "angular=%d toi=%.9g subevents=%d recovered=%d "
                "final=(%.9g,%.9g,%.9g)m velocity=(%.9g,%.9g,%.9g)mps\n",
                i,
                lane->fixture == BALL_RIGID3D_CCD_VISUAL_COMPARE_WALL
                    ? "wall" : "wedge",
                lane->ccd_enabled ? 1 : 0,
                ball_rigid3d_convex_ccd_runtime_kind_name(lane->result.kind),
                lane->ccd_caught ? 1 : 0,
                lane->discrete_tunneled ? 1 : 0,
                lane->angular_response ? 1 : 0,
                lane->result.response.earliest_toi_fraction,
                lane->result.ccd_subevents,
                lane->result.endpoint_misses_recovered,
                lane->dynamic_body.position_m.x,
                lane->dynamic_body.position_m.y,
                lane->dynamic_body.position_m.z,
                lane->dynamic_body.velocity_mps.x,
                lane->dynamic_body.velocity_mps.y,
                lane->dynamic_body.velocity_mps.z) < 0) return 1;
    }
    return 0;
}
