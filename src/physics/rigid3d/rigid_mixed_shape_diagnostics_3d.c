// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid3d/rigid_mixed_shape_diagnostics_3d.h"

#include "physics/collision3d/collision_contacts_3d.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

typedef struct BallRigid3DMixedShapeDiagnosticProbe {
    const char* name;
    const char* case_class;
    int expected_hit;
    BallCollisionVec3 center_m;
    BallCollisionVec3 expected_normal;
    BallCollisionVec3 expected_point_m;
    double expected_penetration_m;
} BallRigid3DMixedShapeDiagnosticProbe;

static const char* BALL_RIGID3D_MIXED_SHAPE_DIAGNOSTIC_PROFILE = "sphere_box_probe_matrix_v1";
static const char* BALL_RIGID3D_MIXED_SHAPE_RUNTIME_PROFILE = "sphere_box_obstacle_v1";

static bool diagnostic_append(char* buffer, size_t buffer_size, size_t* used, const char* format, ...) {
    va_list args;
    int written;

    if (buffer == NULL || used == NULL || format == NULL || *used >= buffer_size) {
        return false;
    }

    va_start(args, format);
    written = vsnprintf(buffer + *used, buffer_size - *used, format, args);
    va_end(args);

    if (written < 0 || (size_t)written >= buffer_size - *used) {
        return false;
    }

    *used += (size_t)written;
    return true;
}

static bool diagnostic_near(double actual, double expected, double tolerance) {
    return fabs(actual - expected) <= tolerance;
}

static bool diagnostic_vec3_near(BallCollisionVec3 actual, BallCollisionVec3 expected, double tolerance) {
    return diagnostic_near(actual.x, expected.x, tolerance) &&
           diagnostic_near(actual.y, expected.y, tolerance) &&
           diagnostic_near(actual.z, expected.z, tolerance);
}

static bool diagnostic_source_is_sphere_box(const char* source_kind) {
    return source_kind != NULL && strstr(source_kind, "analytic_sphere_box_aabb") != NULL;
}

static void diagnostic_count_class(BallRigid3DMixedShapeDiagnosticSummary* summary, const char* case_class) {
    if (strcmp(case_class, "face") == 0) {
        ++summary->face_case_count;
    } else if (strcmp(case_class, "corner") == 0) {
        ++summary->corner_case_count;
    } else if (strcmp(case_class, "inside") == 0) {
        ++summary->inside_case_count;
    } else if (strcmp(case_class, "separated") == 0) {
        ++summary->separated_case_count;
    }
}

static BallRigid3DMixedShapeDiagnosticCase diagnostic_run_probe(
    const BallRigid3DMixedShapeDiagnosticProbe* probe,
    const BallCollisionShape3D* sphere,
    const BallCollisionShape3D* box) {
    BallContactManifold3D manifold = ball_contact_manifold_3d_zero();
    BallRigid3DMixedShapeDiagnosticCase result = {
        .name = probe->name,
        .case_class = probe->case_class,
        .expected_hit = probe->expected_hit,
        .observed_hit = 0,
        .pass = 0,
        .normal = {0.0, 0.0, 0.0},
        .contact_point_m = {0.0, 0.0, 0.0},
        .penetration_m = 0.0,
        .source_kind = "none",
    };

    result.observed_hit = ball_contact_sphere_box_3d(
                              8901,
                              sphere,
                              probe->center_m,
                              8991,
                              box,
                              ball_collision_vec3(0.000, 0.590, 0.000),
                              &manifold)
                          ? 1
                          : 0;

    if (result.observed_hit) {
        result.normal = manifold.normal_from_a_to_b;
        result.contact_point_m = manifold.contact_points_m[0];
        result.penetration_m = manifold.penetration_depth_m;
        result.source_kind = manifold.source_kind != NULL ? manifold.source_kind : "none";
    }

    result.pass = (result.expected_hit == result.observed_hit);
    if (result.pass && result.expected_hit) {
        result.pass = manifold.contact_point_count == 1 &&
                      diagnostic_source_is_sphere_box(manifold.source_kind) &&
                      diagnostic_vec3_near(result.normal, probe->expected_normal, 0.000001) &&
                      diagnostic_vec3_near(result.contact_point_m, probe->expected_point_m, 0.000001) &&
                      diagnostic_near(result.penetration_m, probe->expected_penetration_m, 0.000001);
    }

    return result;
}

bool ball_rigid3d_mixed_shape_diagnostic_summary_init(
    const char* profile_name,
    BallRigid3DMixedShapeDiagnosticSummary* out_summary) {
    static const BallRigid3DMixedShapeDiagnosticProbe probes[] = {
        {"x_pos_face", "face", 1, {0.620, 0.590, 0.000}, {1.000, 0.000, 0.000}, {0.440, 0.590, 0.000}, 0.060},
        {"x_neg_face", "face", 1, {-0.620, 0.590, 0.000}, {-1.000, 0.000, 0.000}, {-0.440, 0.590, 0.000}, 0.060},
        {"z_pos_face", "face", 1, {0.000, 0.590, 0.620}, {0.000, 0.000, 1.000}, {0.000, 0.590, 0.440}, 0.060},
        {"y_pos_face", "face", 1, {0.000, 1.090, 0.000}, {0.000, 1.000, 0.000}, {0.000, 0.910, 0.000}, 0.060},
        {"xz_pos_corner", "corner", 1, {0.580, 0.590, 0.580}, {0.707107, 0.000, 0.707107}, {0.440, 0.590, 0.440}, 0.042010},
        {"inside_center", "inside", 1, {0.000, 0.590, 0.000}, {0.000, 1.000, 0.000}, {0.000, 0.590, 0.000}, 0.560},
        {"separated_x", "separated", 0, {1.200, 0.590, 0.000}, {0.000, 0.000, 0.000}, {0.000, 0.000, 0.000}, 0.000},
    };
    const int probe_count = (int)(sizeof(probes) / sizeof(probes[0]));
    const BallCollisionShape3D sphere = ball_collision_shape_3d_sphere(0.240);
    const BallCollisionShape3D box = ball_collision_shape_3d_box(ball_collision_vec3(0.440, 0.320, 0.440));
    BallRigid3DMixedShapeRuntimeSummary runtime_summary;

    if (profile_name == NULL || out_summary == NULL ||
        strcmp(profile_name, BALL_RIGID3D_MIXED_SHAPE_DIAGNOSTIC_PROFILE) != 0 ||
        probe_count > BALL_RIGID3D_MIXED_SHAPE_DIAGNOSTIC_MAX_CASES) {
        return false;
    }

    memset(out_summary, 0, sizeof(*out_summary));
    out_summary->profile_name = BALL_RIGID3D_MIXED_SHAPE_DIAGNOSTIC_PROFILE;
    out_summary->runtime_profile_name = BALL_RIGID3D_MIXED_SHAPE_RUNTIME_PROFILE;
    out_summary->all_cases_passed = 1;

    for (int i = 0; i < probe_count; ++i) {
        out_summary->cases[i] = diagnostic_run_probe(&probes[i], &sphere, &box);
        ++out_summary->case_count;
        diagnostic_count_class(out_summary, probes[i].case_class);

        if (out_summary->cases[i].observed_hit) {
            ++out_summary->hit_count;
        } else {
            ++out_summary->miss_count;
        }

        if (out_summary->cases[i].pass) {
            ++out_summary->pass_count;
        } else {
            ++out_summary->fail_count;
            out_summary->all_cases_passed = 0;
        }
    }

    if (!ball_rigid3d_mixed_shape_runtime_summary_init(BALL_RIGID3D_MIXED_SHAPE_RUNTIME_PROFILE, &runtime_summary)) {
        return false;
    }

    out_summary->runtime_contacts = runtime_summary.sphere_box_contacts;
    out_summary->runtime_responses = runtime_summary.sphere_box_response_events;
    out_summary->runtime_containment_violations = runtime_summary.containment_violations;
    for (int i = 0; i < BALL_RIGID3D_MIXED_SHAPE_FACE_COUNT; ++i) {
        out_summary->runtime_face_contacts[i] = runtime_summary.sphere_box_face_contacts[i];
    }
    out_summary->runtime_distinct_faces = runtime_summary.sphere_box_distinct_faces;
    out_summary->runtime_axis_coverage_count = runtime_summary.sphere_box_axis_coverage_count;
    out_summary->runtime_surface_passed = runtime_summary.sphere_box_contacts == 5 &&
                                          runtime_summary.sphere_box_response_events == 5 &&
                                          runtime_summary.containment_violations == 0 &&
                                          runtime_summary.sphere_box_distinct_faces >= 4 &&
                                          runtime_summary.sphere_box_axis_coverage_count == 3;
    out_summary->dynamic_boxes_deferred = 1;
    out_summary->oriented_boxes_deferred = 1;
    out_summary->generalized_shapes_deferred = 1;
    out_summary->visual_acceptance_deferred = 1;
    out_summary->runtime_2d_unchanged = 1;

    return true;
}

bool ball_rigid3d_mixed_shape_diagnostic_summary_write(
    const BallRigid3DMixedShapeDiagnosticSummary* summary,
    char* buffer,
    size_t buffer_size) {
    size_t used = 0;

    if (summary == NULL || buffer == NULL || buffer_size == 0) {
        return false;
    }

    buffer[0] = '\0';

    if (!diagnostic_append(
            buffer,
            buffer_size,
            &used,
            "rigid3d_mixed_shape_diagnostic profile=%s runtime_profile=%s cases=%d hits=%d misses=%d pass=%d face_cases=%d corner_cases=%d inside_cases=%d separated_cases=%d\n",
            summary->profile_name,
            summary->runtime_profile_name,
            summary->case_count,
            summary->hit_count,
            summary->miss_count,
            summary->all_cases_passed,
            summary->face_case_count,
            summary->corner_case_count,
            summary->inside_case_count,
            summary->separated_case_count)) {
        return false;
    }

    for (int i = 0; i < summary->case_count; ++i) {
        const BallRigid3DMixedShapeDiagnosticCase* probe = &summary->cases[i];
        if (!diagnostic_append(
                buffer,
                buffer_size,
                &used,
                "rigid3d_mixed_shape_diagnostic_case[%d]=name=%s class=%s expected=%s observed=%s normal=(%.3f,%.3f,%.3f) point=(%.3f,%.3f,%.3f)m penetration=%.6fm source=%s pass=%d\n",
                i,
                probe->name,
                probe->case_class,
                probe->expected_hit ? "hit" : "miss",
                probe->observed_hit ? "hit" : "miss",
                probe->normal.x,
                probe->normal.y,
                probe->normal.z,
                probe->contact_point_m.x,
                probe->contact_point_m.y,
                probe->contact_point_m.z,
                probe->penetration_m,
                probe->source_kind,
                probe->pass)) {
            return false;
        }
    }

    if (!diagnostic_append(
            buffer,
            buffer_size,
            &used,
            "rigid3d_mixed_shape_diagnostic_runtime_surface runtime_profile=%s contacts=%d responses=%d face_contacts=[x-:%d x+:%d y-:%d y+:%d z-:%d z+:%d] distinct_faces=%d axis_coverage=%d containment_violations=%d pass=%d\n",
            summary->runtime_profile_name,
            summary->runtime_contacts,
            summary->runtime_responses,
            summary->runtime_face_contacts[0],
            summary->runtime_face_contacts[1],
            summary->runtime_face_contacts[2],
            summary->runtime_face_contacts[3],
            summary->runtime_face_contacts[4],
            summary->runtime_face_contacts[5],
            summary->runtime_distinct_faces,
            summary->runtime_axis_coverage_count,
            summary->runtime_containment_violations,
            summary->runtime_surface_passed)) {
        return false;
    }

    return diagnostic_append(
        buffer,
        buffer_size,
        &used,
        "rigid3d_mixed_shape_diagnostic_scope dynamic_boxes=%s oriented_boxes=%s generalized_shapes=%s visual_acceptance=%s runtime_2d=%s flags=%d/%d/%d/%d/%d\n",
        summary->dynamic_boxes_deferred ? "deferred" : "ready",
        summary->oriented_boxes_deferred ? "deferred" : "ready",
        summary->generalized_shapes_deferred ? "deferred" : "ready",
        summary->visual_acceptance_deferred ? "deferred" : "ready",
        summary->runtime_2d_unchanged ? "unchanged" : "changed",
        summary->dynamic_boxes_deferred,
        summary->oriented_boxes_deferred,
        summary->generalized_shapes_deferred,
        summary->visual_acceptance_deferred,
        summary->runtime_2d_unchanged);
}
