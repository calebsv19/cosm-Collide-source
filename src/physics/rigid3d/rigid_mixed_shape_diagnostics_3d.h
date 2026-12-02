#ifndef BALL_BOUNCE_RIGID_MIXED_SHAPE_DIAGNOSTICS_3D_H
#define BALL_BOUNCE_RIGID_MIXED_SHAPE_DIAGNOSTICS_3D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/collision3d/collision_shapes_3d.h"
#include "physics/rigid3d/rigid_mixed_shape_runtime_3d.h"

#define BALL_RIGID3D_MIXED_SHAPE_DIAGNOSTIC_MAX_CASES 8

typedef struct BallRigid3DMixedShapeDiagnosticCase {
    const char* name;
    const char* case_class;
    int expected_hit;
    int observed_hit;
    int pass;
    BallCollisionVec3 normal;
    BallCollisionVec3 contact_point_m;
    double penetration_m;
    const char* source_kind;
} BallRigid3DMixedShapeDiagnosticCase;

typedef struct BallRigid3DMixedShapeDiagnosticSummary {
    const char* profile_name;
    const char* runtime_profile_name;
    int case_count;
    int hit_count;
    int miss_count;
    int pass_count;
    int fail_count;
    int face_case_count;
    int corner_case_count;
    int inside_case_count;
    int separated_case_count;
    int all_cases_passed;
    int runtime_contacts;
    int runtime_responses;
    int runtime_containment_violations;
    int runtime_face_contacts[BALL_RIGID3D_MIXED_SHAPE_FACE_COUNT];
    int runtime_distinct_faces;
    int runtime_axis_coverage_count;
    int runtime_surface_passed;
    int dynamic_boxes_deferred;
    int oriented_boxes_deferred;
    int generalized_shapes_deferred;
    int visual_acceptance_deferred;
    int runtime_2d_unchanged;
    BallRigid3DMixedShapeDiagnosticCase cases[BALL_RIGID3D_MIXED_SHAPE_DIAGNOSTIC_MAX_CASES];
} BallRigid3DMixedShapeDiagnosticSummary;

bool ball_rigid3d_mixed_shape_diagnostic_summary_init(
    const char* profile_name,
    BallRigid3DMixedShapeDiagnosticSummary* out_summary);
bool ball_rigid3d_mixed_shape_diagnostic_summary_write(
    const BallRigid3DMixedShapeDiagnosticSummary* summary,
    char* buffer,
    size_t buffer_size);

#endif
