#include "physics/rigid3d/rigid_collision_scenario_descriptor_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static const struct {
    const char* suffix;
    BallRigidCollisionScenarioPlacement3D placement;
    double offset_relative;
    BallConvexPenetrationKind3D expected;
    double minimum_depth_relative;
    double maximum_depth_relative;
} S0_CASES[] = {
    {"separated", BALL_RIGID_COLLISION_SCENARIO_PLACEMENT_3D_SEPARATED,
     0.05, BALL_CONVEX_PENETRATION_3D_SEPARATED, 0.0, 0.0},
    {"touching", BALL_RIGID_COLLISION_SCENARIO_PLACEMENT_3D_TOUCHING,
     0.0, BALL_CONVEX_PENETRATION_3D_TOUCHING, 0.0, 0.0},
    {"shallow_overlap",
     BALL_RIGID_COLLISION_SCENARIO_PLACEMENT_3D_SHALLOW_OVERLAP,
     -0.01, BALL_CONVEX_PENETRATION_3D_OVERLAP, 0.001, 0.03}
};

bool ball_rigid_collision_scenario_descriptor_3d_validate(
    const BallRigidCollisionScenarioDescriptor3D* d) {
    const bool legacy_v1 = d && d->schema &&
        strcmp(d->schema, BALL_RIGID_COLLISION_SCENARIO_SCHEMA_3D) == 0 &&
        d->scenario_version == 1 && d->coordinate_system == NULL;
    const bool native_z_up_v2 = d && d->schema &&
        strcmp(d->schema, BALL_RIGID_COLLISION_SCENARIO_SCHEMA_Z_UP_3D) == 0 &&
        d->scenario_version == 2 && d->coordinate_system &&
        strcmp(d->coordinate_system,
               BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D) == 0;
    if (!d || (!legacy_v1 && !native_z_up_v2) ||
        !d->scenario_id[0] ||
        d->kind < BALL_RIGID_COLLISION_SCENARIO_3D_S0_FIXED_QUERY ||
        d->kind > BALL_RIGID_COLLISION_SCENARIO_3D_P40_C2_C4_RESPONSE ||
        d->fixture_id < BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX ||
        d->fixture_id >= BALL_COLLISION_REPRESENTATION_FIXTURE_3D_COUNT ||
        d->representation_role < BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE ||
        d->representation_role > BALL_COLLISION_REPRESENTATION_ROLE_3D_SINGLE_HULL_CONTROL ||
        d->placement_axis < 0 || d->placement_axis > 2 ||
        !isfinite(d->surface_offset_relative) ||
        !isfinite(d->common_translation_m.x) ||
        !isfinite(d->common_translation_m.y) ||
        !isfinite(d->common_translation_m.z) ||
        !isfinite(d->minimum_overlap_depth_relative) ||
        !isfinite(d->maximum_overlap_depth_relative) ||
        d->minimum_overlap_depth_relative < 0.0 ||
        d->maximum_overlap_depth_relative < d->minimum_overlap_depth_relative)
        return false;
    if (d->kind == BALL_RIGID_COLLISION_SCENARIO_3D_S0_FIXED_QUERY &&
        (d->representation_role == BALL_COLLISION_REPRESENTATION_ROLE_3D_SINGLE_HULL_CONTROL ||
         !(d->required_representation_capabilities &
           BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY)))
        return false;
    return true;
}

size_t ball_rigid_collision_scenario_s0_descriptor_count_3d(void) {
    return sizeof(S0_CASES) / sizeof(S0_CASES[0]);
}

bool ball_rigid_collision_scenario_s0_descriptor_3d(
    size_t index,
    BallCollisionRepresentationFixtureId3D fixture_id,
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioDescriptor3D* output) {
    if (!output || index >= ball_rigid_collision_scenario_s0_descriptor_count_3d() ||
        fixture_id < BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX ||
        fixture_id > BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C3_STEPPED_CROSS ||
        role < BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE ||
        role > BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT)
        return false;
    *output = (BallRigidCollisionScenarioDescriptor3D){
        .schema = BALL_RIGID_COLLISION_SCENARIO_SCHEMA_3D,
        .scenario_version = 1,
        .kind = BALL_RIGID_COLLISION_SCENARIO_3D_S0_FIXED_QUERY,
        .fixture_id = fixture_id,
        .representation_role = role,
        .required_representation_capabilities =
            BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY |
            BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND,
        .placement = S0_CASES[index].placement,
        .placement_axis = 0,
        .surface_offset_relative = S0_CASES[index].offset_relative,
        .common_translation_m = {7.25, -3.5, 2.125},
        .expected_query_kind = S0_CASES[index].expected,
        .minimum_overlap_depth_relative = S0_CASES[index].minimum_depth_relative,
        .maximum_overlap_depth_relative = S0_CASES[index].maximum_depth_relative
    };
    snprintf(output->scenario_id, sizeof(output->scenario_id),
             "s0_v1_%s_%s_%s",
             ball_collision_representation_fixture_3d_get(fixture_id)->calibration_id,
             role == BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE
                 ? "authored_reference" : "compiler_output",
             S0_CASES[index].suffix);
    return ball_rigid_collision_scenario_descriptor_3d_validate(output);
}
