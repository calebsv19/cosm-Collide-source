#include "physics/rigid3d/rigid_collision_scenario_manifest_guard_3d.h"

#include <stdio.h>
#include <string.h>
#include <math.h>

static const unsigned BASE_CAPABILITIES =
    BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_COMMON_SOURCE_BODY |
    BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_SEMANTIC_REGIONS |
    BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_SILHOUETTES |
    BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_DYNAMIC_COMPOUND;

static const BallRigidCollisionScenarioRepresentationPin3D PINS[] = {
    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX, "C0", "c0_box_v1",
     "ee123beedda982fd08995e31c138eeae1cef1ac34ad29aefd5351e10f90f7501",
     1, 1, UINT64_C(0x72a3fd1c31915523), UINT64_C(0x72a3fd1c31915523),
     UINT64_C(0xc039a00000000001), UINT64_C(0x72a3fd1c31915523)},
    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C1_L_BRACKET, "C1", "c1_l_bracket_v1",
     "1be7be9153ecce8d681dff00dd320b22bb316f75d5defb660c2984381d2867d9",
     2, 10, UINT64_C(0x98a089cbe316f4c5), UINT64_C(0x343d9312cf72a9db),
     UINT64_C(0xa5e321c5e1846176), UINT64_C(0x50dc5276a1061250)},
    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C2_U_CHANNEL, "C2", "c2_u_channel_v1",
     "0da0eacd10e7197c77923c29bcb6fcb0325616e9c21f7f18e2523a7440057aac",
     3, 12, UINT64_C(0x4eab5b20b0fc338f), UINT64_C(0xe9c7c9304418c57f),
     UINT64_C(0xa5e321c5e1846176), UINT64_C(0xd63d4c06c475c240)},
    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C3_STEPPED_CROSS, "C3", "c3_stepped_cross_v1",
     "d55fc796f8a94c9c25d13cfd83e77039556f96f9b1ee39e598dcdcea314f6ddf",
     5, 12, UINT64_C(0x9ab6a4ab307d664a), UINT64_C(0x916cc482cc0b2809),
     UINT64_C(0xa5e321c5e1846176), UINT64_C(0xdfa75c254591c7bf)},
    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C4_FACETED_CRESCENT, "C4", "c4_faceted_crescent_v1",
     "02926dcf9a984f1705117772e35ac6c83f1e231e751d265a5592b04ad00b1383",
     9, 12, UINT64_C(0x66e09896c84b9019), UINT64_C(0xa24dd34f02a08547),
     UINT64_C(0xa5e321c5e1846176), UINT64_C(0xe6d9ff139e3fc570)},
    {BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C5_OPEN_END_WRENCH, "C5", "c5_open_end_wrench_v1",
     "b6cd529603bec16accd3013705475f4f074f89d40ce63bee41864101667eafe2",
     18, 12, UINT64_C(0x8a6f550a5bc196bd), UINT64_C(0xde64e93536b1e670),
     UINT64_C(0xa5e321c5e1846176), UINT64_C(0x57d10e8da1b8dd11)}
};

const BallRigidCollisionScenarioRepresentationPin3D*
ball_rigid_collision_scenario_representation_pin_3d(
    BallCollisionRepresentationFixtureId3D fixture_id) {
    if (fixture_id < BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX ||
        fixture_id > BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C5_OPEN_END_WRENCH)
        return NULL;
    return &PINS[(size_t)fixture_id];
}

static bool ordered_ids(const BallCollisionRepresentationView3D* view,
                        const char* source_asset_id,
                        const char* role_token,
                        bool c0_compiler_control) {
    if (!view || !view->compound) return false;
    for (size_t i = 0; i < view->child_count; ++i) {
        char expected[64];
        if (c0_compiler_control)
            snprintf(expected, sizeof(expected), "%s_compiler_output_part",
                     source_asset_id);
        else
            snprintf(expected, sizeof(expected), "%s_%s_%02zu",
                     source_asset_id, role_token, i);
        if (!view->compound->children[i].asset ||
            strcmp(view->compound->children[i].asset->asset_id, expected))
            return false;
    }
    return true;
}

static bool near(double a, double b, double tolerance) {
    return fabs(a - b) <= tolerance * fmax(1.0, fmax(fabs(a), fabs(b)));
}

static bool common_source_body(const BallCollisionRepresentationSet3D* set,
                               double tolerance) {
    for (size_t i = 0; i < 3; ++i) {
        const BallCollisionCompoundAsset3D* compound = set->views[i].compound;
        if (!compound || !ball_collision_compound_asset_3d_validate(compound) ||
            !compound->mass_properties_from_source_solid ||
            !near(compound->total_volume_m3, set->source_unit_mass.volume_m3,
                  tolerance) ||
            !near(compound->local_center_of_mass_m.x, 0.0, tolerance) ||
            !near(compound->local_center_of_mass_m.y, 0.0, tolerance) ||
            !near(compound->local_center_of_mass_m.z, 0.0, tolerance)) return false;
        for (int row = 0; row < 3; ++row)
            for (int column = 0; column < 3; ++column) {
                double expected = 0.0;
                if (row == column) expected = row == 0
                    ? set->source_principal_frame.unit_mass_moments_m2.x
                    : (row == 1
                        ? set->source_principal_frame.unit_mass_moments_m2.y
                        : set->source_principal_frame.unit_mass_moments_m2.z);
                if (!near(compound->unit_mass_inertia_center_m2.m[row][column],
                          expected, tolerance)) return false;
            }
    }
    return true;
}

bool ball_rigid_collision_scenario_representation_set_3d_validate(
    const BallCollisionRepresentationSet3D* set,
    unsigned required_capabilities) {
    if (!set || !set->fixture) return false;
    const BallRigidCollisionScenarioRepresentationPin3D* pin =
        ball_rigid_collision_scenario_representation_pin_3d(set->fixture->id);
    if (!pin) return false;
    const unsigned capabilities = BASE_CAPABILITIES |
        (set->fixture->cavity_required
             ? BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_CAVITY_PROBES : 0u);
    const BallCollisionRepresentationView3D* reference =
        &set->views[BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE];
    const BallCollisionRepresentationView3D* compiler =
        &set->views[BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT];
    if (strcmp(pin->calibration_id, set->fixture->calibration_id) ||
        strcmp(pin->source_asset_id, set->fixture->asset_id) ||
        strcmp(pin->source_sha256, set->fixture->source_sha256) ||
        (required_capabilities & ~capabilities) || !reference || !compiler ||
        reference->role != BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE ||
        compiler->role != BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT ||
        reference->child_count != pin->authored_reference_child_count ||
        compiler->child_count != pin->compiler_output_child_count ||
        reference->output_hash != pin->authored_reference_geometry_hash ||
        set->compiler_source_hash != pin->compiler_source_hash ||
        set->compiler_settings_hash != pin->compiler_settings_hash ||
        compiler->output_hash != pin->compiler_output_hash ||
        !common_source_body(set, 1e-8) ||
        !ordered_ids(reference, pin->source_asset_id, "reference_region", false) ||
        !ordered_ids(compiler, pin->source_asset_id, "compiler_child",
                     set->fixture->id == BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX))
        return false;
    return true;
}

bool ball_rigid_collision_scenario_representation_set_z_up_3d_validate(
    const BallCollisionRepresentationSet3D* set,
    unsigned required_capabilities) {
    if (!set || !set->fixture) return false;
    const BallRigidCollisionScenarioRepresentationPin3D* pin =
        ball_rigid_collision_scenario_representation_pin_3d(set->fixture->id);
    if (!pin) return false;
    const unsigned capabilities = BASE_CAPABILITIES |
        (set->fixture->cavity_required
             ? BALL_COLLISION_REPRESENTATION_CAPABILITY_3D_CAVITY_PROBES : 0u);
    const BallCollisionRepresentationView3D* reference =
        &set->views[BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE];
    const BallCollisionRepresentationView3D* compiler =
        &set->views[BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT];
    return strcmp(pin->calibration_id, set->fixture->calibration_id) == 0 &&
        strcmp(pin->source_asset_id, set->fixture->asset_id) == 0 &&
        strcmp(pin->source_sha256, set->fixture->source_sha256) == 0 &&
        !(required_capabilities & ~capabilities) &&
        reference->role ==
            BALL_COLLISION_REPRESENTATION_ROLE_3D_AUTHORED_REFERENCE &&
        compiler->role ==
            BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT &&
        reference->child_count > 0 && compiler->child_count > 0 &&
        common_source_body(set, 1e-8) &&
        ordered_ids(reference, pin->source_asset_id, "reference_region", false) &&
        ordered_ids(compiler, pin->source_asset_id, "compiler_child",
                    set->fixture->id ==
                        BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C0_BOX);
}
