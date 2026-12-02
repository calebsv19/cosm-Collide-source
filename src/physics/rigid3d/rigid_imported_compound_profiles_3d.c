#include "physics/rigid3d/rigid_imported_compound_profiles_3d.h"

#include <math.h>
#include <string.h>

static const BallRigid3DImportedCompoundProfile kProfiles[] = {
    {
        "stl_convex_drop_v1", "Convex STL Drop: 1 collision hull",
        "low_poly_cube_v1.bcd3", "low_poly_floor_v1.bcd3",
        {0.0, 1.8, 0.0}, {0.0, -0.1, 0.0}, {0.0, 0.0, 0.0},
        {0.0, -0.175, 0.0}, {0.0, 0.0, 1.0}, 0.0, -1.0, 0.0,
        0.15, 0.45, 3.0, 6.0,
        {0.0, 0.45, 0.0}, 1.2, 0.35, 1.0,
        false, false, false, true, true, false, 960,
        BALL_RIGID3D_IMPORTED_COMPOUND_MOTION_PLANE_XY, 2, 0, 0u,
        {0.0, 0.0, 0.0}, 0.0, false,
    },
    {
        "stl_u_bracket_drop_v1", "Concave U-Bracket: 3 convex hulls",
        "low_poly_u_bracket_v1.bcd3", "low_poly_floor_v1.bcd3",
        {0.0, 1.25, 0.0}, {0.15, -0.1, 0.0}, {0.0, 0.0, 0.0},
        {0.0, -0.175, 0.0}, {0.0, 0.0, 1.0}, 0.0, -1.0, 0.0,
        0.15, 0.45, 3.0, 6.0,
        {0.0, 1.1, 0.0}, 1.6, 0.35, 1.0,
        false, false, false, true, true, false, 960,
        BALL_RIGID3D_IMPORTED_COMPOUND_MOTION_PLANE_XY, 2, 0, 0u,
        {0.0, 0.0, 0.0}, 0.0, false,
    },
    {
        "stl_arch_passage_v1", "Concave Arch Passage: 3 convex hulls",
        "low_poly_cube_v1.bcd3", "low_poly_arch_v1.bcd3",
        {0.0, -0.1, 2.2}, {0.0, 0.0, -0.9}, {0.0, 0.0, 0.0},
        {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 0.0, -1.0, 0.0,
        0.15, 0.45, 3.0, 6.0,
        {0.0, -0.1, -2.2}, 1.2, 0.35, 0.55,
        false, false, false, false, false, true, 1200,
        BALL_RIGID3D_IMPORTED_COMPOUND_MOTION_PLANE_YZ, 0, 0, 0u,
        {0.0, 0.0, 0.0}, 0.0, false,
    },
    {
        "stl_faceted_boulder_roll_v1", "Faceted Boulder Roll: visible support-face settlement",
        "low_poly_faceted_boulder_v1.bcd3", "low_poly_wide_floor_v1.bcd3",
        {-0.85, 0.82, 0.0}, {0.32, -0.05, 0.0}, {0.0, 0.0, -0.55},
        {0.0, -0.175, 0.0}, {0.0, 0.0, 1.0}, 0.12, -1.0, 0.0,
        0.15, 0.45, 3.0, 6.0,
        {0.85, 0.55, 0.0}, 0.55, 0.35, 0.55,
        false, false, false, true, true, false, 1440,
        BALL_RIGID3D_IMPORTED_COMPOUND_MOTION_PLANE_XY, 2, 0, 0u,
        {1.0, 0.0, 0.0}, 0.012, true,
    },
    {
        "stl_offset_hammer_drop_v1", "Offset Hammer Drop: head-first off-COM torque",
        "low_poly_offset_hammer_v1.bcd3", "low_poly_wide_floor_v1.bcd3",
        {0.0, 0.0, 0.0}, {0.0, -0.04, 0.0}, {0.0, 0.0, 0.0},
        {0.0, -0.175, 0.0}, {0.0, 0.0, 1.0}, 2.35, 0.08, 0.0,
        0.12, 0.50, 3.0, 6.0,
        {0.0, 0.75, 0.0}, 1.15, 0.35, 0.55,
        true, false, true, true, true, false, 3600,
        BALL_RIGID3D_IMPORTED_COMPOUND_MOTION_PLANE_XY, 2, 1, 0u,
        {0.0, 0.0, 0.0}, 0.0, false,
    },
    {
        "stl_crescent_rocker_v1", "Crescent Rocker: damped faceted rocking settlement",
        "low_poly_crescent_rocker_v1.bcd3", "low_poly_wide_floor_v1.bcd3",
        {0.0, 0.0, 0.0}, {0.0, -0.03, 0.0}, {0.0, 0.0, 0.0},
        {0.0, -0.175, 0.0}, {0.0, 0.0, 1.0}, 0.55, 0.035, 0.0,
        0.08, 0.42, 1.5, 2.0,
        {0.0, 0.8, 0.0}, 0.45, 0.35, 0.55,
        false, false, true, true, true, false, 2400,
        BALL_RIGID3D_IMPORTED_COMPOUND_MOTION_PLANE_XY, 2, 0, 0u,
        {0.0, 0.0, 0.0}, 0.0, false,
    },
    {
        "stl_stair_tumble_v1", "Stair Tumble: Z-axis multi-step descent",
        "low_poly_faceted_boulder_v1.bcd3", "low_poly_stairs_v1.bcd3",
        {0.0, 0.0, 2.65}, {0.0, -0.03, -3.50}, {0.0, 0.0, 0.0},
        {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 0.08, 0.06, 2.4,
        0.08, 0.25, 0.4, 1.2,
        {0.0, 0.55, -3.70}, 0.45, 0.35, 0.45,
        false, true, true, true, true, false, 3600,
        BALL_RIGID3D_IMPORTED_COMPOUND_MOTION_PLANE_YZ, 0, 0, 0u,
        {0.0, 0.0, 0.0}, 0.0, false,
    },
    {
        "stl_key_slot_passage_v1", "Key-Slot Passage: zero-contact Z clearance",
        "low_poly_key_v1.bcd3", "low_poly_key_slot_v1.bcd3",
        {0.0, -0.02, 2.0}, {0.0, 0.0, -0.75}, {0.0, 0.0, 0.0},
        {0.0, 0.0, 0.0}, {0.0, 0.0, 1.0}, 0.0, -1.0, 0.0,
        0.15, 0.45, 3.0, 6.0,
        {0.0, -0.02, -2.0}, 0.45, 0.30, 0.45,
        false, false, true, false, false, true, 1440,
        BALL_RIGID3D_IMPORTED_COMPOUND_MOTION_PLANE_YZ, 0, 0, 0u,
        {0.0, 0.0, 0.0}, 0.0, false,
    },
};

const BallRigid3DImportedCompoundProfile*
ball_rigid3d_imported_compound_profile_find(const char* name) {
    if (name == NULL) return NULL;
    for (size_t index = 0u; index < sizeof(kProfiles) / sizeof(kProfiles[0]); ++index) {
        if (strcmp(name, kProfiles[index].name) == 0) return &kProfiles[index];
    }
    return NULL;
}

size_t ball_rigid3d_imported_compound_profile_count(void) {
    return sizeof(kProfiles) / sizeof(kProfiles[0]);
}

const BallRigid3DImportedCompoundProfile*
ball_rigid3d_imported_compound_profile_at(size_t index) {
    return index < ball_rigid3d_imported_compound_profile_count()
        ? &kProfiles[index] : NULL;
}
