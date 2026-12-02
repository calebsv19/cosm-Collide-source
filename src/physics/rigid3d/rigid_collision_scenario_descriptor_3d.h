#ifndef BALL_RIGID_COLLISION_SCENARIO_DESCRIPTOR_3D_H
#define BALL_RIGID_COLLISION_SCENARIO_DESCRIPTOR_3D_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "physics/collision3d/collision_convex_penetration_3d.h"
#include "physics/collision3d/collision_representation_manifest_3d.h"

#define BALL_RIGID_COLLISION_SCENARIO_SCHEMA_3D \
    "ball_rigid_collision_scenario_v1"
#define BALL_RIGID_COLLISION_SCENARIO_SCHEMA_Z_UP_3D \
    "ball_rigid_collision_scenario_v2"
#define BALL_RIGID_COLLISION_SCENARIO_COORDINATE_Z_UP_3D \
    "right_handed_z_up_meters"

typedef enum BallRigidCollisionScenarioKind3D {
    BALL_RIGID_COLLISION_SCENARIO_3D_S0_FIXED_QUERY = 0,
    BALL_RIGID_COLLISION_SCENARIO_3D_S1_FACE_DROP,
    BALL_RIGID_COLLISION_SCENARIO_3D_S2_EDGE_CORNER_DROP,
    BALL_RIGID_COLLISION_SCENARIO_3D_S3_PROJECTILE_COMPOUND,
    BALL_RIGID_COLLISION_SCENARIO_3D_S4_CHILD_SEAM_SLIDE,
    BALL_RIGID_COLLISION_SCENARIO_3D_S5_CAVITY_PASSAGE,
    BALL_RIGID_COLLISION_SCENARIO_3D_S6_COMPOUND_PAIR_AIRBORNE,
    BALL_RIGID_COLLISION_SCENARIO_3D_S7_COMPOUND_PAIR_SETTLEMENT,
    BALL_RIGID_COLLISION_SCENARIO_3D_P40_C2_C4_RESPONSE
} BallRigidCollisionScenarioKind3D;

typedef enum BallRigidCollisionScenarioPlacement3D {
    BALL_RIGID_COLLISION_SCENARIO_PLACEMENT_3D_SEPARATED = 0,
    BALL_RIGID_COLLISION_SCENARIO_PLACEMENT_3D_TOUCHING,
    BALL_RIGID_COLLISION_SCENARIO_PLACEMENT_3D_SHALLOW_OVERLAP
} BallRigidCollisionScenarioPlacement3D;

typedef struct BallRigidCollisionScenarioDescriptor3D {
    const char* schema;
    char scenario_id[64];
    uint32_t scenario_version;
    BallRigidCollisionScenarioKind3D kind;
    BallCollisionRepresentationFixtureId3D fixture_id;
    BallCollisionRepresentationRole3D representation_role;
    unsigned required_representation_capabilities;
    BallRigidCollisionScenarioPlacement3D placement;
    int placement_axis;
    double surface_offset_relative;
    BallCollisionVec3 common_translation_m;
    BallConvexPenetrationKind3D expected_query_kind;
    double minimum_overlap_depth_relative;
    double maximum_overlap_depth_relative;
    const char* coordinate_system;
} BallRigidCollisionScenarioDescriptor3D;

bool ball_rigid_collision_scenario_descriptor_3d_validate(
    const BallRigidCollisionScenarioDescriptor3D* descriptor);
size_t ball_rigid_collision_scenario_s0_descriptor_count_3d(void);
bool ball_rigid_collision_scenario_s0_descriptor_3d(
    size_t index,
    BallCollisionRepresentationFixtureId3D fixture_id,
    BallCollisionRepresentationRole3D role,
    BallRigidCollisionScenarioDescriptor3D* output);

#endif
