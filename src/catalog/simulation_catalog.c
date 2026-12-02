#include "catalog/simulation_catalog.h"

#include <string.h>

static const SimulationParameterDescriptor kBalancedRoomParameters[] = {{"solver", "Solver", "Legacy fixed-step", 0}};
static const SimulationParameterDescriptor kRandomSceneParameters[] = {{"seed", "Seed", "generated at launch", 1}, {"time-scale", "Time scale", "1.00", 1}};
static const SimulationParameterDescriptor kThreeDParameters[] = {{"gravity", "Gravity", "enabled", 0}, {"bounds", "Bounds", "bounded box", 0}};
static const SimulationParameterDescriptor kObbParameters[] = {{"body-count", "Body count", "3", 0}};
static const SimulationParameterDescriptor kWedgeParameters[] = {{"shape", "Impact shape", "static wedge", 0}, {"response", "Response", "angular", 0}};
static const SimulationParameterDescriptor kDynamicPairParameters[] = {{"pair", "Dynamic pair", "box vs box", 0}, {"response", "Response", "angular", 0}};
static const SimulationParameterDescriptor kConvexPairParameters[] = {{"pair", "Convex pair", "wedge vs beveled", 0}, {"contact", "Contact", "persistent manifold", 0}};
static const SimulationParameterDescriptor kStlConvexParameters[] = {{"source", "Source", "low-poly STL", 0}, {"decomposition", "Collision hulls", "1 convex hull", 0}};
static const SimulationParameterDescriptor kStlUParameters[] = {{"source", "Source", "concave U STL", 0}, {"decomposition", "Collision hulls", "3 convex hulls", 0}};
static const SimulationParameterDescriptor kStlArchParameters[] = {{"source", "Source", "concave arch STL", 0}, {"decomposition", "Collision hulls", "3 convex hulls", 0}};
static const SimulationParameterDescriptor kStlMotionParameters[] = {{"source", "Source", "low-poly STL", 0}, {"focus", "Lab focus", "compound motion and settlement", 0}};
static const SimulationParameterDescriptor kStlPassageParameters[] = {{"source", "Source", "low-poly STL", 0}, {"focus", "Lab focus", "orientation clearance", 0}};
static const SimulationParameterDescriptor kScenarioVisualParameters[] = {
    {"representations", "Comparison", "reference / compiler", 0},
    {"milestones", "Trace milestones", "7 exact events", 0},
    {"acceptance", "Installed review", "operator gate pending", 0}};
static const SimulationParameterDescriptor kSeededCompoundGravityRoomParameters[] = {
    {"seed", "Seed", "random at launch / replayable", 1},
    {"shape-pool", "Installed shape pool", "C1-C4 compiler output", 0},
    {"body-count", "Dynamic bodies", "1", 0},
    {"room", "Static boundaries", "6 walls / gravity -6.0 m/s2", 0},
    {"settlement", "Sleep gate", "direct support + 240 quiet ticks", 0}};

static const SimulationPresetDescriptor kPresets[] = {
    {"curated.2d.balanced-room.v1", "Balanced Room", "Deterministic 2D collision room.", "Curated 2D",
     SIMULATION_DIMENSION_2D, SIMULATION_CAPABILITY_CURATED, SIMULATION_LAUNCH_TARGET_SCENARIO,
     "balanced-room", NULL, "rigid-collision.v1", kBalancedRoomParameters, 1},
    {"curated.2d.random-contact-world.v1", "Random Contact World", "Interactive 2D contact-world runtime.", "Curated 2D",
     SIMULATION_DIMENSION_2D, SIMULATION_CAPABILITY_CURATED | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RANDOM_SCENE, "default", NULL, "rigid-collision.v1", kRandomSceneParameters, 2},
    {"curated.3d.multi-sphere-gravity-box.z-up.v2", "Multi-Sphere Gravity Box", "Accepted native Z-up 3D runtime.", "Curated 3D",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_CURATED | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "multi_sphere_gravity_box_z_up_v2", NULL,
     "rigid-collision.v1", kThreeDParameters, 2},
    {"proof.3d.wedge-angular-impact.z-up.v2", "Wedge Angular Impact", "Native Z-up dynamic box impact against the validated static wedge.", "Collision Proof",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "box_static_wedge_bounded_z_up_v2", NULL,
     "rigid-collision.v1", kWedgeParameters, 2},
    {"proof.3d.dynamic-box-pair.z-up.v2", "Dynamic Box Pair", "Validated native Z-up dynamic pair with angular response.", "Collision Proof",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "box_box_dynamic_bounded_z_up_v2", NULL,
     "rigid-collision.v1", kDynamicPairParameters, 2},
    {"proof.3d.convex-manifold-pair.z-up.v2", "Convex Manifold Pair", "Native Z-up wedge and beveled-hull persistent-contact proof.", "Collision Proof",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "convex_pair_bounded_z_up_v2", NULL,
     "rigid-collision.v1", kConvexPairParameters, 2},
    {"diagnostic.3d.multi-box-oriented.z-up.v2", "Multi-Box Orientation Diagnostic", "Deterministic native Z-up oriented-box runtime proof.", "Diagnostic",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_DIAGNOSTIC | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "multi_box_oriented_bounded_z_up_v2", NULL,
     "rigid-collision.v1", kObbParameters, 1},
    {"lab.3d.stl-convex-drop.z-up.v2", "STL Lab: Convex Drop", "Native Z-up imported low-poly cube STL colliding with an imported floor.", "3D Collision Lab",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_CURATED | SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "stl_convex_drop_z_up_v2", NULL, "rigid-collision.v1", kStlConvexParameters, 2},
    {"lab.3d.stl-u-bracket-drop.z-up.v2", "STL Lab: Concave U-Bracket", "Native Z-up watertight concave STL decomposed into three convex collision children.", "3D Collision Lab",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_CURATED | SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "stl_u_bracket_drop_z_up_v2", NULL, "rigid-collision.v1", kStlUParameters, 2},
    {"lab.3d.stl-arch-passage.z-up.v2", "STL Lab: Concave Arch Passage", "A convex STL probe passes through the native Z-up preserved opening of a decomposed arch.", "3D Collision Lab",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_CURATED | SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "stl_arch_passage_z_up_v2", NULL, "rigid-collision.v1", kStlArchParameters, 2},
    {"lab.3d.stl-faceted-boulder-roll.z-up.v2", "STL Lab: Faceted Boulder Roll", "A native Z-up low-face convex boulder rolls to a marked supporting face and holds its sleeping pose.", "3D Collision Lab",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_CURATED | SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "stl_faceted_boulder_roll_z_up_v2", NULL, "rigid-collision.v1", kStlMotionParameters, 2},
    {"lab.3d.stl-offset-hammer-drop.z-up.v2", "STL Lab: Offset Hammer Drop", "A native Z-up two-child handle-and-heavy-head mallet lands head-first and proves off-center torque.", "3D Collision Lab",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_CURATED | SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "stl_offset_hammer_drop_z_up_v2", NULL, "rigid-collision.v1", kStlMotionParameters, 2},
    {"lab.3d.stl-crescent-rocker.z-up.v2", "STL Lab: Crescent Rocker", "A native Z-up nine-wedge annular crescent rocks through decreasing alternating swings before settling.", "3D Collision Lab",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_CURATED | SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "stl_crescent_rocker_z_up_v2", NULL, "rigid-collision.v1", kStlMotionParameters, 2},
    {"lab.3d.stl-stair-tumble.z-up.v2", "STL Lab: Stair Tumble", "A native Z-up faceted boulder descends seven separate stair children and settles on the runout.", "3D Collision Lab",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_CURATED | SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "stl_stair_tumble_z_up_v2", NULL, "rigid-collision.v1", kStlMotionParameters, 2},
    {"lab.3d.stl-key-slot-passage.z-up.v2", "STL Lab: Key-Slot Passage", "A native Z-up compound key makes a zero-contact passage through its recognizable matching slot.", "3D Collision Lab",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_CURATED | SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "stl_key_slot_passage_z_up_v2", NULL, "rigid-collision.v1", kStlPassageParameters, 2},
    {"lab.3d.stl-twin-wrench-collision.z-up.v2", "STL Lab: Twin Wrench Collision", "Two native Z-up production-decomposed open-end wrenches collide in 3D, prove impulse response and sustained separation, then hold a readable post-collision frame.", "3D Collision Lab",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_CURATED | SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "stl_twin_wrench_collision_z_up_v2", NULL, "rigid-collision.v1", kStlMotionParameters, 2},
    {"proof.3d.collision-scenario-s1-face-drop.z-up.v2", "Scenario S1: Broad-Face Drop", "Native Z-up exact recorded execution ticks for installed authored-reference and compiler-output C0 broad-face drops.", "Phase 39B Scenario Ladder",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "collision_scenario_s1_face_drop_z_up_v2", NULL,
     "rigid-collision.v1", kScenarioVisualParameters, 3},
    {"proof.3d.collision-scenario-s2-edge-drop.z-up.v2", "Scenario S2: Edge Drop", "Native Z-up exact recorded execution ticks for installed authored-reference and compiler-output C0 edge drops.", "Phase 39B Scenario Ladder",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "collision_scenario_s2_edge_drop_z_up_v2", NULL,
     "rigid-collision.v1", kScenarioVisualParameters, 3},
    {"proof.3d.collision-scenario-s2-corner-drop.z-up.v2", "Scenario S2: Corner Drop", "Native Z-up exact recorded execution ticks for installed authored-reference and compiler-output C0 corner drops.", "Phase 39B Scenario Ladder",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "collision_scenario_s2_corner_drop_z_up_v2", NULL,
     "rigid-collision.v1", kScenarioVisualParameters, 3},
    {"proof.3d.collision-scenario-s3-projectile.z-up.v2", "Scenario S3: Airborne Projectile", "A native Z-up dynamic box projectile strikes installed C1 authored-reference and compiler-output compounds with exact per-tick playback.", "Phase 39B Scenario Ladder",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "collision_scenario_s3_projectile_z_up_v2", NULL,
     "rigid-collision.v1", kScenarioVisualParameters, 3},
    {"proof.3d.collision-scenario-s4-seam-crossing.z-up.v2", "Scenario S4: Seam Crossing", "A native Z-up controlled slider crosses C1 semantic regions while contact and compiler-child provenance remain visible at exact ticks.", "Phase 39B Scenario Ladder",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "collision_scenario_s4_seam_crossing_z_up_v2", NULL,
     "rigid-collision.v1", kScenarioVisualParameters, 3},
    {"proof.3d.collision-scenario-s5-cavity-passage.z-up.v2", "Scenario S5: Centered Cavity Passage", "A native Z-up scripted probe passes through installed C2 authored-reference and compiler-output cavities; the filled-hull negative control remains headless evidence.", "Phase 39B Scenario Ladder",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "collision_scenario_s5_cavity_passage_z_up_v2", NULL,
     "rigid-collision.v1", kScenarioVisualParameters, 3},
    {"proof.3d.collision-scenario-s5-wall-hit.z-up.v2", "Scenario S5: Controlled Wall Hit", "A native Z-up scripted probe contacts the installed C2 wall in authored-reference and compiler-output views; the filled-hull negative control remains headless evidence.", "Phase 39B Scenario Ladder",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "collision_scenario_s5_wall_hit_z_up_v2", NULL,
     "rigid-collision.v1", kScenarioVisualParameters, 3},
    {"proof.3d.collision-scenario-s6-airborne-pair.z-up.v2", "Scenario S6: Airborne Compound Pair", "Two native Z-up dynamic installed C1 compounds collide in exact recorded authored-reference and compiler-output playback.", "Phase 39B Scenario Ladder",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "collision_scenario_s6_airborne_pair_z_up_v2", NULL,
     "rigid-collision.v1", kScenarioVisualParameters, 3},
    {"proof.3d.collision-scenario-s7-settle-sleep.z-up.v2", "Scenario S7: Floor Support and Sleep", "Two native Z-up dynamic installed C0 compounds settle onto direct floor support and hold their exact recorded sleep state.", "Phase 39B Scenario Ladder",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "collision_scenario_s7_settle_sleep_z_up_v2", NULL,
     "rigid-collision.v1", kScenarioVisualParameters, 3},
    {"proof.3d.complex-compound-c2-c4-response.z-up.v2", "Complex Compound Response: C2 vs C4", "A native Z-up dynamic installed C4 crescent strikes a dynamic installed C2 U-channel; exact paired playback shows recoil, deflection, rotation, persistent contact, and separation.", "Phase 40 Complex Compound Response",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "complex_compound_c2_c4_response_z_up_v2", NULL,
     "rigid-collision.v1", kScenarioVisualParameters, 3},
    {"lab.3d.seeded-compound-gravity-room.z-up.v2", "Seeded Compound Gravity Room", "The native Z-up seeded C1-C4 compound room with gravity, direct floor-support observation, and a sustained low-motion settlement gate.", "Generated 3D Validation",
     SIMULATION_DIMENSION_3D, SIMULATION_CAPABILITY_CURATED | SIMULATION_CAPABILITY_COLLISION_PROOF | SIMULATION_CAPABILITY_CONTACT_WORLD,
     SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW, "seeded_compound_gravity_room_z_up_v2", NULL,
     "rigid-collision.v1", kSeededCompoundGravityRoomParameters, 5},
};
static const SimulationMatrixDescriptor kMatrices[] = {
    {"matrix.3d.oriented-box.z-up.v2", "Oriented Box Contact Matrix", "Native Z-up bounded OBB diagnostic coverage.", "diagnostic.3d.multi-box-oriented.z-up.v2"},
};

typedef struct SimulationAlias { const char* alias; const char* id; } SimulationAlias;
static const SimulationAlias kAliases[] = {
    {"2d", "curated.2d.random-contact-world.v1"}, {"random-scene", "curated.2d.random-contact-world.v1"},
    {"3d", "curated.3d.multi-sphere-gravity-box.z-up.v2"}, {"rigid3d-multi-sphere", "curated.3d.multi-sphere-gravity-box.z-up.v2"},
    {"rigid3d-wedge-impact", "proof.3d.wedge-angular-impact.z-up.v2"}, {"rigid3d-dynamic-box-pair", "proof.3d.dynamic-box-pair.z-up.v2"},
    {"rigid3d-convex-manifold-pair", "proof.3d.convex-manifold-pair.z-up.v2"},
    {"rigid3d-multi-box-oriented", "diagnostic.3d.multi-box-oriented.z-up.v2"}, {"multi-box-oriented-3d", "diagnostic.3d.multi-box-oriented.z-up.v2"},
    {"stl-convex-3d", "lab.3d.stl-convex-drop.z-up.v2"}, {"stl-u-bracket-3d", "lab.3d.stl-u-bracket-drop.z-up.v2"},
    {"stl-arch-3d", "lab.3d.stl-arch-passage.z-up.v2"},
    {"stl-boulder-3d", "lab.3d.stl-faceted-boulder-roll.z-up.v2"},
    {"stl-hammer-3d", "lab.3d.stl-offset-hammer-drop.z-up.v2"},
    {"stl-rocker-3d", "lab.3d.stl-crescent-rocker.z-up.v2"},
    {"stl-stairs-3d", "lab.3d.stl-stair-tumble.z-up.v2"},
    {"stl-key-slot-3d", "lab.3d.stl-key-slot-passage.z-up.v2"},
    {"stl-twin-wrench-3d", "lab.3d.stl-twin-wrench-collision.z-up.v2"},
    {"scenario-s1-face-3d", "proof.3d.collision-scenario-s1-face-drop.z-up.v2"},
    {"scenario-s2-edge-3d", "proof.3d.collision-scenario-s2-edge-drop.z-up.v2"},
    {"scenario-s2-corner-3d", "proof.3d.collision-scenario-s2-corner-drop.z-up.v2"},
    {"scenario-s6-pair-3d", "proof.3d.collision-scenario-s6-airborne-pair.z-up.v2"},
    {"scenario-s7-settle-3d", "proof.3d.collision-scenario-s7-settle-sleep.z-up.v2"},
    {"complex-compound-response-3d", "proof.3d.complex-compound-c2-c4-response.z-up.v2"},
    {"seeded-compound-gravity-room-3d", "lab.3d.seeded-compound-gravity-room.z-up.v2"},
};

size_t simulation_catalog_count(void) { return sizeof(kPresets) / sizeof(kPresets[0]); }
const SimulationPresetDescriptor* simulation_catalog_at(size_t index) {
    return index < simulation_catalog_count() ? &kPresets[index] : NULL;
}
const SimulationPresetDescriptor* simulation_catalog_find(const char* id_or_alias) {
    size_t i;
    if (!id_or_alias || !id_or_alias[0]) return NULL;
    for (i = 0; i < simulation_catalog_count(); ++i) if (strcmp(kPresets[i].id, id_or_alias) == 0) return &kPresets[i];
    for (i = 0; i < sizeof(kAliases) / sizeof(kAliases[0]); ++i) if (strcmp(kAliases[i].alias, id_or_alias) == 0) return simulation_catalog_find(kAliases[i].id);
    return NULL;
}
size_t simulation_matrix_count(void) { return sizeof(kMatrices) / sizeof(kMatrices[0]); }
const SimulationMatrixDescriptor* simulation_matrix_at(size_t index) { return index < simulation_matrix_count() ? &kMatrices[index] : NULL; }
void simulation_catalog_print(FILE* stream) {
    size_t i;
    if (!stream) return;
    for (i = 0; i < simulation_catalog_count(); ++i)
        fprintf(stream, "%s|%s|%s|%s\n", kPresets[i].id, kPresets[i].category, kPresets[i].title, kPresets[i].launch_target);
}
