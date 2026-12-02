#include "catalog/simulation_catalog.h"
#include "launch/simulation_launch_resolver.h"
#include "scene/scene_library.h"

#include <stdio.h>
#include <string.h>
#include <unistd.h>

static int expect(int condition, const char* message) {
    if (!condition) fprintf(stderr, "scene_project_library_contract failed: %s\n", message);
    return condition;
}

static void cleanup_project(const char* root, const char* id) {
    char path[BALL_SCENE_PATH_CAP];
    snprintf(path, sizeof(path), "%s/%s/%s", root, id, BALL_SCENE_PROJECT_FILE);
    unlink(path);
    snprintf(path, sizeof(path), "%s/%s", root, id);
    rmdir(path);
}

int main(void) {
    char root[BALL_SCENE_PATH_CAP];
    char legacy_path[BALL_SCENE_PATH_CAP];
    BallSceneLibrary library;
    BallSceneLibrary reopened;
    BallSceneProject created;
    BallSceneProject legacy_read;
    SimulationLaunchPlan plan;
    const SimulationPresetDescriptor* preset2d = simulation_catalog_find("curated.2d.balanced-room.v1");
    const SimulationPresetDescriptor* preset3d = simulation_catalog_find("curated.3d.multi-sphere-gravity-box.z-up.v2");
    const char* id2d = "scene.contract.balanced-room.v1";
    const char* id3d = "scene.contract.multi-sphere.v1";
    snprintf(root, sizeof(root), "/tmp/ball_bounce_s4_contract_%ld", (long)getpid());

    if (!expect(preset2d && preset3d, "source presets exist")) return 1;
    if (!expect(ball_scene_library_init(&library, root), "library root initializes")) return 1;
    if (!expect(ball_scene_library_init(&reopened, root), "second library starts empty")) return 1;
    if (!expect(ball_scene_library_create(&library, preset2d, id2d, &created), "2D scene project is created")) return 1;
    if (!expect(!ball_scene_library_create(&reopened, preset3d, id2d, NULL),
                "stale reader cannot create over an occupied project root")) return 1;
    char moved[BALL_SCENE_PATH_CAP];
    snprintf(moved, sizeof(moved), "%s-moved", root);
    if (!expect(rename(root, moved) == 0 && !ball_scene_library_reload(&library) &&
                ball_scene_library_find(&library, id2d) && rename(moved, root) == 0,
                "unavailable library preserves accepted catalog")) return 1;
    if (!expect(strcmp(created.source_preset_id, preset2d->id) == 0 && created.dimension == SIMULATION_DIMENSION_2D,
                "created descriptor preserves preset identity and dimension")) return 1;
    if (!expect(strcmp(created.pass_schedule_id, "rigid-collision.v1") == 0,
                "created descriptor persists its stable pass schedule identity")) return 1;
    snprintf(legacy_path, sizeof(legacy_path), "%s/%s", created.project_root, BALL_SCENE_PROJECT_FILE);
    {
        FILE* legacy_file = fopen(legacy_path, "w");
        if (!expect(legacy_file != NULL, "legacy S4 fixture opens")) return 1;
        fprintf(legacy_file,
                "{\n  \"schema\": \"%s\",\n  \"id\": \"%s\",\n  \"title\": \"%s\",\n"
                "  \"source_preset_id\": \"%s\",\n  \"dimension\": %d,\n  \"favorite\": 0,\n"
                "  \"created_at\": %lld,\n  \"updated_at\": %lld,\n  \"last_opened_at\": 0,\n"
                "  \"portable_scene_ref\": \"\"\n}\n",
                BALL_SCENE_PROJECT_SCHEMA, created.id, created.title, created.source_preset_id,
                (int)created.dimension, created.created_at, created.updated_at);
        fclose(legacy_file);
    }
    if (!expect(ball_scene_project_read(created.project_root, &legacy_read) &&
                strcmp(legacy_read.pass_schedule_id, "rigid-collision.v1") == 0,
                "legacy S4 project derives the active schedule from its source preset")) return 1;
    if (!expect(ball_scene_library_create(&library, preset3d, id3d, NULL), "3D scene project is created")) return 1;
    if (!expect(!ball_scene_library_create(&library, preset3d, id3d, NULL),
                "stable scene identity cannot overwrite an existing project")) return 1;
    if (!expect(ball_scene_library_set_favorite(&library, id2d, 1), "favorite state writes")) return 1;
    if (!expect(ball_scene_library_mark_opened(&library, id3d), "recent-open state writes")) return 1;
    if (!expect(ball_scene_library_init(&reopened, root) && reopened.count == 2,
                "project roots reload into a durable library")) return 1;
    if (!expect(ball_scene_library_at(&reopened, 0)->favorite &&
                strcmp(ball_scene_library_at(&reopened, 0)->id, id2d) == 0,
                "favorites group ahead of recents")) return 1;
    if (!expect(strcmp(ball_scene_library_at(&reopened, 0)->pass_schedule_id, "rigid-collision.v1") == 0,
                "pass schedule identity survives project reload")) return 1;
    if (!expect(simulation_launch_resolve_with_library(id3d, &reopened, &plan) &&
                plan.identity_kind == SIMULATION_LAUNCH_IDENTITY_SCENE && plan.scene && plan.preset == preset3d,
                "stable scene identity resolves to its launch preset")) return 1;
    if (!expect(simulation_launch_resolve_with_library("3d", &reopened, &plan) &&
                plan.identity_kind == SIMULATION_LAUNCH_IDENTITY_PRESET,
                "existing preset aliases retain resolver parity")) return 1;
    if (!expect(simulation_launch_resolve_with_library("proof.3d.wedge-angular-impact.z-up.v2", &reopened, &plan) &&
                plan.identity_kind == SIMULATION_LAUNCH_IDENTITY_PRESET && plan.preset &&
                strcmp(plan.preset->launch_target, "box_static_wedge_bounded_z_up_v2") == 0,
                "curated collision proof resolves through the shared direct-open path")) return 1;
    if (!expect(simulation_launch_resolve_with_library("lab.3d.stl-u-bracket-drop.z-up.v2", &reopened, &plan) &&
                plan.identity_kind == SIMULATION_LAUNCH_IDENTITY_PRESET && plan.preset &&
                strcmp(plan.preset->launch_target, "stl_u_bracket_drop_z_up_v2") == 0,
                "STL collision lab resolves through the shared direct-open path")) return 1;
    const char* phase37_routes[] = {
        "lab.3d.stl-faceted-boulder-roll.z-up.v2",
        "lab.3d.stl-offset-hammer-drop.z-up.v2",
        "lab.3d.stl-crescent-rocker.z-up.v2",
        "lab.3d.stl-stair-tumble.z-up.v2",
        "lab.3d.stl-key-slot-passage.z-up.v2",
    };
    for (size_t i = 0; i < sizeof(phase37_routes) / sizeof(phase37_routes[0]); ++i)
        if (!expect(simulation_launch_resolve_with_library(phase37_routes[i], &reopened, &plan) &&
                    plan.identity_kind == SIMULATION_LAUNCH_IDENTITY_PRESET && plan.preset &&
                    plan.preset->dimension == SIMULATION_DIMENSION_3D,
                    "Phase 37 STL route resolves through the shared direct-open path")) return 1;
    if (!expect(simulation_launch_resolve_with_library(
                    "lab.3d.stl-twin-wrench-collision.z-up.v2", &reopened, &plan) &&
                plan.identity_kind == SIMULATION_LAUNCH_IDENTITY_PRESET && plan.preset &&
                strcmp(plan.preset->launch_target, "stl_twin_wrench_collision_z_up_v2") == 0,
                "Phase 38 twin-wrench route resolves through the shared direct-open path")) return 1;
    const char* phase39b_routes[][2] = {
        {"proof.3d.collision-scenario-s1-face-drop.z-up.v2", "collision_scenario_s1_face_drop_z_up_v2"},
        {"proof.3d.collision-scenario-s2-edge-drop.z-up.v2", "collision_scenario_s2_edge_drop_z_up_v2"},
        {"proof.3d.collision-scenario-s2-corner-drop.z-up.v2", "collision_scenario_s2_corner_drop_z_up_v2"},
        {"proof.3d.collision-scenario-s3-projectile.z-up.v2", "collision_scenario_s3_projectile_z_up_v2"},
        {"proof.3d.collision-scenario-s4-seam-crossing.z-up.v2", "collision_scenario_s4_seam_crossing_z_up_v2"},
        {"proof.3d.collision-scenario-s5-cavity-passage.z-up.v2", "collision_scenario_s5_cavity_passage_z_up_v2"},
        {"proof.3d.collision-scenario-s5-wall-hit.z-up.v2", "collision_scenario_s5_wall_hit_z_up_v2"},
        {"proof.3d.complex-compound-c2-c4-response.z-up.v2", "complex_compound_c2_c4_response_z_up_v2"},
    };
    for (size_t i = 0; i < sizeof(phase39b_routes) / sizeof(phase39b_routes[0]); ++i)
        if (!expect(simulation_launch_resolve_with_library(
                        phase39b_routes[i][0], &reopened, &plan) &&
                    plan.identity_kind == SIMULATION_LAUNCH_IDENTITY_PRESET &&
                    plan.preset && strcmp(plan.preset->launch_target,
                        phase39b_routes[i][1]) == 0,
                    "Phase 39B installed scenario route resolves through direct-open")) return 1;
    if (!expect(simulation_catalog_find(
                    "proof.3d.generated-compound-max-deflection.v1") == NULL &&
                simulation_catalog_find("lab.3d.seeded-compound-room.v1") == NULL,
                "legacy Y-up-only presets are absent from the active catalog")) return 1;
    if (!expect(simulation_launch_resolve_with_library(
                    "lab.3d.seeded-compound-gravity-room.z-up.v2",
                    &reopened, &plan) &&
                plan.identity_kind == SIMULATION_LAUNCH_IDENTITY_PRESET &&
                plan.preset && strcmp(plan.preset->launch_target,
                    "seeded_compound_gravity_room_z_up_v2") == 0,
                "native Z-up seeded compound gravity room resolves through direct-open")) return 1;

    cleanup_project(root, id2d);
    cleanup_project(root, id3d);
    rmdir(root);
    puts("scene_project_library_contract: ok");
    return 0;
}
