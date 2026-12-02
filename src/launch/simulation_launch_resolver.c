#include "launch/simulation_launch_resolver.h"

int simulation_launch_resolve(const char* id_or_alias, SimulationLaunchPlan* out_plan) {
    const SimulationPresetDescriptor* preset;
    if (!out_plan) return 0;
    preset = simulation_catalog_find(id_or_alias);
    if (!preset) return 0;
    out_plan->identity_kind = SIMULATION_LAUNCH_IDENTITY_PRESET;
    out_plan->preset = preset;
    out_plan->scene = NULL;
    return 1;
}

int simulation_launch_resolve_with_library(const char* id_or_alias,
                                           const BallSceneLibrary* library,
                                           SimulationLaunchPlan* out_plan) {
    const BallSceneProject* scene;
    if (simulation_launch_resolve(id_or_alias, out_plan)) return 1;
    if (!library || !out_plan) return 0;
    scene = ball_scene_library_find(library, id_or_alias);
    if (!scene) return 0;
    out_plan->preset = simulation_catalog_find(scene->source_preset_id);
    if (!out_plan->preset) return 0;
    out_plan->identity_kind = SIMULATION_LAUNCH_IDENTITY_SCENE;
    out_plan->scene = scene;
    return 1;
}
