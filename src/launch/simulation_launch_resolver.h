#ifndef BALL_BOUNCE_SIM_SIMULATION_LAUNCH_RESOLVER_H
#define BALL_BOUNCE_SIM_SIMULATION_LAUNCH_RESOLVER_H

#include "catalog/simulation_catalog.h"
#include "scene/scene_library.h"

typedef enum SimulationLaunchIdentityKind {
    SIMULATION_LAUNCH_IDENTITY_PRESET = 0,
    SIMULATION_LAUNCH_IDENTITY_SCENE
} SimulationLaunchIdentityKind;

typedef struct SimulationLaunchPlan {
    SimulationLaunchIdentityKind identity_kind;
    const SimulationPresetDescriptor* preset;
    const BallSceneProject* scene;
} SimulationLaunchPlan;
int simulation_launch_resolve(const char* id_or_alias, SimulationLaunchPlan* out_plan);
int simulation_launch_resolve_with_library(const char* id_or_alias,
                                           const BallSceneLibrary* library,
                                           SimulationLaunchPlan* out_plan);

#endif
