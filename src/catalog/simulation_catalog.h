#ifndef BALL_BOUNCE_SIM_SIMULATION_CATALOG_H
#define BALL_BOUNCE_SIM_SIMULATION_CATALOG_H

#include <stddef.h>
#include <stdio.h>

#include "schedule/simulation_schedule.h"

typedef enum SimulationDimension {
    SIMULATION_DIMENSION_2D = 2,
    SIMULATION_DIMENSION_3D = 3
} SimulationDimension;

typedef enum SimulationLaunchTargetKind {
    SIMULATION_LAUNCH_TARGET_SCENARIO = 0,
    SIMULATION_LAUNCH_TARGET_RANDOM_SCENE,
    SIMULATION_LAUNCH_TARGET_RIGID3D_VIEW
} SimulationLaunchTargetKind;

typedef struct SimulationParameterDescriptor {
    const char* id;
    const char* label;
    const char* value_summary;
    int editable;
} SimulationParameterDescriptor;

typedef struct SimulationMatrixDescriptor {
    const char* id;
    const char* title;
    const char* description;
    const char* preset_id;
} SimulationMatrixDescriptor;

typedef struct SimulationPresetDescriptor {
    const char* id;
    const char* title;
    const char* description;
    const char* category;
    SimulationDimension dimension;
    unsigned int capability_tags;
    SimulationLaunchTargetKind launch_target_kind;
    const char* launch_target;
    const char* future_scene_project_ref;
    const char* pass_schedule_id;
    const SimulationParameterDescriptor* parameters;
    size_t parameter_count;
} SimulationPresetDescriptor;

enum {
    SIMULATION_CAPABILITY_CURATED = 1u << 0,
    SIMULATION_CAPABILITY_COLLISION_PROOF = 1u << 1,
    SIMULATION_CAPABILITY_DIAGNOSTIC = 1u << 2,
    SIMULATION_CAPABILITY_CONTACT_WORLD = 1u << 3,
    SIMULATION_CAPABILITY_CCD = 1u << 4
};

size_t simulation_catalog_count(void);
const SimulationPresetDescriptor* simulation_catalog_at(size_t index);
const SimulationPresetDescriptor* simulation_catalog_find(const char* id_or_alias);
size_t simulation_matrix_count(void);
const SimulationMatrixDescriptor* simulation_matrix_at(size_t index);
void simulation_catalog_print(FILE* stream);

#endif
