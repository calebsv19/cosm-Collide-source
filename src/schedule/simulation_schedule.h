#ifndef BALL_BOUNCE_SIM_SIMULATION_SCHEDULE_H
#define BALL_BOUNCE_SIM_SIMULATION_SCHEDULE_H

#include <stddef.h>
#include <stdio.h>

typedef enum SimulationPassStage {
    SIMULATION_PASS_COLLISION_DETECT = 0,
    SIMULATION_PASS_COLLISION_SOLVE,
    SIMULATION_PASS_AIR_DRAG_RESPONSE,
    SIMULATION_PASS_FLUID_SOLVE,
    SIMULATION_PASS_RIGID_FEEDBACK
} SimulationPassStage;

typedef enum SimulationPassAvailability {
    SIMULATION_PASS_ACTIVE = 0,
    SIMULATION_PASS_PLANNED
} SimulationPassAvailability;

typedef struct SimulationPassDescriptor {
    const char* id;
    const char* title;
    SimulationPassStage stage;
    SimulationPassAvailability availability;
    const char* input_lane;
    const char* output_lane;
    const char* depends_on_id;
} SimulationPassDescriptor;

typedef struct SimulationPassScheduleDescriptor {
    const char* id;
    const char* title;
    const char* description;
    const SimulationPassDescriptor* passes;
    size_t pass_count;
    const char* execution_owner;
    int launchable;
} SimulationPassScheduleDescriptor;

size_t simulation_pass_schedule_count(void);
const SimulationPassScheduleDescriptor* simulation_pass_schedule_at(size_t index);
const SimulationPassScheduleDescriptor* simulation_pass_schedule_find(const char* id);
int simulation_pass_schedule_validate(const SimulationPassScheduleDescriptor* schedule);
int simulation_pass_schedule_registry_validate(void);
const char* simulation_pass_stage_name(SimulationPassStage stage);
const char* simulation_pass_availability_name(SimulationPassAvailability availability);
void simulation_pass_schedule_print_all(FILE* stream);
int simulation_pass_schedule_print(FILE* stream, const char* id);

#endif
