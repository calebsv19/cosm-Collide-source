#include "schedule/simulation_schedule.h"

#include <string.h>

static const SimulationPassDescriptor kRigidPasses[] = {
    {"collision-detect", "Collision detect", SIMULATION_PASS_COLLISION_DETECT,
     SIMULATION_PASS_ACTIVE, "rigid-body-state", "contact-candidates", NULL},
    {"collision-solve", "Collision solve", SIMULATION_PASS_COLLISION_SOLVE,
     SIMULATION_PASS_ACTIVE, "contact-candidates", "resolved-contacts", "collision-detect"},
    {"air-drag-response", "Air and drag response", SIMULATION_PASS_AIR_DRAG_RESPONSE,
     SIMULATION_PASS_ACTIVE, "resolved-contacts", "rigid-body-deltas", "collision-solve"},
};

static const SimulationPassDescriptor kFutureFluidPasses[] = {
    {"collision-detect", "Collision detect", SIMULATION_PASS_COLLISION_DETECT,
     SIMULATION_PASS_ACTIVE, "rigid-body-state", "contact-candidates", NULL},
    {"collision-solve", "Collision solve", SIMULATION_PASS_COLLISION_SOLVE,
     SIMULATION_PASS_ACTIVE, "contact-candidates", "resolved-contacts", "collision-detect"},
    {"air-drag-response", "Air and drag response", SIMULATION_PASS_AIR_DRAG_RESPONSE,
     SIMULATION_PASS_ACTIVE, "resolved-contacts", "rigid-body-deltas", "collision-solve"},
    {"fluid-solve", "Fluid solve", SIMULATION_PASS_FLUID_SOLVE,
     SIMULATION_PASS_PLANNED, "rigid-body-deltas", "fluid-response", "air-drag-response"},
    {"rigid-feedback", "Rigid-body feedback", SIMULATION_PASS_RIGID_FEEDBACK,
     SIMULATION_PASS_PLANNED, "fluid-response", "rigid-body-feedback", "fluid-solve"},
};

static const SimulationPassScheduleDescriptor kSchedules[] = {
    {"rigid-collision.v1", "Rigid collision", "Current collision and environmental response order.",
     kRigidPasses, sizeof(kRigidPasses) / sizeof(kRigidPasses[0]), "core_sim", 1},
    {"rigid-fluid-feedback.preview.v1", "Rigid and fluid feedback preview",
     "Future collision, fluid response, and rigid-body feedback composition boundary.",
     kFutureFluidPasses, sizeof(kFutureFluidPasses) / sizeof(kFutureFluidPasses[0]), "core_sim", 0},
};

size_t simulation_pass_schedule_count(void) { return sizeof(kSchedules) / sizeof(kSchedules[0]); }

const SimulationPassScheduleDescriptor* simulation_pass_schedule_at(size_t index) {
    return index < simulation_pass_schedule_count() ? &kSchedules[index] : NULL;
}

const SimulationPassScheduleDescriptor* simulation_pass_schedule_find(const char* id) {
    size_t i;
    if (!id || !id[0]) return NULL;
    for (i = 0; i < simulation_pass_schedule_count(); ++i)
        if (strcmp(kSchedules[i].id, id) == 0) return &kSchedules[i];
    return NULL;
}

int simulation_pass_schedule_validate(const SimulationPassScheduleDescriptor* schedule) {
    size_t i, j;
    if (!schedule || !schedule->id || !schedule->id[0] || !schedule->title || !schedule->title[0] ||
        !schedule->passes || schedule->pass_count == 0 || !schedule->execution_owner || !schedule->execution_owner[0]) return 0;
    for (i = 0; i < schedule->pass_count; ++i) {
        const SimulationPassDescriptor* pass = &schedule->passes[i];
        int dependency_found = pass->depends_on_id == NULL;
        if (!pass->id || !pass->id[0] || !pass->title || !pass->title[0] ||
            !pass->input_lane || !pass->output_lane) return 0;
        if (pass->stage < SIMULATION_PASS_COLLISION_DETECT || pass->stage > SIMULATION_PASS_RIGID_FEEDBACK ||
            (pass->availability != SIMULATION_PASS_ACTIVE && pass->availability != SIMULATION_PASS_PLANNED)) return 0;
        if (schedule->launchable && pass->availability != SIMULATION_PASS_ACTIVE) return 0;
        for (j = 0; j < i; ++j) {
            if (strcmp(schedule->passes[j].id, pass->id) == 0) return 0;
            if (pass->depends_on_id && strcmp(schedule->passes[j].id, pass->depends_on_id) == 0)
                dependency_found = 1;
        }
        if (!dependency_found) return 0;
    }
    return 1;
}

int simulation_pass_schedule_registry_validate(void) {
    size_t i, j;
    for (i = 0; i < simulation_pass_schedule_count(); ++i) {
        if (!simulation_pass_schedule_validate(&kSchedules[i])) return 0;
        for (j = 0; j < i; ++j)
            if (strcmp(kSchedules[i].id, kSchedules[j].id) == 0) return 0;
    }
    return 1;
}

const char* simulation_pass_stage_name(SimulationPassStage stage) {
    static const char* names[] = {"collision-detect", "collision-solve", "air-drag-response", "fluid-solve", "rigid-feedback"};
    return stage >= SIMULATION_PASS_COLLISION_DETECT && stage <= SIMULATION_PASS_RIGID_FEEDBACK ? names[stage] : "unknown";
}

const char* simulation_pass_availability_name(SimulationPassAvailability availability) {
    return availability == SIMULATION_PASS_ACTIVE ? "active" : "planned";
}

void simulation_pass_schedule_print_all(FILE* stream) {
    size_t i;
    if (!stream) return;
    for (i = 0; i < simulation_pass_schedule_count(); ++i)
        fprintf(stream, "%s|%s|%s|%zu\n", kSchedules[i].id,
                kSchedules[i].launchable ? "launchable" : "preview",
                kSchedules[i].execution_owner, kSchedules[i].pass_count);
}

int simulation_pass_schedule_print(FILE* stream, const char* id) {
    const SimulationPassScheduleDescriptor* schedule = simulation_pass_schedule_find(id);
    size_t i;
    if (!stream || !schedule) return 0;
    fprintf(stream, "schedule=%s\ntitle=%s\nstatus=%s\nexecution_owner=%s\n",
            schedule->id, schedule->title, schedule->launchable ? "launchable" : "preview",
            schedule->execution_owner);
    for (i = 0; i < schedule->pass_count; ++i) {
        const SimulationPassDescriptor* pass = &schedule->passes[i];
        fprintf(stream, "pass[%zu]=%s|%s|%s|%s->%s|depends_on=%s\n", i, pass->id,
                simulation_pass_stage_name(pass->stage),
                simulation_pass_availability_name(pass->availability), pass->input_lane,
                pass->output_lane, pass->depends_on_id ? pass->depends_on_id : "none");
    }
    return 1;
}
