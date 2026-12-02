#include "catalog/simulation_catalog.h"
#include "schedule/simulation_schedule.h"

#include <stdio.h>
#include <string.h>

static int expect(int condition, const char* message) {
    if (!condition) fprintf(stderr, "simulation_schedule_contract failed: %s\n", message);
    return condition;
}

int main(void) {
    size_t i;
    const SimulationPassScheduleDescriptor* active = simulation_pass_schedule_find("rigid-collision.v1");
    const SimulationPassScheduleDescriptor* preview = simulation_pass_schedule_find("rigid-fluid-feedback.preview.v1");
    if (!expect(simulation_pass_schedule_registry_validate(), "schedule registry has valid unique identities")) return 1;
    if (!expect(simulation_pass_schedule_count() == 2, "active and future preview schedules are distinct")) return 1;
    if (!expect(active && active->launchable && simulation_pass_schedule_validate(active),
                "active rigid schedule is valid and launchable")) return 1;
    if (!expect(active->pass_count == 3 && strcmp(active->passes[2].id, "air-drag-response") == 0,
                "active order ends at environmental response")) return 1;
    if (!expect(preview && !preview->launchable && simulation_pass_schedule_validate(preview),
                "future fluid schedule is valid but explicitly non-launchable")) return 1;
    if (!expect(preview->pass_count == 5 && preview->passes[3].availability == SIMULATION_PASS_PLANNED &&
                strcmp(preview->passes[4].depends_on_id, "fluid-solve") == 0,
                "preview orders planned fluid solve before rigid feedback")) return 1;
    for (i = 0; i < simulation_catalog_count(); ++i) {
        const SimulationPresetDescriptor* preset = simulation_catalog_at(i);
        if (!expect(preset && strcmp(preset->pass_schedule_id, active->id) == 0,
                    "curated presets bind only to the active schedule")) return 1;
    }
    puts("simulation_schedule_contract: ok");
    return 0;
}
