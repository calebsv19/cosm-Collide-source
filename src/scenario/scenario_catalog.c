// SPDX-License-Identifier: Apache-2.0

#include "scenario/scenario_catalog.h"

#include <string.h>

static const ScenarioSeed kScenarioSeeds[] = {
    {
        .name = "balanced-room",
        .description = "Three balanced balls with mixed diagonals and central collisions.",
        .world =
            {
                .scenario_name = "balanced-room",
                .scenario_description = "Three balanced balls with mixed diagonals and central collisions.",
                .room_width_m = 12.0,
                .room_height_m = 8.0,
                .gravity_y_mps2 = -9.81,
                .linear_drag_per_second = 0.04,
                .restitution = 0.82,
                .wall_tangent_damping = 0.96,
                .pair_tangent_damping = 0.92,
                .simulation_time_s = 0.0,
                .solver_substeps = 1,
                .ball_count = 3,
                .balls =
                    {{
                        .position_x_m = 2.0,
                        .position_y_m = 6.5,
                        .velocity_x_mps = 1.4,
                        .velocity_y_mps = 1.2,
                        .radius_m = 0.18,
                        .mass_kg = 0.25,
                        .kinetic_energy_j = 0.0,
                        .color_r = 235,
                        .color_g = 198,
                        .color_b = 92,
                    },
                     {
                         .position_x_m = 5.5,
                         .position_y_m = 5.8,
                         .velocity_x_mps = -0.8,
                         .velocity_y_mps = 0.4,
                         .radius_m = 0.22,
                         .mass_kg = 0.35,
                         .kinetic_energy_j = 0.0,
                         .color_r = 107,
                         .color_g = 188,
                         .color_b = 245,
                     },
                     {
                         .position_x_m = 8.7,
                         .position_y_m = 7.1,
                         .velocity_x_mps = -1.1,
                         .velocity_y_mps = -0.2,
                         .radius_m = 0.16,
                         .mass_kg = 0.20,
                         .kinetic_energy_j = 0.0,
                         .color_r = 146,
                         .color_g = 232,
                         .color_b = 128,
                     }},
            },
    },
    {
        .name = "cross-traffic",
        .description = "Four balls crossing through the center with strong glancing contacts.",
        .world =
            {
                .scenario_name = "cross-traffic",
                .scenario_description = "Four balls crossing through the center with strong glancing contacts.",
                .room_width_m = 12.0,
                .room_height_m = 8.0,
                .gravity_y_mps2 = -9.81,
                .linear_drag_per_second = 0.03,
                .restitution = 0.84,
                .wall_tangent_damping = 0.95,
                .pair_tangent_damping = 0.89,
                .simulation_time_s = 0.0,
                .solver_substeps = 2,
                .ball_count = 4,
                .balls =
                    {{
                        .position_x_m = 2.0,
                        .position_y_m = 6.4,
                        .velocity_x_mps = 2.7,
                        .velocity_y_mps = -0.2,
                        .radius_m = 0.18,
                        .mass_kg = 0.22,
                        .kinetic_energy_j = 0.0,
                        .color_r = 245,
                        .color_g = 176,
                        .color_b = 82,
                    },
                     {
                         .position_x_m = 10.0,
                         .position_y_m = 6.2,
                         .velocity_x_mps = -2.5,
                         .velocity_y_mps = 0.1,
                         .radius_m = 0.20,
                         .mass_kg = 0.30,
                         .kinetic_energy_j = 0.0,
                         .color_r = 108,
                         .color_g = 194,
                         .color_b = 242,
                     },
                     {
                         .position_x_m = 4.1,
                         .position_y_m = 2.0,
                         .velocity_x_mps = 1.1,
                         .velocity_y_mps = 2.4,
                         .radius_m = 0.16,
                         .mass_kg = 0.18,
                         .kinetic_energy_j = 0.0,
                         .color_r = 156,
                         .color_g = 233,
                         .color_b = 128,
                     },
                     {
                         .position_x_m = 7.8,
                         .position_y_m = 2.4,
                         .velocity_x_mps = -1.0,
                         .velocity_y_mps = 2.0,
                         .radius_m = 0.22,
                         .mass_kg = 0.42,
                         .kinetic_energy_j = 0.0,
                         .color_r = 214,
                         .color_g = 129,
                         .color_b = 228,
                     }},
            },
    },
    {
        .name = "stacked-drop",
        .description = "A heavy lower stack with lighter top balls for repeated vertical impacts.",
        .world =
            {
                .scenario_name = "stacked-drop",
                .scenario_description = "A heavy lower stack with lighter top balls for repeated vertical impacts.",
                .room_width_m = 12.0,
                .room_height_m = 8.0,
                .gravity_y_mps2 = -9.81,
                .linear_drag_per_second = 0.08,
                .restitution = 0.80,
                .wall_tangent_damping = 0.97,
                .pair_tangent_damping = 0.90,
                .simulation_time_s = 0.0,
                .solver_substeps = 2,
                .ball_count = 4,
                .balls =
                    {{
                        .position_x_m = 5.8,
                        .position_y_m = 6.8,
                        .velocity_x_mps = 0.15,
                        .velocity_y_mps = 0.0,
                        .radius_m = 0.23,
                        .mass_kg = 0.45,
                        .kinetic_energy_j = 0.0,
                        .color_r = 235,
                        .color_g = 196,
                        .color_b = 96,
                    },
                     {
                         .position_x_m = 6.2,
                         .position_y_m = 5.6,
                         .velocity_x_mps = -0.10,
                         .velocity_y_mps = -0.2,
                         .radius_m = 0.20,
                         .mass_kg = 0.28,
                         .kinetic_energy_j = 0.0,
                         .color_r = 112,
                         .color_g = 186,
                         .color_b = 246,
                     },
                     {
                         .position_x_m = 5.9,
                         .position_y_m = 4.5,
                         .velocity_x_mps = 0.18,
                         .velocity_y_mps = 0.1,
                         .radius_m = 0.17,
                         .mass_kg = 0.18,
                         .kinetic_energy_j = 0.0,
                         .color_r = 146,
                         .color_g = 232,
                         .color_b = 128,
                     },
                     {
                         .position_x_m = 6.25,
                         .position_y_m = 3.45,
                         .velocity_x_mps = -0.08,
                         .velocity_y_mps = 0.0,
                         .radius_m = 0.15,
                         .mass_kg = 0.12,
                         .kinetic_energy_j = 0.0,
                         .color_r = 227,
                         .color_g = 143,
                         .color_b = 196,
                     }},
            },
    },
    {
        .name = "corner-ricochet",
        .description = "Corner launches that drive repeated wall and pair ricochets.",
        .world =
            {
                .scenario_name = "corner-ricochet",
                .scenario_description = "Corner launches that drive repeated wall and pair ricochets.",
                .room_width_m = 12.0,
                .room_height_m = 8.0,
                .gravity_y_mps2 = -9.81,
                .linear_drag_per_second = 0.02,
                .restitution = 0.86,
                .wall_tangent_damping = 0.94,
                .pair_tangent_damping = 0.88,
                .simulation_time_s = 0.0,
                .solver_substeps = 2,
                .ball_count = 4,
                .balls =
                    {{
                        .position_x_m = 1.4,
                        .position_y_m = 1.6,
                        .velocity_x_mps = 3.1,
                        .velocity_y_mps = 4.2,
                        .radius_m = 0.18,
                        .mass_kg = 0.24,
                        .kinetic_energy_j = 0.0,
                        .color_r = 244,
                        .color_g = 179,
                        .color_b = 82,
                    },
                     {
                         .position_x_m = 10.6,
                         .position_y_m = 1.4,
                         .velocity_x_mps = -2.8,
                         .velocity_y_mps = 4.1,
                         .radius_m = 0.19,
                         .mass_kg = 0.26,
                         .kinetic_energy_j = 0.0,
                         .color_r = 106,
                         .color_g = 190,
                         .color_b = 244,
                     },
                     {
                         .position_x_m = 2.0,
                         .position_y_m = 7.0,
                         .velocity_x_mps = 2.0,
                         .velocity_y_mps = -0.7,
                         .radius_m = 0.15,
                         .mass_kg = 0.16,
                         .kinetic_energy_j = 0.0,
                         .color_r = 148,
                         .color_g = 231,
                         .color_b = 132,
                     },
                     {
                         .position_x_m = 9.7,
                         .position_y_m = 7.1,
                         .velocity_x_mps = -1.6,
                         .velocity_y_mps = -0.5,
                         .radius_m = 0.21,
                         .mass_kg = 0.33,
                         .kinetic_energy_j = 0.0,
                         .color_r = 223,
                         .color_g = 132,
                         .color_b = 228,
                     }},
            },
    },
    {
        .name = "dense-cluster",
        .description = "A compact five-ball cluster that stresses repeated contact resolution.",
        .world =
            {
                .scenario_name = "dense-cluster",
                .scenario_description = "A compact five-ball cluster that stresses repeated contact resolution.",
                .room_width_m = 12.0,
                .room_height_m = 8.0,
                .gravity_y_mps2 = -9.81,
                .linear_drag_per_second = 0.09,
                .restitution = 0.78,
                .wall_tangent_damping = 0.95,
                .pair_tangent_damping = 0.87,
                .simulation_time_s = 0.0,
                .solver_substeps = 3,
                .ball_count = 5,
                .balls =
                    {{
                        .position_x_m = 5.2,
                        .position_y_m = 6.6,
                        .velocity_x_mps = 0.9,
                        .velocity_y_mps = -0.1,
                        .radius_m = 0.17,
                        .mass_kg = 0.18,
                        .kinetic_energy_j = 0.0,
                        .color_r = 241,
                        .color_g = 176,
                        .color_b = 89,
                    },
                     {
                         .position_x_m = 6.0,
                         .position_y_m = 6.0,
                         .velocity_x_mps = -0.7,
                         .velocity_y_mps = 0.2,
                         .radius_m = 0.19,
                         .mass_kg = 0.26,
                         .kinetic_energy_j = 0.0,
                         .color_r = 104,
                         .color_g = 192,
                         .color_b = 244,
                     },
                     {
                         .position_x_m = 6.8,
                         .position_y_m = 6.4,
                         .velocity_x_mps = -0.5,
                         .velocity_y_mps = -0.3,
                         .radius_m = 0.16,
                         .mass_kg = 0.16,
                         .kinetic_energy_j = 0.0,
                         .color_r = 148,
                         .color_g = 233,
                         .color_b = 128,
                     },
                     {
                         .position_x_m = 5.7,
                         .position_y_m = 5.1,
                         .velocity_x_mps = 0.5,
                         .velocity_y_mps = 0.0,
                         .radius_m = 0.22,
                         .mass_kg = 0.36,
                         .kinetic_energy_j = 0.0,
                         .color_r = 224,
                         .color_g = 138,
                         .color_b = 228,
                     },
                     {
                         .position_x_m = 6.45,
                         .position_y_m = 4.5,
                         .velocity_x_mps = -0.3,
                         .velocity_y_mps = 0.15,
                         .radius_m = 0.15,
                         .mass_kg = 0.13,
                         .kinetic_energy_j = 0.0,
                         .color_r = 244,
                         .color_g = 112,
                         .color_b = 112,
                     }},
            },
    },
    {
        .name = "impact-gauntlet",
        .description = "High-speed impacts with extra substeps to stress fast collision resolution.",
        .world =
            {
                .scenario_name = "impact-gauntlet",
                .scenario_description = "High-speed impacts with extra substeps to stress fast collision resolution.",
                .room_width_m = 12.0,
                .room_height_m = 8.0,
                .gravity_y_mps2 = -9.81,
                .linear_drag_per_second = 0.015,
                .restitution = 0.88,
                .wall_tangent_damping = 0.96,
                .pair_tangent_damping = 0.90,
                .simulation_time_s = 0.0,
                .solver_substeps = 4,
                .ball_count = 5,
                .balls =
                    {{
                        .position_x_m = 1.8,
                        .position_y_m = 6.9,
                        .velocity_x_mps = 5.8,
                        .velocity_y_mps = -0.4,
                        .radius_m = 0.18,
                        .mass_kg = 0.20,
                        .kinetic_energy_j = 0.0,
                        .color_r = 244,
                        .color_g = 180,
                        .color_b = 82,
                    },
                     {
                         .position_x_m = 10.4,
                         .position_y_m = 6.7,
                         .velocity_x_mps = -5.4,
                         .velocity_y_mps = -0.2,
                         .radius_m = 0.20,
                         .mass_kg = 0.28,
                         .kinetic_energy_j = 0.0,
                         .color_r = 110,
                         .color_g = 192,
                         .color_b = 243,
                     },
                     {
                         .position_x_m = 5.9,
                         .position_y_m = 7.2,
                         .velocity_x_mps = 0.2,
                         .velocity_y_mps = -1.8,
                         .radius_m = 0.16,
                         .mass_kg = 0.15,
                         .kinetic_energy_j = 0.0,
                         .color_r = 148,
                         .color_g = 232,
                         .color_b = 128,
                     },
                     {
                         .position_x_m = 3.2,
                         .position_y_m = 2.3,
                         .velocity_x_mps = 3.2,
                         .velocity_y_mps = 4.1,
                         .radius_m = 0.19,
                         .mass_kg = 0.24,
                         .kinetic_energy_j = 0.0,
                         .color_r = 223,
                         .color_g = 138,
                         .color_b = 228,
                     },
                     {
                         .position_x_m = 8.9,
                         .position_y_m = 2.1,
                         .velocity_x_mps = -3.0,
                         .velocity_y_mps = 4.3,
                         .radius_m = 0.17,
                         .mass_kg = 0.17,
                         .kinetic_energy_j = 0.0,
                         .color_r = 243,
                         .color_g = 112,
                         .color_b = 112,
                     }},
            },
    },
};

int scenario_seed_count(void) {
    return (int)(sizeof(kScenarioSeeds) / sizeof(kScenarioSeeds[0]));
}

const ScenarioSeed* scenario_seed_at(int index) {
    if (index < 0 || index >= scenario_seed_count()) {
        return NULL;
    }

    return &kScenarioSeeds[index];
}

void print_scenario_list(FILE* stream) {
    int i;

    fprintf(stream, "Available scenarios:\n");
    for (i = 0; i < scenario_seed_count(); ++i) {
        fprintf(stream, "  %s: %s\n", kScenarioSeeds[i].name, kScenarioSeeds[i].description);
    }
}

void print_scenario_details(FILE* stream, int index) {
    const ScenarioSeed* scenario = scenario_seed_at(index);
    int i;

    if (!scenario) {
        fprintf(stream, "Scenario lookup failed for index %d\n", index);
        return;
    }

    fprintf(stream, "Scenario: %s\n", scenario->name);
    fprintf(stream, "Description: %s\n", scenario->description);
    fprintf(stream, "Room (m): %.2f x %.2f\n", scenario->world.room_width_m, scenario->world.room_height_m);
    fprintf(stream, "Gravity (m/s^2): %.2f\n", scenario->world.gravity_y_mps2);
    fprintf(stream, "Linear drag (1/s): %.3f\n", scenario->world.linear_drag_per_second);
    fprintf(stream, "Restitution: %.2f\n", scenario->world.restitution);
    fprintf(stream, "Wall tangent damping: %.2f\n", scenario->world.wall_tangent_damping);
    fprintf(stream, "Pair tangent damping: %.2f\n", scenario->world.pair_tangent_damping);
    fprintf(stream, "Solver substeps: %d\n", scenario->world.solver_substeps);
    fprintf(stream, "Balls: %d\n", scenario->world.ball_count);

    for (i = 0; i < scenario->world.ball_count; ++i) {
        const BallState* ball = &scenario->world.balls[i];
        fprintf(stream,
                "  ball[%d]: pos=(%.2f, %.2f)m vel=(%.2f, %.2f)m/s radius=%.2fm mass=%.2fkg\n",
                i,
                ball->position_x_m,
                ball->position_y_m,
                ball->velocity_x_mps,
                ball->velocity_y_mps,
                ball->radius_m,
                ball->mass_kg);
    }
}

int scenario_index_from_name(const char* name) {
    int i;

    for (i = 0; i < scenario_seed_count(); ++i) {
        if (strcmp(kScenarioSeeds[i].name, name) == 0) {
            return i;
        }
    }

    return -1;
}

void print_usage(FILE* stream, const char* program_name) {
    fprintf(stream,
            "Usage: %s [--wall-solver=legacy|fixture] [--rigid-runtime=off|box] [scenario-name | --scenario=name | --list-scenarios | --describe-scenario=name | --validate-scenarios | --headless-summary=name | --rigid-state-summary=name | --rigid-runtime-summary=name | --rigid-random-scene-summary=seed-or-profile | --rigid-random-scene-step-summary=seed-or-profile | --rigid-random-scene-contact-audit=seed-or-profile --output-dir=dir | --rigid-random-scene-temporal-scan=profile | --rigid-random-scene [--rigid-random-seed=u64] [--rigid-random-profile=name] [--rigid-random-report-dir=dir] [--rigid-random-time-scale=0.0..1.0] | --rigid-box-runtime-summary=name | --rigid-box-angular-summary=name | --rigid-box-friction-summary=name | --contact-debug-summary=name | --headless-run=name --output-dir=dir | --worker-job=request.json --output-dir=dir]\n",
            program_name);
    print_scenario_list(stream);
}

void world_reset(WorldState* world, int scenario_index) {
    *world = kScenarioSeeds[scenario_index].world;
}

int validate_scenarios(FILE* stream) {
    int i;
    int j;
    int failure_count = 0;

    for (i = 0; i < scenario_seed_count(); ++i) {
        const ScenarioSeed* scenario = &kScenarioSeeds[i];
        const WorldState* world = &scenario->world;

        if (!scenario->name || scenario->name[0] == '\0') {
            fprintf(stream, "Scenario %d is missing a name\n", i);
            failure_count++;
        }
        if (!scenario->description || scenario->description[0] == '\0') {
            fprintf(stream, "Scenario %s is missing a description\n", scenario->name ? scenario->name : "<unnamed>");
            failure_count++;
        }
        if (world->room_width_m <= 0.0 || world->room_height_m <= 0.0) {
            fprintf(stream, "Scenario %s has non-positive room dimensions\n", scenario->name);
            failure_count++;
        }
        if (world->solver_substeps <= 0) {
            fprintf(stream, "Scenario %s has invalid solver_substeps=%d\n", scenario->name, world->solver_substeps);
            failure_count++;
        }
        if (world->ball_count <= 0 || world->ball_count > MAX_BALLS) {
            fprintf(stream, "Scenario %s has invalid ball_count=%d\n", scenario->name, world->ball_count);
            failure_count++;
            continue;
        }

        for (j = 0; j < world->ball_count; ++j) {
            const BallState* ball = &world->balls[j];

            if (ball->radius_m <= 0.0) {
                fprintf(stream, "Scenario %s ball[%d] has non-positive radius\n", scenario->name, j);
                failure_count++;
            }
            if (ball->mass_kg <= 0.0) {
                fprintf(stream, "Scenario %s ball[%d] has non-positive mass\n", scenario->name, j);
                failure_count++;
            }
            if (ball->position_x_m - ball->radius_m < 0.0 ||
                ball->position_x_m + ball->radius_m > world->room_width_m ||
                ball->position_y_m - ball->radius_m < 0.0 ||
                ball->position_y_m + ball->radius_m > world->room_height_m) {
                fprintf(stream, "Scenario %s ball[%d] starts out of bounds\n", scenario->name, j);
                failure_count++;
            }
        }
    }

    if (failure_count == 0) {
        fprintf(stream, "Scenario validation passed for %d scenarios.\n", scenario_seed_count());
        return 0;
    }

    fprintf(stream, "Scenario validation failed with %d issue(s).\n", failure_count);
    return 1;
}
