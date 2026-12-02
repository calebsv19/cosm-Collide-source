// SPDX-License-Identifier: Apache-2.0

#include "sim/simulation_core.h"

#include "physics/collision2d/collision_contacts_2d.h"

#include <fisics/extensions.h>
#include <math.h>
#include <string.h>

static void ball_state_refresh_energy(BallState* ball);

static void ball_state_apply_fixture_wall_solver(BallState* ball,
                                                 double room_width_m,
                                                 double room_height_m,
                                                 double restitution,
                                                 double wall_tangent_damping) {
    (void)wall_tangent_damping;
    for (int wall_index = 0; wall_index < BALL_ROOM_WALL_COUNT; ++wall_index) {
        BallCollisionVec2 normal = ball_collision_vec2(0.0, 0.0);
        double penetration_depth_m = 0.0;

        switch (wall_index) {
            case BALL_ROOM_WALL_LEFT:
                if (ball->position_x_m >= ball->radius_m) {
                    continue;
                }
                penetration_depth_m = ball->radius_m - ball->position_x_m;
                normal = ball_collision_vec2(-1.0, 0.0);
                break;
            case BALL_ROOM_WALL_RIGHT:
                if (ball->position_x_m <= room_width_m - ball->radius_m) {
                    continue;
                }
                penetration_depth_m = ball->position_x_m + ball->radius_m - room_width_m;
                normal = ball_collision_vec2(1.0, 0.0);
                break;
            case BALL_ROOM_WALL_FLOOR:
                if (ball->position_y_m >= ball->radius_m) {
                    continue;
                }
                penetration_depth_m = ball->radius_m - ball->position_y_m;
                normal = ball_collision_vec2(0.0, -1.0);
                break;
            case BALL_ROOM_WALL_CEILING:
                if (ball->position_y_m <= room_height_m - ball->radius_m) {
                    continue;
                }
                penetration_depth_m = ball->position_y_m + ball->radius_m - room_height_m;
                normal = ball_collision_vec2(0.0, 1.0);
                break;
            default:
                continue;
        }

        if (ball->mass_kg > 0.0) {
            const double inverse_mass = 1.0 / ball->mass_kg;
            const double normal_speed =
                -(ball->velocity_x_mps * normal.x + ball->velocity_y_mps * normal.y);
            if (normal_speed < 0.0) {
                const double impulse_magnitude =
                    -((1.0 + restitution) * normal_speed) / inverse_mass;
                ball->velocity_x_mps =
                    ball->velocity_x_mps - (normal.x * impulse_magnitude * inverse_mass);
                ball->velocity_y_mps =
                    ball->velocity_y_mps - (normal.y * impulse_magnitude * inverse_mass);
            }
        }

        ball->position_x_m = ball->position_x_m - (normal.x * penetration_depth_m * 0.8);
        ball->position_y_m = ball->position_y_m - (normal.y * penetration_depth_m * 0.8);
    }

    ball_state_refresh_energy(ball);
}

static void ball_state_step_fixture_wall_solver(BallState* ball,
                                                double room_width_m,
                                                double room_height_m,
                                                double gravity_y_mps2,
                                                double linear_drag_per_second,
                                                double restitution,
                                                double wall_tangent_damping,
                                                double dt_seconds) {
    const double drag_acceleration_x = -(linear_drag_per_second * ball->velocity_x_mps);
    const double drag_acceleration_y = -(linear_drag_per_second * ball->velocity_y_mps);
    const double total_acceleration_y = gravity_y_mps2 + drag_acceleration_y;

    ball->velocity_x_mps = ball->velocity_x_mps + drag_acceleration_x * dt_seconds;
    ball->velocity_y_mps = ball->velocity_y_mps + total_acceleration_y * dt_seconds;
    ball->position_x_m = ball->position_x_m + ball->velocity_x_mps * dt_seconds;
    ball->position_y_m = ball->position_y_m + ball->velocity_y_mps * dt_seconds;

    ball_state_apply_fixture_wall_solver(
        ball,
        room_width_m,
        room_height_m,
        restitution,
        wall_tangent_damping);
}

static void ball_state_step(BallState* ball,
                            double room_width_m,
                            double room_height_m,
                            double gravity_y_mps2,
                            double linear_drag_per_second,
                            double restitution,
                            double wall_tangent_damping,
                            double dt_seconds) {
    double room_width FISICS_DIM(length) FISICS_UNIT(meter) = room_width_m;
    double room_height FISICS_DIM(length) FISICS_UNIT(meter) = room_height_m;
    double radius FISICS_DIM(length) FISICS_UNIT(meter) = ball->radius_m;
    double position_x FISICS_DIM(length) FISICS_UNIT(meter) = ball->position_x_m;
    double position_y FISICS_DIM(length) FISICS_UNIT(meter) = ball->position_y_m;
    double velocity_x FISICS_DIM(speed) FISICS_UNIT(meter_per_second) = ball->velocity_x_mps;
    double velocity_y FISICS_DIM(speed) FISICS_UNIT(meter_per_second) = ball->velocity_y_mps;
    double base_acceleration_x FISICS_DIM(acceleration) FISICS_UNIT(meter_per_second_squared) = 0.0;
    double gravity_acceleration_y FISICS_DIM(acceleration) FISICS_UNIT(meter_per_second_squared) = gravity_y_mps2;
    double drag_per_second FISICS_DIM(scalar/time) = linear_drag_per_second;
    double drag_acceleration_x FISICS_DIM(acceleration) = -(drag_per_second * velocity_x);
    double drag_acceleration_y FISICS_DIM(acceleration) = -(drag_per_second * velocity_y);
    double total_acceleration_x FISICS_DIM(acceleration) = base_acceleration_x + drag_acceleration_x;
    double total_acceleration_y FISICS_DIM(acceleration) = gravity_acceleration_y + drag_acceleration_y;
    double dt FISICS_DIM(time) FISICS_UNIT(second) = dt_seconds;
    double bounce = restitution;
    double tangent_damping = wall_tangent_damping;
    double mass FISICS_DIM(mass) FISICS_UNIT(kilogram) = ball->mass_kg;
    double kinetic_energy FISICS_DIM(energy) FISICS_UNIT(joule) = 0.0;
    double min_x FISICS_DIM(length) FISICS_UNIT(meter) = radius;
    double max_x FISICS_DIM(length) FISICS_UNIT(meter) = room_width - radius;
    double min_y FISICS_DIM(length) FISICS_UNIT(meter) = radius;
    double max_y FISICS_DIM(length) FISICS_UNIT(meter) = room_height - radius;

    velocity_x = velocity_x + total_acceleration_x * dt;
    velocity_y = velocity_y + total_acceleration_y * dt;
    position_x = position_x + velocity_x * dt;
    position_y = position_y + velocity_y * dt;

    if (position_x < min_x) {
        position_x = min_x;
        velocity_x = -velocity_x * bounce;
        velocity_y = velocity_y * tangent_damping;
    } else if (position_x > max_x) {
        position_x = max_x;
        velocity_x = -velocity_x * bounce;
        velocity_y = velocity_y * tangent_damping;
    }

    if (position_y < min_y) {
        position_y = min_y;
        velocity_y = -velocity_y * bounce;
        velocity_x = velocity_x * tangent_damping;
    } else if (position_y > max_y) {
        position_y = max_y;
        velocity_y = -velocity_y * bounce;
        velocity_x = velocity_x * tangent_damping;
    }

    kinetic_energy = 0.5 * mass * (velocity_x * velocity_x + velocity_y * velocity_y);

    ball->position_x_m = position_x;
    ball->position_y_m = position_y;
    ball->velocity_x_mps = velocity_x;
    ball->velocity_y_mps = velocity_y;
    ball->kinetic_energy_j = kinetic_energy;
}

static void ball_state_refresh_energy(BallState* ball) {
    double velocity_x FISICS_DIM(speed) FISICS_UNIT(meter_per_second) = ball->velocity_x_mps;
    double velocity_y FISICS_DIM(speed) FISICS_UNIT(meter_per_second) = ball->velocity_y_mps;
    double mass FISICS_DIM(mass) FISICS_UNIT(kilogram) = ball->mass_kg;
    double kinetic_energy FISICS_DIM(energy) FISICS_UNIT(joule) =
        0.5 * mass * (velocity_x * velocity_x + velocity_y * velocity_y);

    ball->kinetic_energy_j = kinetic_energy;
}

static void resolve_ball_pair_collision(BallState* a,
                                        BallState* b,
                                        double restitution,
                                        double pair_tangent_damping) {
    double position_ax FISICS_DIM(length) FISICS_UNIT(meter) = a->position_x_m;
    double position_ay FISICS_DIM(length) FISICS_UNIT(meter) = a->position_y_m;
    double position_bx FISICS_DIM(length) FISICS_UNIT(meter) = b->position_x_m;
    double position_by FISICS_DIM(length) FISICS_UNIT(meter) = b->position_y_m;
    double velocity_ax FISICS_DIM(speed) FISICS_UNIT(meter_per_second) = a->velocity_x_mps;
    double velocity_ay FISICS_DIM(speed) FISICS_UNIT(meter_per_second) = a->velocity_y_mps;
    double velocity_bx FISICS_DIM(speed) FISICS_UNIT(meter_per_second) = b->velocity_x_mps;
    double velocity_by FISICS_DIM(speed) FISICS_UNIT(meter_per_second) = b->velocity_y_mps;
    double radius_a FISICS_DIM(length) FISICS_UNIT(meter) = a->radius_m;
    double radius_b FISICS_DIM(length) FISICS_UNIT(meter) = b->radius_m;
    double mass_a FISICS_DIM(mass) FISICS_UNIT(kilogram) = a->mass_kg;
    double mass_b FISICS_DIM(mass) FISICS_UNIT(kilogram) = b->mass_kg;
    double restitution_factor = restitution;
    double tangent_damping = pair_tangent_damping;
    double delta_x FISICS_DIM(length) = position_bx - position_ax;
    double delta_y FISICS_DIM(length) = position_by - position_ay;
    double combined_radius FISICS_DIM(length) = radius_a + radius_b;
    double distance_sq = delta_x * delta_x + delta_y * delta_y;
    double combined_radius_sq = combined_radius * combined_radius;
    double zero_distance_sq FISICS_DIM(length*length) = 0.0;

    if (distance_sq >= combined_radius_sq || distance_sq <= zero_distance_sq) {
        return;
    }

    {
        double distance FISICS_DIM(length) = sqrt(distance_sq);
        double normal_x = delta_x / distance;
        double normal_y = delta_y / distance;
        double overlap FISICS_DIM(length) = combined_radius - distance;
        double total_mass FISICS_DIM(mass) = mass_a + mass_b;
        double move_a FISICS_DIM(length) = overlap * (mass_b / total_mass);
        double move_b FISICS_DIM(length) = overlap * (mass_a / total_mass);
        double tangent_x = -normal_y;
        double tangent_y = normal_x;
        double relative_velocity_x FISICS_DIM(speed) = velocity_bx - velocity_ax;
        double relative_velocity_y FISICS_DIM(speed) = velocity_by - velocity_ay;
        double normal_speed FISICS_DIM(speed) = relative_velocity_x * normal_x +
                                                relative_velocity_y * normal_y;
        double tangential_speed FISICS_DIM(speed) = relative_velocity_x * tangent_x +
                                                    relative_velocity_y * tangent_y;
        double zero_speed FISICS_DIM(speed) FISICS_UNIT(meter_per_second) = 0.0;

        position_ax = position_ax - normal_x * move_a;
        position_ay = position_ay - normal_y * move_a;
        position_bx = position_bx + normal_x * move_b;
        position_by = position_by + normal_y * move_b;

        if (normal_speed < zero_speed) {
            double inverse_mass_a FISICS_DIM(1/mass) = 1.0 / mass_a;
            double inverse_mass_b FISICS_DIM(1/mass) = 1.0 / mass_b;
            double impulse_magnitude FISICS_DIM(mass*speed) =
                -((1.0 + restitution_factor) * normal_speed) / (inverse_mass_a + inverse_mass_b);
            double impulse_x FISICS_DIM(mass*speed) = impulse_magnitude * normal_x;
            double impulse_y FISICS_DIM(mass*speed) = impulse_magnitude * normal_y;
            double tangent_impulse_magnitude FISICS_DIM(mass*speed) =
                -((1.0 - tangent_damping) * tangential_speed) / (inverse_mass_a + inverse_mass_b);
            double tangent_impulse_x FISICS_DIM(mass*speed) = tangent_impulse_magnitude * tangent_x;
            double tangent_impulse_y FISICS_DIM(mass*speed) = tangent_impulse_magnitude * tangent_y;

            velocity_ax = velocity_ax - impulse_x * inverse_mass_a;
            velocity_ay = velocity_ay - impulse_y * inverse_mass_a;
            velocity_bx = velocity_bx + impulse_x * inverse_mass_b;
            velocity_by = velocity_by + impulse_y * inverse_mass_b;
            velocity_ax = velocity_ax - tangent_impulse_x * inverse_mass_a;
            velocity_ay = velocity_ay - tangent_impulse_y * inverse_mass_a;
            velocity_bx = velocity_bx + tangent_impulse_x * inverse_mass_b;
            velocity_by = velocity_by + tangent_impulse_y * inverse_mass_b;
        }
    }

    a->position_x_m = position_ax;
    a->position_y_m = position_ay;
    a->velocity_x_mps = velocity_ax;
    a->velocity_y_mps = velocity_ay;
    b->position_x_m = position_bx;
    b->position_y_m = position_by;
    b->velocity_x_mps = velocity_bx;
    b->velocity_y_mps = velocity_by;

    ball_state_refresh_energy(a);
    ball_state_refresh_energy(b);
}

static void world_step(WorldState* world, double dt_seconds) {
    int i;
    int j;

    for (i = 0; i < world->ball_count; ++i) {
        if (world->wall_solver_mode == BALL_WALL_SOLVER_FIXTURE) {
            ball_state_step_fixture_wall_solver(
                &world->balls[i],
                world->room_width_m,
                world->room_height_m,
                world->gravity_y_mps2,
                world->linear_drag_per_second,
                world->restitution,
                world->wall_tangent_damping,
                dt_seconds);
        } else {
            ball_state_step(&world->balls[i],
                            world->room_width_m,
                            world->room_height_m,
                            world->gravity_y_mps2,
                            world->linear_drag_per_second,
                            world->restitution,
                            world->wall_tangent_damping,
                            dt_seconds);
        }
    }

    for (i = 0; i < world->ball_count; ++i) {
        for (j = i + 1; j < world->ball_count; ++j) {
            resolve_ball_pair_collision(&world->balls[i],
                                        &world->balls[j],
                                        world->restitution,
                                        world->pair_tangent_damping);
        }
    }

    world->simulation_time_s += dt_seconds;
}

void world_run_fixed_tick(WorldState* world) {
    const double fixed_dt_seconds = 1.0 / (double)FIXED_TICK_HZ;
    int substeps = world->solver_substeps > 0 ? world->solver_substeps : 1;
    double substep_dt_seconds = fixed_dt_seconds / (double)substeps;
    int substep_index;

    for (substep_index = 0; substep_index < substeps; ++substep_index) {
        world_step(world, substep_dt_seconds);
    }
}

void world_run_fixed_ticks(WorldState* world, int tick_count) {
    int tick_index;

    for (tick_index = 0; tick_index < tick_count; ++tick_index) {
        world_run_fixed_tick(world);
    }
}

const char* world_wall_solver_mode_name(int wall_solver_mode) {
    switch (wall_solver_mode) {
        case BALL_WALL_SOLVER_FIXTURE:
            return "fixture";
        case BALL_WALL_SOLVER_LEGACY:
        default:
            return "legacy";
    }
}

int world_parse_wall_solver_mode(const char* value, int* out_wall_solver_mode) {
    if (value == NULL || out_wall_solver_mode == NULL) {
        return 0;
    }
    if (strcmp(value, "legacy") == 0) {
        *out_wall_solver_mode = BALL_WALL_SOLVER_LEGACY;
        return 1;
    }
    if (strcmp(value, "fixture") == 0) {
        *out_wall_solver_mode = BALL_WALL_SOLVER_FIXTURE;
        return 1;
    }
    return 0;
}

void world_set_wall_solver_mode(WorldState* world, int wall_solver_mode) {
    if (world == NULL) {
        return;
    }
    world->wall_solver_mode = wall_solver_mode == BALL_WALL_SOLVER_FIXTURE
        ? BALL_WALL_SOLVER_FIXTURE
        : BALL_WALL_SOLVER_LEGACY;
}

double world_total_kinetic_energy(const WorldState* world) {
    double total_kinetic_energy_j = 0.0;
    int i;

    for (i = 0; i < world->ball_count; ++i) {
        total_kinetic_energy_j += world->balls[i].kinetic_energy_j;
    }

    return total_kinetic_energy_j;
}

void print_headless_summary(FILE* stream, const WorldState* world, int tick_count) {
    int i;

    fprintf(stream, "summary_mode=headless\n");
    fprintf(stream, "scenario=%s\n", world->scenario_name);
    fprintf(stream, "fixed_tick_hz=%d\n", FIXED_TICK_HZ);
    fprintf(stream, "ticks=%d\n", tick_count);
    if (world->wall_solver_mode == BALL_WALL_SOLVER_FIXTURE) {
        fprintf(stream, "wall_solver=%s\n", world_wall_solver_mode_name(world->wall_solver_mode));
    }
    fprintf(stream, "solver_substeps=%d\n", world->solver_substeps);
    fprintf(stream, "ball_count=%d\n", world->ball_count);
    fprintf(stream, "simulation_time_s=%.6f\n", world->simulation_time_s);
    fprintf(stream, "total_kinetic_energy_j=%.6f\n", world_total_kinetic_energy(world));

    for (i = 0; i < world->ball_count; ++i) {
        const BallState* ball = &world->balls[i];

        fprintf(stream,
                "ball[%d]=pos_m(%.6f,%.6f) vel_mps(%.6f,%.6f) energy_j=%.6f\n",
                i,
                ball->position_x_m,
                ball->position_y_m,
                ball->velocity_x_mps,
                ball->velocity_y_mps,
                ball->kinetic_energy_j);
    }
}
