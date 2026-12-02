#include "physics/rigid2d/rigid_world_2d.h"

#include <stdio.h>
#include <string.h>

#include "app/ball_bounce_sim_types.h"

static int failures = 0;

static void require_true(bool condition, const char* label) {
    if (!condition) {
        fprintf(stderr, "rigid_world_contract failed: %s\n", label);
        ++failures;
    }
}

static WorldState make_fixture_world(void) {
    WorldState world = {0};
    world.scenario_name = "rigid-world-fixture";
    world.restitution = 0.75;
    world.pair_tangent_damping = 0.90;
    world.room_width_m = 8.0;
    world.room_height_m = 6.0;
    world.ball_count = 2;

    world.balls[0].position_x_m = 1.0;
    world.balls[0].position_y_m = 2.0;
    world.balls[0].velocity_x_mps = 3.0;
    world.balls[0].velocity_y_mps = 4.0;
    world.balls[0].radius_m = 0.50;
    world.balls[0].mass_kg = 2.0;

    world.balls[1].position_x_m = -1.5;
    world.balls[1].position_y_m = 0.25;
    world.balls[1].velocity_x_mps = -2.0;
    world.balls[1].velocity_y_mps = 1.0;
    world.balls[1].radius_m = 0.25;
    world.balls[1].mass_kg = 1.5;

    return world;
}

static void check_init_clear_free(void) {
    BallRigidWorld2D world = {0};

    require_true(ball_rigid_world_init(&world, 2), "world init explicit capacity");
    require_true(world.body_capacity == 2, "explicit capacity set");
    require_true(world.body_count == 0, "initial count zero");
    require_true(ball_rigid_world_validate(&world), "empty world validates");

    ball_rigid_world_clear(&world);
    require_true(world.body_capacity == 2, "clear keeps capacity");
    require_true(world.body_count == 0, "clear resets count");

    ball_rigid_world_free(&world);
    require_true(world.body_capacity == 0, "free resets capacity");
    require_true(world.body_count == 0, "free resets count");

    require_true(!ball_rigid_world_init(&world, BALL_RIGID_WORLD_MAX_BODIES + 1), "oversized init rejects");
}

static void check_add_and_overflow(void) {
    BallRigidWorld2D world = {0};
    BallRigidBody2D body = {0};

    require_true(ball_rigid_world_init(&world, 1), "overflow world init");
    require_true(
        ball_rigid_body_init_dynamic(
            &body,
            4,
            ball_collision_shape_circle(0.5),
            ball_collision_vec2(1.0, 1.0),
            ball_collision_vec2(0.0, 0.0),
            2.0,
            ball_rigid_body_material_default()),
        "overflow body init");

    require_true(ball_rigid_world_add_body(&world, &body), "first body add succeeds");
    require_true(!ball_rigid_world_add_body(&world, &body), "capacity overflow rejects");
    require_true(world.body_count == 1, "overflow keeps count stable");
}

static void check_world_state_loader_and_summary(void) {
    BallRigidWorld2D world = {0};
    WorldState fixture = make_fixture_world();
    char summary[1400];

    require_true(ball_rigid_world_init(&world, 4), "loader world init");
    require_true(ball_rigid_world_load_from_world_state(&world, &fixture), "world state loads");
    require_true(world.body_count == 3, "loaded body count");
    require_true(ball_rigid_world_validate(&world), "loaded world validates");
    require_true(ball_rigid_world_write_summary(&world, summary, sizeof(summary)), "world summary writes");

    require_true(
        strcmp(
            summary,
            "rigid_world bodies=3 capacity=4\n"
            "body id=0 type=dynamic shape=circle pos=(1.000,2.000)m vel=(3.000,4.000)m/s angle=0.000rad angular_velocity=0.000rad/s mass=2.000kg inv_mass=0.500 inertia=0.250kg_m2 inv_inertia=4.000 restitution=0.750 friction=0.100 lock_rotation=0\n"
            "body id=1 type=dynamic shape=circle pos=(-1.500,0.250)m vel=(-2.000,1.000)m/s angle=0.000rad angular_velocity=0.000rad/s mass=1.500kg inv_mass=0.667 inertia=0.047kg_m2 inv_inertia=21.333 restitution=0.750 friction=0.100 lock_rotation=0\n"
            "body id=2 type=dynamic shape=box pos=(4.000,3.000)m vel=(0.000,0.000)m/s angle=0.000rad angular_velocity=0.000rad/s mass=0.800kg inv_mass=1.250 inertia=0.071kg_m2 inv_inertia=14.151 restitution=0.750 friction=0.100 lock_rotation=0") == 0,
        "world summary stable");
}

static void check_loader_rejects_over_capacity(void) {
    BallRigidWorld2D world = {0};
    WorldState fixture = make_fixture_world();

    require_true(ball_rigid_world_init(&world, 1), "small loader world init");
    require_true(!ball_rigid_world_load_from_world_state(&world, &fixture), "loader overflow rejects");
    require_true(world.body_count == 0, "failed loader keeps world empty");
}

int main(void) {
    check_init_clear_free();
    check_add_and_overflow();
    check_world_state_loader_and_summary();
    check_loader_rejects_over_capacity();

    if (failures != 0) {
        return 1;
    }

    puts("rigid_world_contract: success");
    return 0;
}
