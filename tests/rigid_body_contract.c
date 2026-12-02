#include "physics/rigid2d/rigid_body_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures = 0;

static void require_true(bool condition, const char* label) {
    if (!condition) {
        fprintf(stderr, "rigid_body_contract failed: %s\n", label);
        ++failures;
    }
}

static bool near_double(double lhs, double rhs) {
    return fabs(lhs - rhs) <= 0.0000001;
}

static void require_double(double actual, double expected, const char* label) {
    if (!near_double(actual, expected)) {
        fprintf(stderr, "rigid_body_contract failed: %s expected %.8f got %.8f\n", label, expected, actual);
        ++failures;
    }
}

static void check_inertia_helpers(void) {
    require_double(ball_rigid_body_compute_circle_inertia(2.0, 0.5), 0.25, "circle inertia");
    require_double(ball_rigid_body_compute_box_inertia(3.0, 2.0, 1.0), 5.0, "box inertia");
    require_double(
        ball_rigid_body_compute_polygon_inertia(
            2.0,
            (const BallCollisionVec2[]){
                {0.0, -0.5},
                {1.0, -0.25},
                {0.75, 0.55},
                {-0.55, 0.35},
                {-0.8, -0.25},
            },
            5),
        0.5061511000394953,
        "polygon inertia");

    require_double(ball_rigid_body_compute_circle_inertia(0.0, 0.5), 0.0, "zero mass circle inertia rejects");
    require_double(ball_rigid_body_compute_circle_inertia(2.0, -1.0), 0.0, "negative radius circle inertia rejects");
    require_double(ball_rigid_body_compute_box_inertia(3.0, 2.0, INFINITY), 0.0, "infinite box inertia rejects");
    require_double(ball_rigid_body_compute_polygon_inertia(2.0, NULL, 5), 0.0, "null polygon inertia rejects");
}

static void check_dynamic_circle_body(void) {
    const BallCollisionShape2D shape = ball_collision_shape_circle(0.5);
    BallRigidBody2D body = {0};

    require_true(
        ball_rigid_body_init_dynamic(
            &body,
            7,
            shape,
            ball_collision_vec2(1.25, -2.5),
            ball_collision_vec2(3.0, 4.5),
            2.0,
            ball_rigid_body_material(0.6, 0.4)),
        "dynamic circle initializes");
    require_true(ball_rigid_body_validate(&body), "dynamic circle validates");
    require_double(body.mass_kg, 2.0, "dynamic mass");
    require_double(body.inverse_mass, 0.5, "dynamic inverse mass");
    require_double(body.inertia_kg_m2, 0.25, "dynamic inertia");
    require_double(body.inverse_inertia, 4.0, "dynamic inverse inertia");

    char summary[512];
    require_true(ball_rigid_body_write_summary(&body, summary, sizeof(summary)), "dynamic summary writes");
    require_true(
        strcmp(
            summary,
            "body id=7 type=dynamic shape=circle pos=(1.250,-2.500)m vel=(3.000,4.500)m/s angle=0.000rad angular_velocity=0.000rad/s mass=2.000kg inv_mass=0.500 inertia=0.250kg_m2 inv_inertia=4.000 restitution=0.600 friction=0.400 lock_rotation=0") == 0,
        "dynamic summary stable");

    require_true(ball_rigid_body_set_mass(&body, 4.0), "dynamic mass update");
    require_double(body.inverse_mass, 0.25, "updated inverse mass");
    require_double(body.inertia_kg_m2, 0.5, "updated inertia");
    require_double(body.inverse_inertia, 2.0, "updated inverse inertia");
}

static void check_static_box_body(void) {
    const BallCollisionShape2D shape = ball_collision_shape_box(2.0, 0.5);
    BallRigidBody2D body = {0};

    require_true(
        ball_rigid_body_init_static(
            &body,
            11,
            shape,
            ball_collision_vec2(-3.0, 6.0),
            1.5,
            ball_rigid_body_material_default()),
        "static box initializes");
    require_true(ball_rigid_body_validate(&body), "static box validates");
    require_true(body.is_static, "static flag set");
    require_true(body.lock_rotation, "static lock rotation set");
    require_double(body.mass_kg, 0.0, "static mass");
    require_double(body.inverse_mass, 0.0, "static inverse mass");
    require_double(body.inertia_kg_m2, 0.0, "static inertia");
    require_double(body.inverse_inertia, 0.0, "static inverse inertia");
    require_true(!ball_rigid_body_set_mass(&body, 3.0), "static mass update rejects");

    char summary[512];
    require_true(ball_rigid_body_write_summary(&body, summary, sizeof(summary)), "static summary writes");
    require_true(
        strcmp(
            summary,
            "body id=11 type=static shape=box pos=(-3.000,6.000)m vel=(0.000,0.000)m/s angle=1.500rad angular_velocity=0.000rad/s mass=0.000kg inv_mass=0.000 inertia=0.000kg_m2 inv_inertia=0.000 restitution=0.800 friction=0.500 lock_rotation=1") == 0,
        "static summary stable");
}

static void check_invalid_inputs(void) {
    BallRigidBody2D body = {0};
    const BallCollisionShape2D circle = ball_collision_shape_circle(0.5);
    const BallCollisionShape2D concave_polygon = ball_collision_shape_convex_polygon(
        (const BallCollisionVec2[]){
            {-1.0, -1.0},
            {1.0, -1.0},
            {0.0, 0.0},
            {1.0, 1.0},
            {-1.0, 1.0},
        },
        5);

    require_true(
        !ball_rigid_body_init_dynamic(
            &body,
            1,
            circle,
            ball_collision_vec2(0.0, 0.0),
            ball_collision_vec2(0.0, 0.0),
            -1.0,
            ball_rigid_body_material_default()),
        "negative mass rejects");
    require_true(
        !ball_rigid_body_init_dynamic(
            &body,
            2,
            circle,
            ball_collision_vec2(NAN, 0.0),
            ball_collision_vec2(0.0, 0.0),
            1.0,
            ball_rigid_body_material_default()),
        "nan position rejects");
    require_true(
        !ball_rigid_body_init_dynamic(
            &body,
            3,
            circle,
            ball_collision_vec2(0.0, 0.0),
            ball_collision_vec2(0.0, 0.0),
            1.0,
            ball_rigid_body_material(-0.1, 0.5)),
        "negative restitution rejects");
    require_true(
        !ball_rigid_body_init_dynamic(
            &body,
            4,
            concave_polygon,
            ball_collision_vec2(0.0, 0.0),
            ball_collision_vec2(0.0, 0.0),
            1.0,
            ball_rigid_body_material_default()),
        "invalid polygon rejects");
}

int main(void) {
    check_inertia_helpers();
    check_dynamic_circle_body();
    check_static_box_body();
    check_invalid_inputs();

    if (failures != 0) {
        return 1;
    }

    puts("rigid_body_contract: success");
    return 0;
}
