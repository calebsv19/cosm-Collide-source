#include "physics/collision2d/collision_manifold_2d.h"
#include "physics/rigid2d/rigid_solver_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures = 0;

static void require_true(bool condition, const char* label) {
    if (!condition) {
        fprintf(stderr, "rigid_solver_contract failed: %s\n", label);
        ++failures;
    }
}

static bool near_double(double lhs, double rhs) {
    return fabs(lhs - rhs) <= 0.0000001;
}

static void require_double(double actual, double expected, const char* label) {
    if (!near_double(actual, expected)) {
        fprintf(stderr, "rigid_solver_contract failed: %s expected %.8f got %.8f\n", label, expected, actual);
        ++failures;
    }
}

static void require_summary(const BallRigidSolverResult2D* result, int body_a_id, int body_b_id, const char* expected, const char* label) {
    char summary[512];
    if (!ball_rigid_solver_result_write_summary(result, body_a_id, body_b_id, summary, sizeof(summary))) {
        fprintf(stderr, "rigid_solver_contract failed: %s summary write\n", label);
        ++failures;
        return;
    }

    if (strcmp(summary, expected) != 0) {
        fprintf(stderr, "rigid_solver_contract failed: %s\nexpected: %s\nactual:   %s\n", label, expected, summary);
        ++failures;
    }
}

static BallContactManifold2D make_contact(
    int body_a_id,
    int body_b_id,
    BallCollisionShapeKind2D shape_a,
    BallCollisionShapeKind2D shape_b,
    BallCollisionVec2 normal,
    double depth_m,
    BallCollisionVec2 point_m) {
    BallContactManifold2D manifold = ball_contact_manifold_zero();
    require_true(
        ball_contact_manifold_init(
            &manifold,
            body_a_id,
            body_b_id,
            shape_a,
            shape_b,
            normal,
            depth_m,
            &point_m,
            1),
        "contact initializes");
    return manifold;
}

static BallRigidSolverConfig2D make_config(double restitution) {
    BallRigidSolverConfig2D config = ball_rigid_solver_config_default();
    config.restitution = restitution;
    config.positional_correction_percent = 0.8;
    config.positional_slop_m = 0.0;
    config.enable_friction = false;
    config.friction_coefficient = 0.0;
    return config;
}

static void check_dynamic_static_bounce(void) {
    BallRigidBody2D circle = {0};
    BallRigidBody2D floor = {0};
    BallRigidSolverResult2D result = {0};

    require_true(
        ball_rigid_body_init_dynamic(
            &circle,
            1,
            ball_collision_shape_circle(0.5),
            ball_collision_vec2(0.0, 0.0),
            ball_collision_vec2(0.0, -2.0),
            2.0,
            ball_rigid_body_material_default()),
        "dynamic circle initializes");
    require_true(
        ball_rigid_body_init_static(
            &floor,
            2,
            ball_collision_shape_box(4.0, 0.1),
            ball_collision_vec2(0.0, -0.5),
            0.0,
            ball_rigid_body_material_default()),
        "static floor initializes");

    const BallContactManifold2D contact = make_contact(
        1,
        2,
        BALL_COLLISION_SHAPE_CIRCLE,
        BALL_COLLISION_SHAPE_BOX,
        ball_collision_vec2(0.0, -1.0),
        0.25,
        ball_collision_vec2(0.0, -0.5));

    require_true(
        ball_rigid_solver_apply_contact(&circle, &floor, &contact, make_config(0.5), &result),
        "dynamic static solve");
    require_double(circle.velocity_mps.y, 1.0, "dynamic static bounce velocity");
    require_double(circle.position_m.y, 0.2, "dynamic static correction");
    require_double(floor.position_m.y, -0.5, "static floor position unchanged");
    require_summary(
        &result,
        1,
        2,
        "solve body_a=1 body_b=2 normal_speed=-2.000m/s impulse=6.000kg_mps correction_depth=0.250m correction_a=(-0.000,0.200)m correction_b=(0.000,-0.000)m applied_impulse=1 applied_position=1 applied_friction=0",
        "dynamic static result");
}

static void check_dynamic_dynamic_bounce(void) {
    BallRigidBody2D body_a = {0};
    BallRigidBody2D body_b = {0};
    BallRigidSolverResult2D result = {0};

    require_true(
        ball_rigid_body_init_dynamic(
            &body_a,
            3,
            ball_collision_shape_circle(0.5),
            ball_collision_vec2(0.0, 0.0),
            ball_collision_vec2(1.0, 0.0),
            1.0,
            ball_rigid_body_material_default()),
        "body a initializes");
    require_true(
        ball_rigid_body_init_dynamic(
            &body_b,
            4,
            ball_collision_shape_circle(0.5),
            ball_collision_vec2(1.5, 0.0),
            ball_collision_vec2(-1.0, 0.0),
            1.0,
            ball_rigid_body_material_default()),
        "body b initializes");

    const BallContactManifold2D contact = make_contact(
        3,
        4,
        BALL_COLLISION_SHAPE_CIRCLE,
        BALL_COLLISION_SHAPE_CIRCLE,
        ball_collision_vec2(1.0, 0.0),
        0.5,
        ball_collision_vec2(0.75, 0.0));

    require_true(
        ball_rigid_solver_apply_contact(&body_a, &body_b, &contact, make_config(1.0), &result),
        "dynamic dynamic solve");
    require_double(body_a.velocity_mps.x, -1.0, "body a reflected velocity");
    require_double(body_b.velocity_mps.x, 1.0, "body b reflected velocity");
    require_double(body_a.position_m.x, -0.2, "body a correction");
    require_double(body_b.position_m.x, 1.7, "body b correction");
    require_summary(
        &result,
        3,
        4,
        "solve body_a=3 body_b=4 normal_speed=-2.000m/s impulse=2.000kg_mps correction_depth=0.500m correction_a=(-0.200,-0.000)m correction_b=(0.200,0.000)m applied_impulse=1 applied_position=1 applied_friction=0",
        "dynamic dynamic result");
}

static void check_separating_overlap_position_only(void) {
    BallRigidBody2D body_a = {0};
    BallRigidBody2D body_b = {0};
    BallRigidSolverResult2D result = {0};

    require_true(
        ball_rigid_body_init_dynamic(
            &body_a,
            5,
            ball_collision_shape_circle(0.5),
            ball_collision_vec2(0.0, 0.0),
            ball_collision_vec2(-1.0, 0.0),
            1.0,
            ball_rigid_body_material_default()),
        "separating body a initializes");
    require_true(
        ball_rigid_body_init_dynamic(
            &body_b,
            6,
            ball_collision_shape_circle(0.5),
            ball_collision_vec2(0.8, 0.0),
            ball_collision_vec2(1.0, 0.0),
            1.0,
            ball_rigid_body_material_default()),
        "separating body b initializes");

    const BallContactManifold2D contact = make_contact(
        5,
        6,
        BALL_COLLISION_SHAPE_CIRCLE,
        BALL_COLLISION_SHAPE_CIRCLE,
        ball_collision_vec2(1.0, 0.0),
        0.2,
        ball_collision_vec2(0.4, 0.0));

    require_true(
        ball_rigid_solver_apply_contact(&body_a, &body_b, &contact, make_config(0.8), &result),
        "separating overlap solve");
    require_double(body_a.velocity_mps.x, -1.0, "separating body a velocity unchanged");
    require_double(body_b.velocity_mps.x, 1.0, "separating body b velocity unchanged");
    require_double(body_a.position_m.x, -0.08, "separating body a correction");
    require_double(body_b.position_m.x, 0.88, "separating body b correction");
    require_true(!result.impulse_applied, "separating overlap no impulse");
    require_true(result.positional_correction_applied, "separating overlap correction");
}

static void check_restitution_changes_fixture_output(void) {
    BallRigidBody2D inelastic_circle = {0};
    BallRigidBody2D elastic_circle = {0};
    BallRigidBody2D floor_a = {0};
    BallRigidBody2D floor_b = {0};
    BallRigidSolverResult2D result = {0};

    require_true(
        ball_rigid_body_init_dynamic(
            &inelastic_circle,
            7,
            ball_collision_shape_circle(0.5),
            ball_collision_vec2(0.0, 0.0),
            ball_collision_vec2(0.0, -2.0),
            2.0,
            ball_rigid_body_material_default()),
        "inelastic circle initializes");
    require_true(
        ball_rigid_body_init_dynamic(
            &elastic_circle,
            8,
            ball_collision_shape_circle(0.5),
            ball_collision_vec2(0.0, 0.0),
            ball_collision_vec2(0.0, -2.0),
            2.0,
            ball_rigid_body_material_default()),
        "elastic circle initializes");
    require_true(
        ball_rigid_body_init_static(
            &floor_a,
            9,
            ball_collision_shape_box(4.0, 0.1),
            ball_collision_vec2(0.0, -0.5),
            0.0,
            ball_rigid_body_material_default()),
        "floor a initializes");
    require_true(
        ball_rigid_body_init_static(
            &floor_b,
            10,
            ball_collision_shape_box(4.0, 0.1),
            ball_collision_vec2(0.0, -0.5),
            0.0,
            ball_rigid_body_material_default()),
        "floor b initializes");

    const BallContactManifold2D inelastic_contact = make_contact(
        7,
        9,
        BALL_COLLISION_SHAPE_CIRCLE,
        BALL_COLLISION_SHAPE_BOX,
        ball_collision_vec2(0.0, -1.0),
        0.0,
        ball_collision_vec2(0.0, -0.5));
    const BallContactManifold2D elastic_contact = make_contact(
        8,
        10,
        BALL_COLLISION_SHAPE_CIRCLE,
        BALL_COLLISION_SHAPE_BOX,
        ball_collision_vec2(0.0, -1.0),
        0.0,
        ball_collision_vec2(0.0, -0.5));

    require_true(
        ball_rigid_solver_apply_contact(&inelastic_circle, &floor_a, &inelastic_contact, make_config(0.0), &result),
        "inelastic solve");
    require_double(inelastic_circle.velocity_mps.y, 0.0, "inelastic velocity");
    require_true(
        ball_rigid_solver_apply_contact(&elastic_circle, &floor_b, &elastic_contact, make_config(1.0), &result),
        "elastic solve");
    require_double(elastic_circle.velocity_mps.y, 2.0, "elastic velocity");
}

static void check_invalid_inputs_reject(void) {
    BallRigidBody2D body_a = {0};
    BallRigidBody2D body_b = {0};
    BallRigidSolverResult2D result = {0};

    require_true(
        ball_rigid_body_init_static(
            &body_a,
            11,
            ball_collision_shape_box(1.0, 1.0),
            ball_collision_vec2(0.0, 0.0),
            0.0,
            ball_rigid_body_material_default()),
        "static body a initializes");
    require_true(
        ball_rigid_body_init_static(
            &body_b,
            12,
            ball_collision_shape_box(1.0, 1.0),
            ball_collision_vec2(0.0, 0.0),
            0.0,
            ball_rigid_body_material_default()),
        "static body b initializes");

    const BallContactManifold2D contact = make_contact(
        11,
        12,
        BALL_COLLISION_SHAPE_BOX,
        BALL_COLLISION_SHAPE_BOX,
        ball_collision_vec2(1.0, 0.0),
        0.1,
        ball_collision_vec2(0.0, 0.0));

    require_true(
        !ball_rigid_solver_apply_contact(&body_a, &body_b, &contact, make_config(0.8), &result),
        "static static rejects");

    BallRigidSolverConfig2D invalid_config = make_config(0.8);
    invalid_config.positional_correction_percent = 1.5;
    require_true(
        !ball_rigid_solver_apply_contact(&body_a, &body_b, &contact, invalid_config, &result),
        "invalid config rejects");
    require_true(
        !ball_rigid_solver_apply_contact(&body_a, &body_b, &contact, make_config(0.8), NULL),
        "null result rejects");
}

int main(void) {
    check_dynamic_static_bounce();
    check_dynamic_dynamic_bounce();
    check_separating_overlap_position_only();
    check_restitution_changes_fixture_output();
    check_invalid_inputs_reject();

    if (failures != 0) {
        return 1;
    }

    puts("rigid_solver_contract: success");
    return 0;
}
