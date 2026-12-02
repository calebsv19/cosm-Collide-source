#include "physics/collision2d/collision_shapes_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures = 0;

static void require_true(bool condition, const char* label) {
    if (!condition) {
        fprintf(stderr, "rigid_shape_contract failed: %s\n", label);
        ++failures;
    }
}

static bool near_double(double lhs, double rhs) {
    return fabs(lhs - rhs) <= 0.0000001;
}

static void require_double(double actual, double expected, const char* label) {
    if (!near_double(actual, expected)) {
        fprintf(stderr, "rigid_shape_contract failed: %s expected %.8f got %.8f\n", label, expected, actual);
        ++failures;
    }
}

static void check_shape_names(void) {
    require_true(strcmp(ball_collision_shape_kind_name(BALL_COLLISION_SHAPE_CIRCLE), "circle") == 0, "circle name");
    require_true(strcmp(ball_collision_shape_kind_name(BALL_COLLISION_SHAPE_BOX), "box") == 0, "box name");
    require_true(
        strcmp(ball_collision_shape_kind_name(BALL_COLLISION_SHAPE_CONVEX_POLYGON), "convex_polygon") == 0,
        "convex polygon name");
    require_true(strcmp(ball_collision_shape_kind_name((BallCollisionShapeKind2D)99), "unknown") == 0, "unknown name");
}

static void check_circle_contract(void) {
    BallCollisionShape2D circle = ball_collision_shape_circle_offset(1.25, ball_collision_vec2(2.0, -3.0));
    BallCollisionAabb2D aabb = {0};

    require_true(ball_collision_shape_validate(&circle), "circle validates");
    require_true(ball_collision_shape_aabb(&circle, &aabb), "circle aabb generated");
    require_true(ball_collision_aabb_validate(&aabb), "circle aabb validates");
    require_double(aabb.min_x, 0.75, "circle min x");
    require_double(aabb.min_y, -4.25, "circle min y");
    require_double(aabb.max_x, 3.25, "circle max x");
    require_double(aabb.max_y, -1.75, "circle max y");
    require_double(ball_collision_aabb_width(&aabb), 2.5, "circle aabb width");
    require_double(ball_collision_aabb_height(&aabb), 2.5, "circle aabb height");

    BallCollisionShape2D zero_circle = ball_collision_shape_circle(0.0);
    BallCollisionShape2D negative_circle = ball_collision_shape_circle(-1.0);
    require_true(!ball_collision_shape_validate(&zero_circle), "zero circle rejects");
    require_true(!ball_collision_shape_validate(&negative_circle), "negative circle rejects");

    BallCollisionShape2D bad = ball_collision_shape_circle(NAN);
    require_true(!ball_collision_shape_validate(&bad), "nan circle rejects");
}

static void check_box_contract(void) {
    BallCollisionShape2D box = ball_collision_shape_box_offset(3.0, 0.5, ball_collision_vec2(-2.0, 4.0));
    BallCollisionAabb2D aabb = {0};

    require_true(ball_collision_shape_validate(&box), "box validates");
    require_true(ball_collision_shape_aabb(&box, &aabb), "box aabb generated");
    require_double(aabb.min_x, -5.0, "box min x");
    require_double(aabb.min_y, 3.5, "box min y");
    require_double(aabb.max_x, 1.0, "box max x");
    require_double(aabb.max_y, 4.5, "box max y");
    require_double(ball_collision_aabb_width(&aabb), 6.0, "box aabb width");
    require_double(ball_collision_aabb_height(&aabb), 1.0, "box aabb height");

    BallCollisionShape2D zero_width_box = ball_collision_shape_box(0.0, 1.0);
    BallCollisionShape2D infinite_height_box = ball_collision_shape_box(1.0, INFINITY);
    require_true(!ball_collision_shape_validate(&zero_width_box), "zero width box rejects");
    require_true(!ball_collision_shape_validate(&infinite_height_box), "infinite height box rejects");
}

static void check_polygon_descriptor_contract(void) {
    const BallCollisionVec2 vertices[] = {
        {-1.0, 0.0},
        {2.0, -0.5},
        {0.5, 3.0},
    };
    BallCollisionShape2D polygon =
        ball_collision_shape_convex_polygon_offset(vertices, 3, ball_collision_vec2(10.0, -2.0));
    BallCollisionAabb2D aabb = {0};

    require_true(ball_collision_shape_validate(&polygon), "polygon descriptor validates");
    require_true(ball_collision_shape_aabb(&polygon, &aabb), "polygon descriptor aabb generated");
    require_double(aabb.min_x, 9.0, "polygon min x");
    require_double(aabb.min_y, -2.5, "polygon min y");
    require_double(aabb.max_x, 12.0, "polygon max x");
    require_double(aabb.max_y, 1.0, "polygon max y");

    BallCollisionShape2D short_polygon = ball_collision_shape_convex_polygon(vertices, 2);
    BallCollisionShape2D null_polygon = ball_collision_shape_convex_polygon(NULL, 3);
    require_true(!ball_collision_shape_validate(&short_polygon), "short polygon rejects");
    require_true(!ball_collision_shape_validate(&null_polygon), "null polygon rejects");
}

int main(void) {
    check_shape_names();
    check_circle_contract();
    check_box_contract();
    check_polygon_descriptor_contract();

    if (failures != 0) {
        return 1;
    }

    puts("rigid_shape_contract: success");
    return 0;
}
