#include "physics/collision2d/collision_geometry_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int failures = 0;

static void require_true(bool condition, const char* label) {
    if (!condition) {
        fprintf(stderr, "collision_geometry_contract failed: %s\n", label);
        ++failures;
    }
}

static void require_close(double actual, double expected, double tolerance, const char* label) {
    if (!isfinite(actual) || fabs(actual - expected) > tolerance) {
        fprintf(
            stderr,
            "collision_geometry_contract failed: %s expected %.9f actual %.9f\n",
            label,
            expected,
            actual);
        ++failures;
    }
}

static void require_summary(const char* actual, const char* expected, const char* label) {
    if (strcmp(actual, expected) != 0) {
        fprintf(stderr, "collision_geometry_contract failed: %s\nexpected: %s\nactual:   %s\n", label, expected, actual);
        ++failures;
    }
}

static void check_polygon_metrics(void) {
    const BallCollisionVec2 polygon[5] = {
        ball_collision_vec2(0.0, -0.5),
        ball_collision_vec2(1.0, -0.25),
        ball_collision_vec2(0.75, 0.55),
        ball_collision_vec2(-0.55, 0.35),
        ball_collision_vec2(-0.8, -0.25),
    };
    BallCollisionVec2 centroid = {0};
    BallCollisionVec2 normal = {0};
    BallCollisionProjection2D projection = {0};
    BallCollisionVec2 world[5] = {0};
    char summary[256];
    char projection_summary[128];

    require_close(ball_collision_geometry_polygon_signed_area(polygon, 5), 1.31, 1.0e-9, "signed area");
    require_close(ball_collision_geometry_polygon_area(polygon, 5), 1.31, 1.0e-9, "absolute area");
    require_true(ball_collision_geometry_polygon_centroid(polygon, 5, &centroid), "centroid computes");
    require_close(centroid.x, 0.12977099236641224, 1.0e-9, "centroid x");
    require_close(centroid.y, 0.012277353689567427, 1.0e-9, "centroid y");
    require_true(ball_collision_geometry_polygon_is_convex(polygon, 5), "polygon is convex");

    require_true(ball_collision_geometry_polygon_edge_left_normal(polygon, 5, 0, &normal), "edge normal computes");
    require_close(normal.x, -0.24253562503633297, 1.0e-9, "normal x");
    require_close(normal.y, 0.9701425001453319, 1.0e-9, "normal y");
    require_true(ball_collision_geometry_project_points(polygon, 5, normal, &projection), "projection computes");
    require_close(projection.min, -0.48507125007266594, 1.0e-9, "projection min");
    require_close(projection.max, 0.4729444688208493, 1.0e-9, "projection max");

    require_true(
        ball_collision_geometry_transform_polygon(
            polygon,
            5,
            ball_collision_vec2(2.0, 3.0),
            0.52359877559829887308,
            world,
            5) == 5,
        "world transform count");
    require_close(world[0].x, 2.25, 1.0e-9, "world vertex 0 x");
    require_close(world[0].y, 2.566987298107781, 1.0e-9, "world vertex 0 y");
    require_close(world[3].x, 1.3486860279185588, 1.0e-9, "world vertex 3 x");
    require_close(world[3].y, 3.0281088913245537, 1.0e-9, "world vertex 3 y");

    require_true(ball_collision_geometry_write_polygon_summary(polygon, 5, summary, sizeof(summary)), "summary writes");
    require_summary(
        summary,
        "polygon_geometry vertices=5 signed_area=1.310m2 area=1.310m2 centroid=(0.130,0.012)m convex=1 winding=ccw",
        "polygon summary");
    require_true(
        ball_collision_geometry_write_projection_summary(projection, projection_summary, sizeof(projection_summary)),
        "projection summary writes");
    require_summary(
        projection_summary,
        "projection min=-0.485m max=0.473m span=0.958m",
        "projection summary");
}

static void check_invalid_geometry(void) {
    const BallCollisionVec2 concave[5] = {
        ball_collision_vec2(0.0, 0.0),
        ball_collision_vec2(1.0, 0.0),
        ball_collision_vec2(0.25, 0.25),
        ball_collision_vec2(1.0, 1.0),
        ball_collision_vec2(0.0, 1.0),
    };
    const BallCollisionVec2 collinear[3] = {
        ball_collision_vec2(0.0, 0.0),
        ball_collision_vec2(1.0, 0.0),
        ball_collision_vec2(2.0, 0.0),
    };
    BallCollisionVec2 centroid = {0};
    BallCollisionProjection2D projection = {0};

    require_true(!ball_collision_geometry_polygon_is_convex(concave, 5), "concave polygon rejected");
    require_true(!ball_collision_geometry_polygon_is_convex(collinear, 3), "collinear polygon rejected");
    require_true(!ball_collision_geometry_polygon_centroid(collinear, 3, &centroid), "collinear centroid rejected");
    require_true(
        !ball_collision_geometry_project_points(concave, 5, ball_collision_vec2(0.0, 0.0), &projection),
        "zero axis projection rejected");
}

int main(void) {
    check_polygon_metrics();
    check_invalid_geometry();

    if (failures != 0) {
        return 1;
    }

    puts("collision_geometry_contract: success");
    return 0;
}
