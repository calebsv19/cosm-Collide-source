#include "physics/rigid3d/rigid_convex_ccd_rotation_fixture_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>

static BallCollisionConvexMotion3D motion(
    BallGjkShape3D start, BallGjkShape3D end) {
    return (BallCollisionConvexMotion3D){start, end};
}

static BallCollisionQuat3D axis_angle(BallCollisionVec3 axis, double radians) {
    BallCollisionVec3 normalized = {0};
    if (!ball_collision_geometry_vec3_normalize(axis, &normalized))
        return ball_collision_quat3d_identity();
    const double half = 0.5*radians;
    const double sine = sin(half);
    return (BallCollisionQuat3D){cos(half), normalized.x*sine,
        normalized.y*sine, normalized.z*sine};
}

static BallCollisionQuat3D quat_multiply(
    BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static bool quat_normalize(BallCollisionQuat3D input, BallCollisionQuat3D* out) {
    const double length = sqrt(input.w*input.w + input.x*input.x +
        input.y*input.y + input.z*input.z);
    if (out == NULL || !isfinite(length) || !(length > 1.0e-12)) return false;
    *out = (BallCollisionQuat3D){input.w/length, input.x/length,
        input.y/length, input.z/length};
    return true;
}

static BallCollisionVec3 rotate(
    BallCollisionQuat3D q, BallCollisionVec3 value) {
    const BallCollisionVec3 qv = {q.x, q.y, q.z};
    const BallCollisionVec3 first = ball_collision_geometry_vec3_cross(qv, value);
    const BallCollisionVec3 second = ball_collision_geometry_vec3_cross(qv, first);
    return ball_collision_geometry_vec3_add(value,
        ball_collision_geometry_vec3_scale(
            ball_collision_geometry_vec3_add(
                ball_collision_geometry_vec3_scale(first, q.w), second), 2.0));
}

static BallGjkShape3D shape_pose(
    BallGjkShape3D shape,
    BallCollisionVec3 position,
    BallCollisionQuat3D orientation) {
    shape.position_m = position;
    shape.orientation = orientation;
    return shape;
}

static BallGjkShape3D translated_shape(
    BallGjkShape3D shape, BallCollisionVec3 offset) {
    shape.position_m = ball_collision_geometry_vec3_add(shape.position_m, offset);
    return shape;
}

BallCollisionConvexMotion3D ball_rigid3d_rotation_fixture_motion_translate(
    BallCollisionConvexMotion3D value, BallCollisionVec3 offset) {
    value.start_shape = translated_shape(value.start_shape, offset);
    value.end_shape = translated_shape(value.end_shape, offset);
    return value;
}

static BallCollisionVec3 target_on_arc(
    BallCollisionVec3 axis, double radians, double radius) {
    return rotate(axis_angle(axis, 0.5*radians),
        ball_collision_vec3(radius, 0.0, 0.0));
}

static bool fixture_set(
    BallRigid3DRotationFixture3D* out,
    unsigned int seed,
    unsigned int flags,
    BallCollisionConvexMotion3D a,
    BallCollisionConvexMotion3D b) {
    if (out == NULL || !ball_collision_convex_motion_3d_validate(&a) ||
        !ball_collision_convex_motion_3d_validate(&b)) return false;
    *out = (BallRigid3DRotationFixture3D){seed, flags, a, b};
    return true;
}

bool ball_rigid3d_rotation_fixture_corpus_init(
    BallRigid3DRotationFixtureCorpus3D* out) {
    if (out == NULL ||
        !ball_collision_convex_hull_3d_wedge_fixture(&out->wedge) ||
        !ball_collision_convex_hull_3d_beveled_box_fixture(&out->beveled))
        return false;
    const BallCollisionQuat3D identity = ball_collision_quat3d_identity();
    const BallCollisionVec3 center = {0.0, 0.0, 0.0};
    const BallCollisionVec3 bar_half = {1.35, 0.10, 0.12};
    const BallCollisionVec3 small_half = {0.16, 0.16, 0.16};
    const BallCollisionVec3 axis_x = {1.0, 0.0, 0.0};
    const BallCollisionVec3 axis_y = {0.0, 1.0, 0.0};
    const BallCollisionVec3 axis_z = {0.0, 0.0, 1.0};
    const BallCollisionVec3 axis_xy = {1.0, 1.0, 0.0};
    const BallCollisionVec3 axis_xyz = {1.0, -0.75, 0.5};
    const double sweep = 1.2;
    const BallGjkShape3D bar = ball_gjk_shape_3d_box(center, identity, bar_half);
    const BallGjkShape3D small_box = ball_gjk_shape_3d_box(
        center, identity, small_half);
    const BallGjkShape3D wedge_shape = ball_gjk_shape_3d_hull(
        &out->wedge, center, identity);
    const BallGjkShape3D beveled_shape = ball_gjk_shape_3d_hull(
        &out->beveled, center, identity);
    BallGjkShape3D target;

    target = ball_gjk_shape_3d_sphere(target_on_arc(axis_z, sweep, 1.20), 0.18);
    if (!fixture_set(&out->fixtures[0], 6801,
            BALL_RIGID3D_ROTATION_FIXTURE_MIXED_SHAPE,
            motion(bar, shape_pose(bar, center, axis_angle(axis_z, sweep))),
            motion(target, target))) return false;
    target = ball_gjk_shape_3d_sphere(target_on_arc(axis_y, sweep, 1.20), 0.18);
    if (!fixture_set(&out->fixtures[1], 6802,
            BALL_RIGID3D_ROTATION_FIXTURE_MIXED_SHAPE,
            motion(bar, shape_pose(bar, center, axis_angle(axis_y, sweep))),
            motion(target, target))) return false;
    target = ball_gjk_shape_3d_sphere(target_on_arc(axis_xy, sweep, 1.20), 0.18);
    if (!fixture_set(&out->fixtures[2], 6803,
            BALL_RIGID3D_ROTATION_FIXTURE_MULTI_AXIS |
            BALL_RIGID3D_ROTATION_FIXTURE_MIXED_SHAPE,
            motion(bar, shape_pose(bar, center, axis_angle(axis_xy, sweep))),
            motion(target, target))) return false;
    target = ball_gjk_shape_3d_sphere(target_on_arc(axis_xyz, sweep, 1.20), 0.18);
    if (!fixture_set(&out->fixtures[3], 6804,
            BALL_RIGID3D_ROTATION_FIXTURE_MULTI_AXIS |
            BALL_RIGID3D_ROTATION_FIXTURE_MIXED_SHAPE |
            BALL_RIGID3D_ROTATION_FIXTURE_COMBINED_MOTION,
            motion(shape_pose(bar, (BallCollisionVec3){-0.25,0.05,-0.05}, identity),
                shape_pose(bar, (BallCollisionVec3){0.25,-0.05,0.05},
                    axis_angle(axis_xyz, sweep))),
            motion(target, target))) return false;

    const BallCollisionVec3 box_target_position = target_on_arc(axis_z, sweep, 1.42);
    const BallGjkShape3D box_target = shape_pose(small_box,
        box_target_position, axis_angle(axis_x, 0.22));
    if (!fixture_set(&out->fixtures[4], 6805, 0,
            motion(bar, shape_pose(bar, center, axis_angle(axis_z, sweep))),
            motion(box_target, box_target))) return false;
    if (!fixture_set(&out->fixtures[5], 6806,
            BALL_RIGID3D_ROTATION_FIXTURE_MULTI_AXIS |
            BALL_RIGID3D_ROTATION_FIXTURE_COMBINED_MOTION |
            BALL_RIGID3D_ROTATION_FIXTURE_DYNAMIC_PAIR,
            motion(shape_pose(bar, (BallCollisionVec3){-0.18,0.0,0.0}, identity),
                shape_pose(bar, (BallCollisionVec3){0.18,0.0,0.0},
                    axis_angle(axis_xyz, sweep))),
            motion(shape_pose(small_box,
                    ball_collision_geometry_vec3_add(
                        target_on_arc(axis_xyz, sweep, 1.40),
                        (BallCollisionVec3){0.18,0.0,0.0}), identity),
                shape_pose(small_box,
                    ball_collision_geometry_vec3_add(
                        target_on_arc(axis_xyz, sweep, 1.40),
                        (BallCollisionVec3){-0.18,0.0,0.0}),
                    axis_angle(axis_xy, -0.45))))) return false;

    target = ball_gjk_shape_3d_sphere(target_on_arc(axis_z, 1.4, 0.68), 0.14);
    if (!fixture_set(&out->fixtures[6], 6807,
            BALL_RIGID3D_ROTATION_FIXTURE_MIXED_SHAPE,
            motion(wedge_shape, shape_pose(wedge_shape, center,
                axis_angle(axis_z, 1.4))), motion(target, target))) return false;
    target = ball_gjk_shape_3d_sphere(target_on_arc(axis_xyz, 1.3, 0.70), 0.16);
    if (!fixture_set(&out->fixtures[7], 6808,
            BALL_RIGID3D_ROTATION_FIXTURE_MULTI_AXIS |
            BALL_RIGID3D_ROTATION_FIXTURE_MIXED_SHAPE,
            motion(beveled_shape, shape_pose(beveled_shape, center,
                axis_angle(axis_xyz, 1.3))), motion(target, target))) return false;

    target = ball_gjk_shape_3d_sphere(target_on_arc(axis_z, sweep, 1.20), 0.18);
    if (!fixture_set(&out->fixtures[8], 6809,
            BALL_RIGID3D_ROTATION_FIXTURE_MIXED_SHAPE |
            BALL_RIGID3D_ROTATION_FIXTURE_DYNAMIC_PAIR,
            motion(target, translated_shape(target, (BallCollisionVec3){-0.10,0.08,0.0})),
            motion(shape_pose(bar, (BallCollisionVec3){0.08,-0.04,0.0}, identity),
                shape_pose(bar, (BallCollisionVec3){-0.08,0.04,0.0},
                    axis_angle(axis_z, sweep))))) return false;

    target = ball_gjk_shape_3d_sphere(target_on_arc(axis_z, sweep, 1.62), 0.12);
    if (!fixture_set(&out->fixtures[9], 6810,
            BALL_RIGID3D_ROTATION_FIXTURE_MIXED_SHAPE |
            BALL_RIGID3D_ROTATION_FIXTURE_NEAR_MISS,
            motion(bar, shape_pose(bar, center, axis_angle(axis_z, sweep))),
            motion(target, target))) return false;
    target = ball_gjk_shape_3d_sphere(target_on_arc(axis_xyz, sweep, 1.64), 0.12);
    if (!fixture_set(&out->fixtures[10], 6811,
            BALL_RIGID3D_ROTATION_FIXTURE_MULTI_AXIS |
            BALL_RIGID3D_ROTATION_FIXTURE_MIXED_SHAPE |
            BALL_RIGID3D_ROTATION_FIXTURE_NEAR_MISS,
            motion(bar, shape_pose(bar, center, axis_angle(axis_xyz, sweep))),
            motion(target, target))) return false;

    const BallGjkShape3D grazing_sphere_start = ball_gjk_shape_3d_sphere(
        (BallCollisionVec3){-2.0,0.505,0.0}, 0.15);
    const BallGjkShape3D grazing_sphere_end = ball_gjk_shape_3d_sphere(
        (BallCollisionVec3){2.0,0.505,0.0}, 0.15);
    const BallGjkShape3D grazing_box = ball_gjk_shape_3d_box(
        center, identity, (BallCollisionVec3){0.30,0.30,0.30});
    if (!fixture_set(&out->fixtures[11], 6812,
            BALL_RIGID3D_ROTATION_FIXTURE_MIXED_SHAPE |
            BALL_RIGID3D_ROTATION_FIXTURE_COMBINED_MOTION |
            BALL_RIGID3D_ROTATION_FIXTURE_GRAZING,
            motion(grazing_sphere_start, grazing_sphere_end),
            motion(grazing_box, shape_pose(grazing_box, center,
                axis_angle(axis_x, 0.08))))) return false;

    const BallCollisionVec3 hull_target = target_on_arc(axis_xy, 1.1, 0.88);
    if (!fixture_set(&out->fixtures[12], 6813,
            BALL_RIGID3D_ROTATION_FIXTURE_MULTI_AXIS |
            BALL_RIGID3D_ROTATION_FIXTURE_COMBINED_MOTION,
            motion(shape_pose(wedge_shape, (BallCollisionVec3){-0.12,0.0,0.0}, identity),
                shape_pose(wedge_shape, (BallCollisionVec3){0.12,0.0,0.0},
                    axis_angle(axis_xy, 1.1))),
            motion(shape_pose(small_box, hull_target, identity),
                shape_pose(small_box,
                    ball_collision_geometry_vec3_add(hull_target,
                        (BallCollisionVec3){-0.08,0.04,0.0}),
                    axis_angle(axis_z, -0.3))))) return false;

    target = ball_gjk_shape_3d_sphere(target_on_arc(axis_xyz, 1.25, 0.82), 0.14);
    if (!fixture_set(&out->fixtures[13], 6814,
            BALL_RIGID3D_ROTATION_FIXTURE_MULTI_AXIS |
            BALL_RIGID3D_ROTATION_FIXTURE_MIXED_SHAPE |
            BALL_RIGID3D_ROTATION_FIXTURE_DYNAMIC_PAIR,
            motion(target, translated_shape(target, (BallCollisionVec3){0.04,-0.06,0.03})),
            motion(beveled_shape, shape_pose(beveled_shape,
                (BallCollisionVec3){-0.05,0.03,-0.02},
                axis_angle(axis_xyz, 1.25))))) return false;
    return true;
}

bool ball_rigid3d_rotation_fixture_shape_center_of_mass(
    const BallGjkShape3D* shape,
    BallCollisionVec3* out_center_of_mass_m) {
    if (out_center_of_mass_m == NULL || !ball_gjk_shape_3d_validate(shape))
        return false;
    *out_center_of_mass_m = shape->position_m;
    if (shape->kind == BALL_GJK_SHAPE_3D_HULL)
        *out_center_of_mass_m = ball_collision_geometry_vec3_add(
            shape->position_m,
            rotate(shape->orientation, shape->data.hull->local_centroid_m));
    return true;
}

bool ball_rigid3d_rotation_fixture_angular_velocity(
    BallCollisionQuat3D start,
    BallCollisionQuat3D end,
    double dt_s,
    BallCollisionVec3* out) {
    BallCollisionQuat3D a, b;
    if (out == NULL || !isfinite(dt_s) || !(dt_s > 0.0) ||
        !quat_normalize(start, &a) || !quat_normalize(end, &b)) return false;
    BallCollisionQuat3D delta = quat_multiply(
        b, (BallCollisionQuat3D){a.w,-a.x,-a.y,-a.z});
    if (!quat_normalize(delta, &delta)) return false;
    if (delta.w < 0.0)
        delta = (BallCollisionQuat3D){-delta.w,-delta.x,-delta.y,-delta.z};
    const double sine = sqrt(delta.x*delta.x + delta.y*delta.y + delta.z*delta.z);
    if (sine <= 1.0e-12) {
        *out = ball_collision_vec3(0.0, 0.0, 0.0);
        return true;
    }
    const double angle = 2.0*atan2(sine, fmin(1.0, delta.w));
    *out = ball_collision_vec3(
        delta.x*angle/(sine*dt_s),
        delta.y*angle/(sine*dt_s),
        delta.z*angle/(sine*dt_s));
    return isfinite(out->x) && isfinite(out->y) && isfinite(out->z);
}
