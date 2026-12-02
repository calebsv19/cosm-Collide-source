#include "physics/collision3d/collision_convex_motion_sample_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>

static bool normalized_quat(
    BallCollisionQuat3D input, BallCollisionQuat3D* out) {
    const double length = sqrt(input.w*input.w + input.x*input.x +
        input.y*input.y + input.z*input.z);
    if (out == NULL || !isfinite(length) || !(length > 1.0e-12)) return false;
    *out = (BallCollisionQuat3D){input.w/length, input.x/length,
        input.y/length, input.z/length};
    return true;
}

bool ball_collision_convex_motion_3d_angular_travel(
    BallCollisionQuat3D start, BallCollisionQuat3D end,
    double* out_radians) {
    BallCollisionQuat3D a, b;
    if (out_radians == NULL || !normalized_quat(start, &a) ||
        !normalized_quat(end, &b)) return false;
    double dot = fabs(a.w*b.w + a.x*b.x + a.y*b.y + a.z*b.z);
    if (dot > 1.0) dot = 1.0;
    *out_radians = 2.0 * acos(dot);
    return isfinite(*out_radians) && *out_radians >= 0.0;
}

static bool slerp_shortest(
    BallCollisionQuat3D start, BallCollisionQuat3D end, double fraction,
    BallCollisionQuat3D* out) {
    BallCollisionQuat3D a, b;
    if (out == NULL || !normalized_quat(start, &a) ||
        !normalized_quat(end, &b)) return false;
    double dot = a.w*b.w + a.x*b.x + a.y*b.y + a.z*b.z;
    if (dot < 0.0) {
        b = (BallCollisionQuat3D){-b.w, -b.x, -b.y, -b.z};
        dot = -dot;
    }
    if (dot > 1.0) dot = 1.0;
    double a_weight = 1.0 - fraction;
    double b_weight = fraction;
    if (dot < 0.9995) {
        const double angle = acos(dot);
        const double sin_angle = sin(angle);
        if (!(sin_angle > 1.0e-12)) return false;
        a_weight = sin((1.0-fraction)*angle) / sin_angle;
        b_weight = sin(fraction*angle) / sin_angle;
    }
    return normalized_quat((BallCollisionQuat3D){
        a_weight*a.w + b_weight*b.w,
        a_weight*a.x + b_weight*b.x,
        a_weight*a.y + b_weight*b.y,
        a_weight*a.z + b_weight*b.z}, out);
}

bool ball_collision_convex_motion_3d_sample_shape(
    const BallCollisionConvexMotion3D* motion, double fraction,
    BallGjkShape3D* out_shape) {
    if (out_shape == NULL || !ball_collision_convex_motion_3d_validate(motion) ||
        !isfinite(fraction) || fraction < 0.0 || fraction > 1.0) return false;
    BallGjkShape3D shape = motion->start_shape;
    const BallCollisionVec3 delta = ball_collision_geometry_vec3_sub(
        motion->end_shape.position_m, motion->start_shape.position_m);
    shape.position_m = ball_collision_geometry_vec3_add(
        motion->start_shape.position_m,
        ball_collision_geometry_vec3_scale(delta, fraction));
    if (!slerp_shortest(motion->start_shape.orientation,
            motion->end_shape.orientation, fraction, &shape.orientation) ||
        !ball_gjk_shape_3d_validate(&shape)) return false;
    *out_shape = shape;
    return true;
}
