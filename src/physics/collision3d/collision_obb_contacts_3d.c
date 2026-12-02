#include "physics/collision3d/collision_obb_contacts_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>

static bool obb3d_finite_vec(BallCollisionVec3 value) {
    return isfinite(value.x) && isfinite(value.y) && isfinite(value.z);
}

static BallCollisionQuat3D obb3d_quat_normalize(BallCollisionQuat3D q) {
    const double length = sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (!isfinite(length) || length <= 0.0) {
        return ball_collision_quat3d_identity();
    }
    return (BallCollisionQuat3D){q.w / length, q.x / length, q.y / length, q.z / length};
}

static BallCollisionQuat3D obb3d_quat_mul(BallCollisionQuat3D lhs, BallCollisionQuat3D rhs) {
    return (BallCollisionQuat3D){
        lhs.w * rhs.w - lhs.x * rhs.x - lhs.y * rhs.y - lhs.z * rhs.z,
        lhs.w * rhs.x + lhs.x * rhs.w + lhs.y * rhs.z - lhs.z * rhs.y,
        lhs.w * rhs.y - lhs.x * rhs.z + lhs.y * rhs.w + lhs.z * rhs.x,
        lhs.w * rhs.z + lhs.x * rhs.y - lhs.y * rhs.x + lhs.z * rhs.w};
}

static BallCollisionVec3 obb3d_rotate(BallCollisionQuat3D q, BallCollisionVec3 value) {
    const BallCollisionQuat3D n = obb3d_quat_normalize(q);
    const BallCollisionQuat3D vector = {0.0, value.x, value.y, value.z};
    const BallCollisionQuat3D conjugate = {n.w, -n.x, -n.y, -n.z};
    const BallCollisionQuat3D rotated = obb3d_quat_mul(obb3d_quat_mul(n, vector), conjugate);
    return ball_collision_vec3(rotated.x, rotated.y, rotated.z);
}

static void obb3d_axes(BallCollisionQuat3D orientation, BallCollisionVec3 axes[3]) {
    axes[0] = obb3d_rotate(orientation, ball_collision_vec3(1.0, 0.0, 0.0));
    axes[1] = obb3d_rotate(orientation, ball_collision_vec3(0.0, 1.0, 0.0));
    axes[2] = obb3d_rotate(orientation, ball_collision_vec3(0.0, 0.0, 1.0));
}

static double obb3d_half_component(BallCollisionVec3 half, int index) {
    return index == 0 ? half.x : (index == 1 ? half.y : half.z);
}

static double obb3d_projection_radius(BallCollisionVec3 half, const BallCollisionVec3 axes[3], BallCollisionVec3 normal) {
    return half.x * fabs(ball_collision_geometry_vec3_dot(axes[0], normal)) +
        half.y * fabs(ball_collision_geometry_vec3_dot(axes[1], normal)) +
        half.z * fabs(ball_collision_geometry_vec3_dot(axes[2], normal));
}

static BallCollisionVec3 obb3d_support(
    BallCollisionVec3 center,
    BallCollisionVec3 half,
    const BallCollisionVec3 axes[3],
    BallCollisionVec3 direction) {
    BallCollisionVec3 point = center;
    for (int i = 0; i < 3; ++i) {
        const double projection = ball_collision_geometry_vec3_dot(axes[i], direction);
        const double sign = projection > 1.0e-10 ? 1.0 :
            (projection < -1.0e-10 ? -1.0 : 0.0);
        point = ball_collision_geometry_vec3_add(
            point,
            ball_collision_geometry_vec3_scale(axes[i], sign * obb3d_half_component(half, i)));
    }
    return point;
}

static void obb3d_supporting_edge(
    BallCollisionVec3 center,
    BallCollisionVec3 half,
    const BallCollisionVec3 axes[3],
    int edge_axis,
    BallCollisionVec3 direction,
    BallCollisionVec3* out_start,
    BallCollisionVec3* out_end) {
    BallCollisionVec3 edge_center = center;
    for (int i = 0; i < 3; ++i) {
        if (i == edge_axis) continue;
        const double projection = ball_collision_geometry_vec3_dot(axes[i], direction);
        const double sign = projection > 1.0e-10 ? 1.0 :
            (projection < -1.0e-10 ? -1.0 : 0.0);
        edge_center = ball_collision_geometry_vec3_add(edge_center,
            ball_collision_geometry_vec3_scale(
                axes[i], sign * obb3d_half_component(half, i)));
    }
    const BallCollisionVec3 extent = ball_collision_geometry_vec3_scale(
        axes[edge_axis], obb3d_half_component(half, edge_axis));
    *out_start = ball_collision_geometry_vec3_sub(edge_center, extent);
    *out_end = ball_collision_geometry_vec3_add(edge_center, extent);
}

static double obb3d_clamp01(double value) {
    return value < 0.0 ? 0.0 : (value > 1.0 ? 1.0 : value);
}

static void obb3d_closest_segment_points(
    BallCollisionVec3 p1,
    BallCollisionVec3 q1,
    BallCollisionVec3 p2,
    BallCollisionVec3 q2,
    BallCollisionVec3* out_a,
    BallCollisionVec3* out_b) {
    const BallCollisionVec3 d1 = ball_collision_geometry_vec3_sub(q1, p1);
    const BallCollisionVec3 d2 = ball_collision_geometry_vec3_sub(q2, p2);
    const BallCollisionVec3 r = ball_collision_geometry_vec3_sub(p1, p2);
    const double a = ball_collision_geometry_vec3_dot(d1, d1);
    const double e = ball_collision_geometry_vec3_dot(d2, d2);
    const double b = ball_collision_geometry_vec3_dot(d1, d2);
    const double c = ball_collision_geometry_vec3_dot(d1, r);
    const double f = ball_collision_geometry_vec3_dot(d2, r);
    const double denominator = a * e - b * b;
    double s = denominator > 1.0e-12 ? obb3d_clamp01((b * f - c * e) / denominator) : 0.0;
    double t = e > 1.0e-12 ? (b * s + f) / e : 0.0;
    if (t < 0.0) {
        t = 0.0;
        s = a > 1.0e-12 ? obb3d_clamp01(-c / a) : 0.0;
    } else if (t > 1.0) {
        t = 1.0;
        s = a > 1.0e-12 ? obb3d_clamp01((b - c) / a) : 0.0;
    }
    *out_a = ball_collision_geometry_vec3_add(
        p1, ball_collision_geometry_vec3_scale(d1, s));
    *out_b = ball_collision_geometry_vec3_add(
        p2, ball_collision_geometry_vec3_scale(d2, t));
}

const char* ball_oriented_box_contact_feature_3d_name(BallOrientedBoxContactFeature3D feature) {
    switch (feature) {
        case BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_FACE_A: return "face_a";
        case BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_FACE_B: return "face_b";
        case BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_EDGE_EDGE: return "edge_edge";
        default: return "invalid";
    }
}

int ball_contact_oriented_box_box_3d(
    int body_a_id,
    const BallCollisionShape3D* shape_a,
    BallCollisionVec3 center_a_m,
    BallCollisionQuat3D orientation_a,
    int body_b_id,
    const BallCollisionShape3D* shape_b,
    BallCollisionVec3 center_b_m,
    BallCollisionQuat3D orientation_b,
    BallOrientedBoxContactResult3D* out_result) {
    if (out_result == NULL || body_a_id == body_b_id || body_a_id < 0 || body_b_id < 0 ||
        !ball_collision_shape_3d_validate(shape_a) || !ball_collision_shape_3d_validate(shape_b) ||
        shape_a->kind != BALL_COLLISION_SHAPE_3D_BOX || shape_b->kind != BALL_COLLISION_SHAPE_3D_BOX ||
        !obb3d_finite_vec(center_a_m) || !obb3d_finite_vec(center_b_m)) {
        return -1;
    }

    const BallCollisionVec3 center_a = ball_collision_geometry_vec3_add(center_a_m, shape_a->offset_m);
    const BallCollisionVec3 center_b = ball_collision_geometry_vec3_add(center_b_m, shape_b->offset_m);
    BallCollisionVec3 axes_a[3];
    BallCollisionVec3 axes_b[3];
    obb3d_axes(orientation_a, axes_a);
    obb3d_axes(orientation_b, axes_b);
    BallCollisionVec3 candidates[15];
    BallOrientedBoxContactFeature3D features[15];
    int edge_axes_a[15];
    int edge_axes_b[15];
    int candidate_count = 0;
    for (int i = 0; i < 3; ++i) {
        candidates[candidate_count] = axes_a[i];
        features[candidate_count] = BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_FACE_A;
        edge_axes_a[candidate_count] = -1;
        edge_axes_b[candidate_count++] = -1;
        candidates[candidate_count] = axes_b[i];
        features[candidate_count] = BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_FACE_B;
        edge_axes_a[candidate_count] = -1;
        edge_axes_b[candidate_count++] = -1;
    }
    for (int a = 0; a < 3; ++a) {
        for (int b = 0; b < 3; ++b) {
            BallCollisionVec3 cross = ball_collision_geometry_vec3_cross(axes_a[a], axes_b[b]);
            if (ball_collision_geometry_vec3_length(cross) > 0.000001) {
                candidates[candidate_count] = cross;
                features[candidate_count] = BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_EDGE_EDGE;
                edge_axes_a[candidate_count] = a;
                edge_axes_b[candidate_count++] = b;
            }
        }
    }

    const BallCollisionVec3 from_a_to_b = ball_collision_geometry_vec3_sub(center_b, center_a);
    double best_overlap = INFINITY;
    BallCollisionVec3 best_normal = ball_collision_vec3(1.0, 0.0, 0.0);
    BallOrientedBoxContactFeature3D best_feature = BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_INVALID;
    int best_edge_axis_a = -1;
    int best_edge_axis_b = -1;
    for (int i = 0; i < candidate_count; ++i) {
        BallCollisionVec3 normal = {0};
        if (!ball_collision_geometry_vec3_normalize(candidates[i], &normal)) {
            continue;
        }
        const double center_distance = ball_collision_geometry_vec3_dot(from_a_to_b, normal);
        const double radius_a = obb3d_projection_radius(shape_a->data.box.half_extents_m, axes_a, normal);
        const double radius_b = obb3d_projection_radius(shape_b->data.box.half_extents_m, axes_b, normal);
        const double overlap = radius_a + radius_b - fabs(center_distance);
        if (!isfinite(overlap)) {
            return -1;
        }
        if (overlap < -0.0000001) {
            return 0;
        }
        if (overlap < best_overlap) {
            best_overlap = overlap < 0.0 ? 0.0 : overlap;
            best_normal = center_distance >= 0.0 ? normal : ball_collision_geometry_vec3_scale(normal, -1.0);
            best_feature = features[i];
            best_edge_axis_a = edge_axes_a[i];
            best_edge_axis_b = edge_axes_b[i];
        }
    }
    if (!isfinite(best_overlap) || best_feature == BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_INVALID) {
        return -1;
    }
    BallCollisionVec3 point;
    if (best_feature == BALL_ORIENTED_BOX_CONTACT_FEATURE_3D_EDGE_EDGE &&
        best_edge_axis_a >= 0 && best_edge_axis_b >= 0) {
        BallCollisionVec3 edge_a_start;
        BallCollisionVec3 edge_a_end;
        BallCollisionVec3 edge_b_start;
        BallCollisionVec3 edge_b_end;
        BallCollisionVec3 closest_a;
        BallCollisionVec3 closest_b;
        obb3d_supporting_edge(center_a, shape_a->data.box.half_extents_m,
            axes_a, best_edge_axis_a, best_normal, &edge_a_start, &edge_a_end);
        obb3d_supporting_edge(center_b, shape_b->data.box.half_extents_m,
            axes_b, best_edge_axis_b,
            ball_collision_geometry_vec3_scale(best_normal, -1.0),
            &edge_b_start, &edge_b_end);
        obb3d_closest_segment_points(edge_a_start, edge_a_end,
            edge_b_start, edge_b_end, &closest_a, &closest_b);
        point = ball_collision_geometry_vec3_scale(
            ball_collision_geometry_vec3_add(closest_a, closest_b), 0.5);
    } else {
        const BallCollisionVec3 support_a = obb3d_support(
            center_a, shape_a->data.box.half_extents_m, axes_a, best_normal);
        const BallCollisionVec3 support_b = obb3d_support(
            center_b, shape_b->data.box.half_extents_m, axes_b,
            ball_collision_geometry_vec3_scale(best_normal, -1.0));
        point = ball_collision_geometry_vec3_scale(
            ball_collision_geometry_vec3_add(support_a, support_b), 0.5);
    }
    BallOrientedBoxContactResult3D result = {0};
    if (!ball_contact_manifold_3d_init(
            &result.manifold,
            body_a_id,
            body_b_id,
            BALL_COLLISION_SHAPE_3D_BOX,
            BALL_COLLISION_SHAPE_3D_BOX,
            "sat_oriented_box_box",
            best_normal,
            best_overlap,
            &point,
            1)) {
        return -1;
    }
    result.feature = best_feature;
    result.tested_axis_count = candidate_count;
    *out_result = result;
    return 1;
}
