#include "physics/collision3d/collision_manifold_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>

BallContactManifold3D ball_contact_manifold_3d_zero(void) {
    return (BallContactManifold3D){0};
}

bool ball_contact_manifold_3d_init(
    BallContactManifold3D* out_manifold,
    int body_a_id,
    int body_b_id,
    BallCollisionShapeKind3D shape_a_kind,
    BallCollisionShapeKind3D shape_b_kind,
    const char* source_kind,
    BallCollisionVec3 normal_from_a_to_b,
    double penetration_depth_m,
    const BallCollisionVec3* contact_points_m,
    int contact_point_count) {
    if (out_manifold == NULL ||
        contact_points_m == NULL ||
        contact_point_count <= 0 ||
        contact_point_count > BALL_CONTACT_MAX_POINTS_3D ||
        penetration_depth_m < 0.0) {
        return false;
    }

    BallCollisionVec3 normal = {0};
    if (!ball_collision_geometry_vec3_normalize(normal_from_a_to_b, &normal)) {
        return false;
    }

    BallContactManifold3D manifold = {
        .body_a_id = body_a_id,
        .body_b_id = body_b_id,
        .shape_a_kind = shape_a_kind,
        .shape_b_kind = shape_b_kind,
        .source_kind = source_kind != NULL ? source_kind : "unknown",
        .normal_from_a_to_b = normal,
        .penetration_depth_m = penetration_depth_m,
        .contact_point_count = contact_point_count,
    };
    for (int i = 0; i < contact_point_count; ++i) {
        manifold.contact_points_m[i] = contact_points_m[i];
    }
    if (!ball_contact_manifold_3d_validate(&manifold)) {
        return false;
    }
    *out_manifold = manifold;
    return true;
}

bool ball_contact_manifold_3d_validate(const BallContactManifold3D* manifold) {
    if (manifold == NULL ||
        manifold->body_a_id == manifold->body_b_id ||
        manifold->shape_a_kind == BALL_COLLISION_SHAPE_3D_INVALID ||
        manifold->shape_b_kind == BALL_COLLISION_SHAPE_3D_INVALID ||
        manifold->source_kind == NULL ||
        manifold->penetration_depth_m < 0.0 ||
        !isfinite(manifold->penetration_depth_m) ||
        manifold->contact_point_count <= 0 ||
        manifold->contact_point_count > BALL_CONTACT_MAX_POINTS_3D) {
        return false;
    }
    const double normal_length = ball_collision_geometry_vec3_length(manifold->normal_from_a_to_b);
    if (normal_length < 0.999 || normal_length > 1.001) {
        return false;
    }
    for (int i = 0; i < manifold->contact_point_count; ++i) {
        const BallCollisionVec3 point = manifold->contact_points_m[i];
        if (!isfinite(point.x) || !isfinite(point.y) || !isfinite(point.z)) {
            return false;
        }
    }
    return true;
}

bool ball_contact_manifold_3d_write_summary(
    const BallContactManifold3D* manifold,
    char* buffer,
    size_t buffer_size) {
    if (!ball_contact_manifold_3d_validate(manifold) || buffer == NULL || buffer_size == 0) {
        return false;
    }
    const BallCollisionVec3 p0 = manifold->contact_points_m[0];
    const int written = snprintf(
        buffer,
        buffer_size,
        "contact3d body_a=%d shape_a=%s body_b=%d shape_b=%s source=%s normal=(%.3f,%.3f,%.3f) depth=%.3fm points=%d p0=(%.3f,%.3f,%.3f)m",
        manifold->body_a_id,
        ball_collision_shape_kind_3d_name(manifold->shape_a_kind),
        manifold->body_b_id,
        ball_collision_shape_kind_3d_name(manifold->shape_b_kind),
        manifold->source_kind,
        manifold->normal_from_a_to_b.x,
        manifold->normal_from_a_to_b.y,
        manifold->normal_from_a_to_b.z,
        manifold->penetration_depth_m,
        manifold->contact_point_count,
        p0.x,
        p0.y,
        p0.z);
    return written >= 0 && (size_t)written < buffer_size;
}
