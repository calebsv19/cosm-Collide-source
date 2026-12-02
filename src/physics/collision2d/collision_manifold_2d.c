#include "physics/collision2d/collision_manifold_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static bool ball_contact_is_finite_vec2(BallCollisionVec2 value) {
    return isfinite(value.x) && isfinite(value.y);
}

static bool ball_contact_shape_kind_validate(BallCollisionShapeKind2D kind) {
    return kind == BALL_COLLISION_SHAPE_CIRCLE ||
           kind == BALL_COLLISION_SHAPE_BOX ||
           kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON;
}

static bool ball_contact_normal_validate(BallCollisionVec2 normal) {
    if (!ball_contact_is_finite_vec2(normal)) {
        return false;
    }

    const double length_sq = normal.x * normal.x + normal.y * normal.y;
    if (!isfinite(length_sq)) {
        return false;
    }

    const double unit_tolerance = 0.000001;
    return fabs(length_sq - 1.0) <= unit_tolerance;
}

static bool ball_contact_append(char* buffer, size_t buffer_size, size_t* offset, const char* text) {
    if (buffer == NULL || offset == NULL || *offset >= buffer_size) {
        return false;
    }

    const int written = snprintf(buffer + *offset, buffer_size - *offset, "%s", text);
    if (written < 0 || (size_t)written >= buffer_size - *offset) {
        return false;
    }

    *offset += (size_t)written;
    return true;
}

BallContactManifold2D ball_contact_manifold_zero(void) {
    BallContactManifold2D manifold = {0};
    manifold.shape_a_kind = BALL_COLLISION_SHAPE_INVALID;
    manifold.shape_b_kind = BALL_COLLISION_SHAPE_INVALID;
    return manifold;
}

bool ball_contact_manifold_init(
    BallContactManifold2D* out_manifold,
    int body_a_id,
    int body_b_id,
    BallCollisionShapeKind2D shape_a_kind,
    BallCollisionShapeKind2D shape_b_kind,
    BallCollisionVec2 normal_from_a_to_b,
    double penetration_depth_m,
    const BallCollisionVec2* contact_points_m,
    int contact_point_count) {
    if (out_manifold == NULL ||
        contact_points_m == NULL ||
        body_a_id < 0 ||
        body_b_id < 0 ||
        body_a_id == body_b_id ||
        !ball_contact_shape_kind_validate(shape_a_kind) ||
        !ball_contact_shape_kind_validate(shape_b_kind) ||
        !ball_contact_normal_validate(normal_from_a_to_b) ||
        !isfinite(penetration_depth_m) ||
        penetration_depth_m < 0.0 ||
        contact_point_count <= 0 ||
        contact_point_count > BALL_CONTACT_MAX_POINTS_2D) {
        return false;
    }

    BallContactManifold2D manifold = ball_contact_manifold_zero();
    manifold.body_a_id = body_a_id;
    manifold.body_b_id = body_b_id;
    manifold.shape_a_kind = shape_a_kind;
    manifold.shape_b_kind = shape_b_kind;
    manifold.normal_from_a_to_b = normal_from_a_to_b;
    manifold.penetration_depth_m = penetration_depth_m;
    manifold.contact_point_count = contact_point_count;
    for (int i = 0; i < contact_point_count; ++i) {
        if (!ball_contact_is_finite_vec2(contact_points_m[i])) {
            return false;
        }
        manifold.contact_points_m[i] = contact_points_m[i];
    }

    *out_manifold = manifold;
    return true;
}

bool ball_contact_manifold_validate(const BallContactManifold2D* manifold) {
    if (manifold == NULL ||
        manifold->body_a_id < 0 ||
        manifold->body_b_id < 0 ||
        manifold->body_a_id == manifold->body_b_id ||
        !ball_contact_shape_kind_validate(manifold->shape_a_kind) ||
        !ball_contact_shape_kind_validate(manifold->shape_b_kind) ||
        !ball_contact_normal_validate(manifold->normal_from_a_to_b) ||
        !isfinite(manifold->penetration_depth_m) ||
        manifold->penetration_depth_m < 0.0 ||
        manifold->contact_point_count <= 0 ||
        manifold->contact_point_count > BALL_CONTACT_MAX_POINTS_2D) {
        return false;
    }

    for (int i = 0; i < manifold->contact_point_count; ++i) {
        if (!ball_contact_is_finite_vec2(manifold->contact_points_m[i])) {
            return false;
        }
    }

    return true;
}

bool ball_contact_manifold_write_summary(const BallContactManifold2D* manifold, char* buffer, size_t buffer_size) {
    if (!ball_contact_manifold_validate(manifold) || buffer == NULL || buffer_size == 0) {
        return false;
    }

    int written = snprintf(
        buffer,
        buffer_size,
        "contact body_a=%d shape_a=%s body_b=%d shape_b=%s normal=(%.3f,%.3f) depth=%.3fm points=%d",
        manifold->body_a_id,
        ball_collision_shape_kind_name(manifold->shape_a_kind),
        manifold->body_b_id,
        ball_collision_shape_kind_name(manifold->shape_b_kind),
        manifold->normal_from_a_to_b.x,
        manifold->normal_from_a_to_b.y,
        manifold->penetration_depth_m,
        manifold->contact_point_count);
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }

    size_t offset = (size_t)written;
    for (int i = 0; i < manifold->contact_point_count; ++i) {
        char point_summary[96];
        written = snprintf(
            point_summary,
            sizeof(point_summary),
            " p%d=(%.3f,%.3f)m",
            i,
            manifold->contact_points_m[i].x,
            manifold->contact_points_m[i].y);
        if (written < 0 || (size_t)written >= sizeof(point_summary)) {
            return false;
        }
        if (!ball_contact_append(buffer, buffer_size, &offset, point_summary)) {
            return false;
        }
    }

    return true;
}
