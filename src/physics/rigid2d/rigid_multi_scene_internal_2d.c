#include "physics/rigid2d/rigid_multi_scene_internal_2d.h"

#include "physics/collision2d/collision_mask_decompose_2d.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

bool ball_rigid_multi_scene_append(
    char* buffer,
    size_t buffer_size,
    size_t* offset,
    const char* format,
    ...) {
    if (buffer == NULL || offset == NULL || *offset >= buffer_size) {
        return false;
    }

    va_list args;
    va_start(args, format);
    const int written = vsnprintf(buffer + *offset, buffer_size - *offset, format, args);
    va_end(args);

    if (written < 0 || (size_t)written >= buffer_size - *offset) {
        return false;
    }
    *offset += (size_t)written;
    return true;
}

bool ball_rigid_multi_scene_is_phase12_set(const char* set_name) {
    return set_name != NULL && strcmp(set_name, "phase12_stress_v1") == 0;
}

double ball_rigid_multi_scene_normalize_zero(double value) {
    return fabs(value) < 0.0005 ? 0.0 : value;
}

int ball_rigid_multi_scene_polygon_vertices(BallCollisionVec2* out_vertices, int capacity) {
    static const BallCollisionVec2 vertices[] = {
        {-0.35, -0.25},
        {0.25, -0.30},
        {0.45, 0.05},
        {0.10, 0.35},
        {-0.40, 0.20},
    };
    const int vertex_count = (int)(sizeof(vertices) / sizeof(vertices[0]));
    if (out_vertices == NULL || capacity < vertex_count) {
        return -1;
    }
    for (int i = 0; i < vertex_count; ++i) {
        out_vertices[i] = vertices[i];
    }
    return vertex_count;
}

bool ball_rigid_multi_scene_box_shape(BallCollisionShape2D* out_shape) {
    if (out_shape == NULL) {
        return false;
    }
    memset(out_shape, 0, sizeof(*out_shape));
    out_shape->kind = BALL_COLLISION_SHAPE_BOX;
    out_shape->offset_m = ball_collision_vec2(0.0, 0.0);
    out_shape->data.box.half_width_m = 0.3;
    out_shape->data.box.half_height_m = 0.5;
    return true;
}

bool ball_rigid_multi_scene_polygon_shape(BallCollisionShape2D* out_shape) {
    BallCollisionVec2 vertices[BALL_COLLISION_MAX_POLYGON_VERTICES];
    const int vertex_count = ball_rigid_multi_scene_polygon_vertices(
        vertices,
        BALL_COLLISION_MAX_POLYGON_VERTICES);
    if (out_shape == NULL || vertex_count < 0) {
        return false;
    }
    memset(out_shape, 0, sizeof(*out_shape));
    out_shape->kind = BALL_COLLISION_SHAPE_CONVEX_POLYGON;
    out_shape->offset_m = ball_collision_vec2(0.0, 0.0);
    out_shape->data.polygon.vertex_count = vertex_count;
    for (int i = 0; i < vertex_count; ++i) {
        out_shape->data.polygon.vertices[i] = vertices[i];
    }
    return true;
}

bool ball_rigid_multi_scene_body_is_generated_compound(const BallRigidMultiSceneBodyDescriptor2D* body) {
    return body != NULL && strcmp(body->shape_family, "generated_compound") == 0;
}

bool ball_rigid_multi_scene_body_shape(
    const BallRigidMultiSceneBodyDescriptor2D* body,
    BallCollisionShape2D* out_shape) {
    if (body == NULL || out_shape == NULL) {
        return false;
    }
    if (strcmp(body->shape_family, "box") == 0) {
        return ball_rigid_multi_scene_box_shape(out_shape);
    }
    if (strcmp(body->shape_family, "convex_polygon") == 0) {
        return ball_rigid_multi_scene_polygon_shape(out_shape);
    }
    return false;
}

bool ball_rigid_multi_scene_compound_shape(
    const BallRigidMultiSceneBodyDescriptor2D* body,
    BallCollisionCompoundShape2D* out_shape) {
    BallCollisionMaskDecomposition2D decomposition;
    if (body == NULL ||
        out_shape == NULL ||
        !ball_rigid_multi_scene_body_is_generated_compound(body) ||
        !ball_collision_mask_decompose_named(body->fixture_ref, &decomposition) ||
        !ball_collision_mask_decomposition_to_compound_shape(&decomposition, out_shape)) {
        return false;
    }
    return true;
}
