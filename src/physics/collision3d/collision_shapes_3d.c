#include "physics/collision3d/collision_shapes_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stddef.h>

static bool collision3d_finite(double value) {
    return isfinite(value);
}

static bool collision3d_vec3_finite(BallCollisionVec3 value) {
    return collision3d_finite(value.x) && collision3d_finite(value.y) && collision3d_finite(value.z);
}

BallCollisionVec3 ball_collision_vec3(double x, double y, double z) {
    return (BallCollisionVec3){x, y, z};
}

BallCollisionQuat3D ball_collision_quat3d_identity(void) {
    return (BallCollisionQuat3D){1.0, 0.0, 0.0, 0.0};
}

BallCollisionShape3D ball_collision_shape_3d_sphere(double radius_m) {
    BallCollisionShape3D shape = {0};
    shape.kind = BALL_COLLISION_SHAPE_3D_SPHERE;
    shape.data.sphere.radius_m = radius_m;
    return shape;
}

BallCollisionShape3D ball_collision_shape_3d_box(BallCollisionVec3 half_extents_m) {
    BallCollisionShape3D shape = {0};
    shape.kind = BALL_COLLISION_SHAPE_3D_BOX;
    shape.data.box.half_extents_m = half_extents_m;
    return shape;
}

BallCollisionShape3D ball_collision_shape_3d_plane(BallCollisionVec3 normal, double offset_m) {
    BallCollisionShape3D shape = {0};
    shape.kind = BALL_COLLISION_SHAPE_3D_PLANE;
    if (!ball_collision_geometry_vec3_normalize(normal, &shape.data.plane.normal)) {
        shape.data.plane.normal = ball_collision_vec3(0.0, 1.0, 0.0);
    }
    shape.data.plane.offset_m = offset_m;
    return shape;
}

const char* ball_collision_shape_kind_3d_name(BallCollisionShapeKind3D kind) {
    switch (kind) {
        case BALL_COLLISION_SHAPE_3D_SPHERE:
            return "sphere";
        case BALL_COLLISION_SHAPE_3D_BOX:
            return "box";
        case BALL_COLLISION_SHAPE_3D_PLANE:
            return "plane";
        case BALL_COLLISION_SHAPE_3D_INVALID:
        default:
            return "invalid";
    }
}

bool ball_collision_shape_3d_validate(const BallCollisionShape3D* shape) {
    if (shape == NULL || !collision3d_vec3_finite(shape->offset_m)) {
        return false;
    }
    switch (shape->kind) {
        case BALL_COLLISION_SHAPE_3D_SPHERE:
            return collision3d_finite(shape->data.sphere.radius_m) && shape->data.sphere.radius_m > 0.0;
        case BALL_COLLISION_SHAPE_3D_BOX:
            return collision3d_vec3_finite(shape->data.box.half_extents_m) &&
                shape->data.box.half_extents_m.x > 0.0 &&
                shape->data.box.half_extents_m.y > 0.0 &&
                shape->data.box.half_extents_m.z > 0.0;
        case BALL_COLLISION_SHAPE_3D_PLANE: {
            const double normal_length = ball_collision_geometry_vec3_length(shape->data.plane.normal);
            return collision3d_vec3_finite(shape->data.plane.normal) &&
                collision3d_finite(shape->data.plane.offset_m) &&
                normal_length > 0.999 &&
                normal_length < 1.001;
        }
        case BALL_COLLISION_SHAPE_3D_INVALID:
        default:
            return false;
    }
}

bool ball_collision_shape_3d_aabb(const BallCollisionShape3D* shape, BallCollisionAabb3D* out_aabb) {
    if (!ball_collision_shape_3d_validate(shape) || out_aabb == NULL) {
        return false;
    }
    if (shape->kind == BALL_COLLISION_SHAPE_3D_SPHERE) {
        const double r = shape->data.sphere.radius_m;
        out_aabb->min_m = ball_collision_vec3(shape->offset_m.x - r, shape->offset_m.y - r, shape->offset_m.z - r);
        out_aabb->max_m = ball_collision_vec3(shape->offset_m.x + r, shape->offset_m.y + r, shape->offset_m.z + r);
        return true;
    }
    if (shape->kind == BALL_COLLISION_SHAPE_3D_BOX) {
        const BallCollisionVec3 h = shape->data.box.half_extents_m;
        out_aabb->min_m = ball_collision_vec3(shape->offset_m.x - h.x, shape->offset_m.y - h.y, shape->offset_m.z - h.z);
        out_aabb->max_m = ball_collision_vec3(shape->offset_m.x + h.x, shape->offset_m.y + h.y, shape->offset_m.z + h.z);
        return true;
    }
    return false;
}

bool ball_collision_aabb_3d_validate(const BallCollisionAabb3D* aabb) {
    return aabb != NULL &&
        collision3d_vec3_finite(aabb->min_m) &&
        collision3d_vec3_finite(aabb->max_m) &&
        aabb->max_m.x >= aabb->min_m.x &&
        aabb->max_m.y >= aabb->min_m.y &&
        aabb->max_m.z >= aabb->min_m.z;
}
