#include "physics/collision2d/collision_compound_2d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#if defined(BALL_COLLISION2D_USE_CORE_COMPOUND_DESCRIPTOR_OPT_IN)
#include "physics/collision2d/collision_core_adapter_2d.h"
#endif
#include "physics/collision2d/collision_geometry_2d.h"

typedef struct BallCollisionCompoundPartMass2D {
    double area_m2;
    double mass_kg;
    BallCollisionVec2 center_of_mass_m;
    double inertia_about_part_com_kg_m2;
} BallCollisionCompoundPartMass2D;

static const double BALL_COLLISION_COMPOUND_PI = 3.14159265358979323846;

static bool ball_collision_compound_is_finite_vec2(BallCollisionVec2 value) {
    return isfinite(value.x) && isfinite(value.y);
}

static bool ball_collision_compound_append(
    char* buffer,
    size_t buffer_size,
    size_t* offset,
    const char* text) {
    if (buffer == NULL || offset == NULL || text == NULL || *offset >= buffer_size) {
        return false;
    }

    const int written = snprintf(buffer + *offset, buffer_size - *offset, "%s", text);
    if (written < 0 || (size_t)written >= buffer_size - *offset) {
        return false;
    }

    *offset += (size_t)written;
    return true;
}

static bool ball_collision_compound_write_part_summary(
    const BallCollisionShape2D* shape,
    int part_index,
    char* buffer,
    size_t buffer_size) {
    if (shape == NULL || buffer == NULL || buffer_size == 0 || part_index < 0 ||
        !ball_collision_shape_validate(shape)) {
        return false;
    }

    int written = 0;
    switch (shape->kind) {
        case BALL_COLLISION_SHAPE_CIRCLE:
            written = snprintf(
                buffer,
                buffer_size,
                "part[%d]=circle offset=(%.3f,%.3f)m radius=%.3fm",
                part_index,
                shape->offset_m.x,
                shape->offset_m.y,
                shape->data.circle.radius_m);
            break;

        case BALL_COLLISION_SHAPE_BOX:
            written = snprintf(
                buffer,
                buffer_size,
                "part[%d]=box offset=(%.3f,%.3f)m half_extents=(%.3f,%.3f)m",
                part_index,
                shape->offset_m.x,
                shape->offset_m.y,
                shape->data.box.half_width_m,
                shape->data.box.half_height_m);
            break;

        case BALL_COLLISION_SHAPE_CONVEX_POLYGON: {
            BallCollisionVec2 centroid = {0};
            const int count = shape->data.polygon.vertex_count;
            if (!ball_collision_geometry_polygon_centroid(shape->data.polygon.vertices, count, &centroid)) {
                return false;
            }
            written = snprintf(
                buffer,
                buffer_size,
                "part[%d]=convex_polygon offset=(%.3f,%.3f)m vertices=%d area=%.3fm2 centroid=(%.3f,%.3f)m",
                part_index,
                shape->offset_m.x,
                shape->offset_m.y,
                count,
                ball_collision_geometry_polygon_area(shape->data.polygon.vertices, count),
                centroid.x,
                centroid.y);
            break;
        }

        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return false;
    }

    return written >= 0 && (size_t)written < buffer_size;
}

static double ball_collision_compound_polygon_centroid_inertia(
    double mass_kg,
    const BallCollisionVec2* vertices,
    int vertex_count) {
    if (!isfinite(mass_kg) || mass_kg <= 0.0 ||
        vertices == NULL ||
        vertex_count < 3 ||
        vertex_count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
        return 0.0;
    }

    double signed_cross_sum = 0.0;
    double centroid_x_sum = 0.0;
    double centroid_y_sum = 0.0;
    double inertia_sum = 0.0;
    for (int i = 0; i < vertex_count; ++i) {
        const BallCollisionVec2 a = vertices[i];
        const BallCollisionVec2 b = vertices[(i + 1) % vertex_count];
        if (!ball_collision_compound_is_finite_vec2(a) ||
            !ball_collision_compound_is_finite_vec2(b)) {
            return 0.0;
        }

        const double cross = a.x * b.y - b.x * a.y;
        const double term =
            a.x * a.x + a.y * a.y + a.x * b.x + a.y * b.y + b.x * b.x + b.y * b.y;
        if (!isfinite(cross) || !isfinite(term)) {
            return 0.0;
        }

        signed_cross_sum += cross;
        centroid_x_sum += (a.x + b.x) * cross;
        centroid_y_sum += (a.y + b.y) * cross;
        inertia_sum += cross * term;
    }

    const double signed_area = 0.5 * signed_cross_sum;
    if (!isfinite(signed_area) || fabs(signed_area) <= 1.0e-12 || !isfinite(inertia_sum)) {
        return 0.0;
    }

    const double centroid_x = centroid_x_sum / (3.0 * signed_cross_sum);
    const double centroid_y = centroid_y_sum / (3.0 * signed_cross_sum);
    const double inertia_about_origin = mass_kg * fabs(inertia_sum) / (12.0 * fabs(signed_area));
    const double centroid_shift = mass_kg * (centroid_x * centroid_x + centroid_y * centroid_y);
    const double inertia_about_centroid = inertia_about_origin - centroid_shift;
    if (!isfinite(inertia_about_centroid) || inertia_about_centroid <= 0.0) {
        return 0.0;
    }
    return inertia_about_centroid;
}

static bool ball_collision_compound_part_mass_properties(
    const BallCollisionShape2D* shape,
    double density_kg_per_m2,
    BallCollisionCompoundPartMass2D* out_properties) {
    if (out_properties == NULL ||
        !ball_collision_shape_validate(shape) ||
        !isfinite(density_kg_per_m2) ||
        density_kg_per_m2 <= 0.0) {
        return false;
    }

    BallCollisionCompoundPartMass2D properties = {0};
    switch (shape->kind) {
        case BALL_COLLISION_SHAPE_CIRCLE: {
            const double radius = shape->data.circle.radius_m;
            properties.area_m2 = BALL_COLLISION_COMPOUND_PI * radius * radius;
            properties.mass_kg = properties.area_m2 * density_kg_per_m2;
            properties.center_of_mass_m = shape->offset_m;
            properties.inertia_about_part_com_kg_m2 = 0.5 * properties.mass_kg * radius * radius;
            break;
        }

        case BALL_COLLISION_SHAPE_BOX: {
            const double half_width = shape->data.box.half_width_m;
            const double half_height = shape->data.box.half_height_m;
            properties.area_m2 = 4.0 * half_width * half_height;
            properties.mass_kg = properties.area_m2 * density_kg_per_m2;
            properties.center_of_mass_m = shape->offset_m;
            properties.inertia_about_part_com_kg_m2 =
                (properties.mass_kg * (half_width * half_width + half_height * half_height)) / 3.0;
            break;
        }

        case BALL_COLLISION_SHAPE_CONVEX_POLYGON: {
            BallCollisionVec2 local_centroid = {0};
            const int count = shape->data.polygon.vertex_count;
            if (!ball_collision_geometry_polygon_centroid(
                    shape->data.polygon.vertices,
                    count,
                    &local_centroid)) {
                return false;
            }
            properties.area_m2 =
                ball_collision_geometry_polygon_area(shape->data.polygon.vertices, count);
            properties.mass_kg = properties.area_m2 * density_kg_per_m2;
            properties.center_of_mass_m =
                ball_collision_geometry_vec2_add(shape->offset_m, local_centroid);
            properties.inertia_about_part_com_kg_m2 =
                ball_collision_compound_polygon_centroid_inertia(
                    properties.mass_kg,
                    shape->data.polygon.vertices,
                    count);
            break;
        }

        case BALL_COLLISION_SHAPE_INVALID:
        default:
            return false;
    }

    if (!isfinite(properties.area_m2) ||
        properties.area_m2 <= 0.0 ||
        !isfinite(properties.mass_kg) ||
        properties.mass_kg <= 0.0 ||
        !ball_collision_compound_is_finite_vec2(properties.center_of_mass_m) ||
        !isfinite(properties.inertia_about_part_com_kg_m2) ||
        properties.inertia_about_part_com_kg_m2 <= 0.0) {
        return false;
    }

    *out_properties = properties;
    return true;
}

static bool ball_collision_compound_write_part_physical_summary(
    const BallCollisionShape2D* shape,
    int part_index,
    BallCollisionVec2 compound_center_of_mass_m,
    double density_kg_per_m2,
    char* buffer,
    size_t buffer_size) {
    BallCollisionCompoundPartMass2D properties = {0};
    if (shape == NULL ||
        buffer == NULL ||
        buffer_size == 0 ||
        part_index < 0 ||
        !ball_collision_compound_part_mass_properties(shape, density_kg_per_m2, &properties)) {
        return false;
    }

    const BallCollisionVec2 delta =
        ball_collision_geometry_vec2_sub(properties.center_of_mass_m, compound_center_of_mass_m);
    const double inertia_about_compound =
        properties.inertia_about_part_com_kg_m2 +
        properties.mass_kg * ball_collision_geometry_vec2_dot(delta, delta);
    const int written = snprintf(
        buffer,
        buffer_size,
        "part[%d]=%s area=%.3fm2 mass=%.3fkg center=(%.3f,%.3f)m inertia_local=%.3fkg_m2 inertia_about_compound=%.3fkg_m2",
        part_index,
        ball_collision_shape_kind_name(shape->kind),
        properties.area_m2,
        properties.mass_kg,
        properties.center_of_mass_m.x,
        properties.center_of_mass_m.y,
        properties.inertia_about_part_com_kg_m2,
        inertia_about_compound);
    return written >= 0 && (size_t)written < buffer_size;
}

BallCollisionCompoundShape2D ball_collision_compound_shape_zero(void) {
    BallCollisionCompoundShape2D shape = {0};
    return shape;
}

bool ball_collision_compound_shape_init(
    BallCollisionCompoundShape2D* out_shape,
    const BallCollisionShape2D* parts,
    int part_count) {
    if (out_shape == NULL ||
        parts == NULL ||
        part_count <= 0 ||
        part_count > BALL_COLLISION_COMPOUND_MAX_PARTS) {
        return false;
    }

    BallCollisionCompoundShape2D shape = ball_collision_compound_shape_zero();
    shape.part_count = part_count;
    for (int i = 0; i < part_count; ++i) {
        if (!ball_collision_shape_validate(&parts[i])) {
            return false;
        }
        shape.parts[i].shape = parts[i];
    }

    *out_shape = shape;
    return true;
}

bool ball_collision_compound_shape_tumbler_fixture(BallCollisionCompoundShape2D* out_shape) {
    const BallCollisionVec2 nose_vertices[5] = {
        {-0.180, -0.180},
        {0.220, -0.140},
        {0.340, 0.060},
        {0.040, 0.240},
        {-0.220, 0.120},
    };
    BallCollisionShape2D parts[3];
    memset(parts, 0, sizeof(parts));

    parts[0].kind = BALL_COLLISION_SHAPE_CIRCLE;
    parts[0].offset_m = ball_collision_vec2(0.0, 0.0);
    parts[0].data.circle.radius_m = 0.340;

    parts[1].kind = BALL_COLLISION_SHAPE_CONVEX_POLYGON;
    parts[1].offset_m = ball_collision_vec2(0.480, 0.080);
    parts[1].data.polygon.vertex_count = 5;
    for (int i = 0; i < 5; ++i) {
        parts[1].data.polygon.vertices[i] = nose_vertices[i];
    }

    parts[2].kind = BALL_COLLISION_SHAPE_BOX;
    parts[2].offset_m = ball_collision_vec2(-0.420, -0.120);
    parts[2].data.box.half_width_m = 0.220;
    parts[2].data.box.half_height_m = 0.180;

    return ball_collision_compound_shape_init(out_shape, parts, 3);
}

bool ball_collision_compound_shape_validate(const BallCollisionCompoundShape2D* shape) {
    if (shape == NULL ||
        shape->part_count <= 0 ||
        shape->part_count > BALL_COLLISION_COMPOUND_MAX_PARTS) {
        return false;
    }

    for (int i = 0; i < shape->part_count; ++i) {
        if (!ball_collision_shape_validate(&shape->parts[i].shape)) {
            return false;
        }
    }
    return true;
}

bool ball_collision_compound_shape_compute_aabb(
    const BallCollisionCompoundShape2D* shape,
    BallCollisionAabb2D* out_aabb) {
#if defined(BALL_COLLISION2D_USE_CORE_COMPOUND_DESCRIPTOR_OPT_IN)
    return ball_collision_core_adapter_compound_shape_aabb(shape, out_aabb);
#else
    if (!ball_collision_compound_shape_validate(shape) || out_aabb == NULL) {
        return false;
    }

    BallCollisionAabb2D aggregate = {0};
    for (int i = 0; i < shape->part_count; ++i) {
        BallCollisionAabb2D part_aabb = {0};
        if (!ball_collision_shape_aabb(&shape->parts[i].shape, &part_aabb)) {
            return false;
        }

        if (i == 0) {
            aggregate = part_aabb;
        } else {
            if (part_aabb.min_x < aggregate.min_x) {
                aggregate.min_x = part_aabb.min_x;
            }
            if (part_aabb.min_y < aggregate.min_y) {
                aggregate.min_y = part_aabb.min_y;
            }
            if (part_aabb.max_x > aggregate.max_x) {
                aggregate.max_x = part_aabb.max_x;
            }
            if (part_aabb.max_y > aggregate.max_y) {
                aggregate.max_y = part_aabb.max_y;
            }
        }
    }

    if (!ball_collision_aabb_validate(&aggregate)) {
        return false;
    }

    *out_aabb = aggregate;
    return true;
#endif
}

bool ball_collision_compound_shape_compute_mass_properties(
    const BallCollisionCompoundShape2D* shape,
    double density_kg_per_m2,
    BallCollisionCompoundMassProperties2D* out_properties) {
#if defined(BALL_COLLISION2D_USE_CORE_COMPOUND_DESCRIPTOR_OPT_IN)
    return ball_collision_core_adapter_compound_mass_properties(
        shape,
        density_kg_per_m2,
        out_properties);
#else
    if (!ball_collision_compound_shape_validate(shape) ||
        out_properties == NULL ||
        !isfinite(density_kg_per_m2) ||
        density_kg_per_m2 <= 0.0) {
        return false;
    }

    BallCollisionCompoundPartMass2D part_properties[BALL_COLLISION_COMPOUND_MAX_PARTS] = {0};
    double total_area = 0.0;
    double total_mass = 0.0;
    BallCollisionVec2 weighted_center = ball_collision_vec2(0.0, 0.0);
    for (int i = 0; i < shape->part_count; ++i) {
        if (!ball_collision_compound_part_mass_properties(
                &shape->parts[i].shape,
                density_kg_per_m2,
                &part_properties[i])) {
            return false;
        }

        total_area += part_properties[i].area_m2;
        total_mass += part_properties[i].mass_kg;
        weighted_center.x += part_properties[i].center_of_mass_m.x * part_properties[i].mass_kg;
        weighted_center.y += part_properties[i].center_of_mass_m.y * part_properties[i].mass_kg;
    }

    if (!isfinite(total_area) || total_area <= 0.0 ||
        !isfinite(total_mass) || total_mass <= 0.0) {
        return false;
    }

    const BallCollisionVec2 center_of_mass =
        ball_collision_vec2(weighted_center.x / total_mass, weighted_center.y / total_mass);
    if (!ball_collision_compound_is_finite_vec2(center_of_mass)) {
        return false;
    }

    double inertia = 0.0;
    for (int i = 0; i < shape->part_count; ++i) {
        const BallCollisionVec2 delta =
            ball_collision_geometry_vec2_sub(part_properties[i].center_of_mass_m, center_of_mass);
        inertia +=
            part_properties[i].inertia_about_part_com_kg_m2 +
            part_properties[i].mass_kg * ball_collision_geometry_vec2_dot(delta, delta);
    }
    if (!isfinite(inertia) || inertia <= 0.0) {
        return false;
    }

    BallCollisionAabb2D aabb = {0};
    if (!ball_collision_compound_shape_compute_aabb(shape, &aabb)) {
        return false;
    }

    BallCollisionCompoundMassProperties2D properties = {0};
    properties.density_kg_per_m2 = density_kg_per_m2;
    properties.total_area_m2 = total_area;
    properties.total_mass_kg = total_mass;
    properties.center_of_mass_m = center_of_mass;
    properties.inertia_kg_m2 = inertia;
    properties.inverse_mass = 1.0 / total_mass;
    properties.inverse_inertia = 1.0 / inertia;
    properties.local_aabb = aabb;
    *out_properties = properties;
    return true;
#endif
}

bool ball_collision_compound_shape_write_summary(
    const BallCollisionCompoundShape2D* shape,
    char* buffer,
    size_t buffer_size) {
    if (!ball_collision_compound_shape_validate(shape) || buffer == NULL || buffer_size == 0) {
        return false;
    }

    size_t offset = 0;
    int written = snprintf(buffer, buffer_size, "compound_shape parts=%d", shape->part_count);
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }
    offset = (size_t)written;

    for (int i = 0; i < shape->part_count; ++i) {
        char part_summary[256];
        if (!ball_collision_compound_write_part_summary(
                &shape->parts[i].shape,
                i,
                part_summary,
                sizeof(part_summary)) ||
            !ball_collision_compound_append(buffer, buffer_size, &offset, "\n") ||
            !ball_collision_compound_append(buffer, buffer_size, &offset, part_summary)) {
            return false;
        }
    }

    return true;
}

bool ball_collision_compound_shape_write_physical_summary(
    const BallCollisionCompoundShape2D* shape,
    double density_kg_per_m2,
    char* buffer,
    size_t buffer_size) {
    if (!ball_collision_compound_shape_validate(shape) || buffer == NULL || buffer_size == 0) {
        return false;
    }

    BallCollisionCompoundMassProperties2D properties = {0};
    if (!ball_collision_compound_shape_compute_mass_properties(shape, density_kg_per_m2, &properties)) {
        return false;
    }

    size_t offset = 0;
    int written = snprintf(
        buffer,
        buffer_size,
        "compound_physical density=%.3fkg_per_m2 parts=%d area=%.3fm2 mass=%.3fkg center_of_mass=(%.3f,%.3f)m inertia=%.3fkg_m2 inv_mass=%.3f inv_inertia=%.3f\n"
        "aabb min=(%.3f,%.3f)m max=(%.3f,%.3f)m size=(%.3f,%.3f)m",
        properties.density_kg_per_m2,
        shape->part_count,
        properties.total_area_m2,
        properties.total_mass_kg,
        properties.center_of_mass_m.x,
        properties.center_of_mass_m.y,
        properties.inertia_kg_m2,
        properties.inverse_mass,
        properties.inverse_inertia,
        properties.local_aabb.min_x,
        properties.local_aabb.min_y,
        properties.local_aabb.max_x,
        properties.local_aabb.max_y,
        ball_collision_aabb_width(&properties.local_aabb),
        ball_collision_aabb_height(&properties.local_aabb));
    if (written < 0 || (size_t)written >= buffer_size) {
        return false;
    }
    offset = (size_t)written;

    for (int i = 0; i < shape->part_count; ++i) {
        char part_summary[256];
        if (!ball_collision_compound_write_part_physical_summary(
                &shape->parts[i].shape,
                i,
                properties.center_of_mass_m,
                density_kg_per_m2,
                part_summary,
                sizeof(part_summary)) ||
            !ball_collision_compound_append(buffer, buffer_size, &offset, "\n") ||
            !ball_collision_compound_append(buffer, buffer_size, &offset, part_summary)) {
            return false;
        }
    }

    return true;
}
