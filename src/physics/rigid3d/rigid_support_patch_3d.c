#include "physics/rigid3d/rigid_support_patch_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct SupportPoint2D {
    double x;
    double y;
} SupportPoint2D;

static double cross2(
    SupportPoint2D origin,
    SupportPoint2D a,
    SupportPoint2D b) {
    return (a.x - origin.x) * (b.y - origin.y) -
        (a.y - origin.y) * (b.x - origin.x);
}

static double distance_squared2(SupportPoint2D a, SupportPoint2D b) {
    const double x = a.x - b.x;
    const double y = a.y - b.y;
    return x * x + y * y;
}

static void sort_points(SupportPoint2D* points, size_t count) {
    for (size_t index = 1u; index < count; ++index) {
        const SupportPoint2D value = points[index];
        size_t cursor = index;
        while (cursor > 0u &&
               (points[cursor - 1u].x > value.x ||
                (points[cursor - 1u].x == value.x &&
                 points[cursor - 1u].y > value.y))) {
            points[cursor] = points[cursor - 1u];
            --cursor;
        }
        points[cursor] = value;
    }
}

static size_t convex_hull(
    const SupportPoint2D* points,
    size_t count,
    double cross_epsilon_m2,
    SupportPoint2D* hull) {
    if (count < 3u) {
        for (size_t index = 0u; index < count; ++index) hull[index] = points[index];
        return count;
    }
    size_t hull_count = 0u;
    for (size_t index = 0u; index < count; ++index) {
        while (hull_count >= 2u &&
               cross2(hull[hull_count - 2u], hull[hull_count - 1u], points[index]) <=
                   cross_epsilon_m2) {
            --hull_count;
        }
        hull[hull_count++] = points[index];
    }
    const size_t lower_count = hull_count;
    for (size_t index = count - 1u; index > 0u; --index) {
        while (hull_count > lower_count &&
               cross2(hull[hull_count - 2u], hull[hull_count - 1u],
                      points[index - 1u]) <= cross_epsilon_m2) {
            --hull_count;
        }
        hull[hull_count++] = points[index - 1u];
    }
    if (hull_count > 1u) --hull_count;
    return hull_count;
}

static double hull_area(const SupportPoint2D* hull, size_t count) {
    double twice_area = 0.0;
    for (size_t index = 0u; index < count; ++index) {
        const SupportPoint2D next = hull[(index + 1u) % count];
        twice_area += hull[index].x * next.y - hull[index].y * next.x;
    }
    return fabs(twice_area) * 0.5;
}

static bool center_inside_hull(
    const SupportPoint2D* hull,
    size_t count,
    SupportPoint2D center,
    double tolerance_m,
    double* out_margin_m) {
    double minimum_margin = DBL_MAX;
    for (size_t index = 0u; index < count; ++index) {
        const SupportPoint2D a = hull[index];
        const SupportPoint2D b = hull[(index + 1u) % count];
        const double edge_x = b.x - a.x;
        const double edge_y = b.y - a.y;
        const double edge_length = hypot(edge_x, edge_y);
        if (!(edge_length > 0.0)) return false;
        const double signed_distance =
            (edge_x * (center.y - a.y) - edge_y * (center.x - a.x)) /
            edge_length;
        minimum_margin = fmin(minimum_margin, signed_distance);
        if (signed_distance < -tolerance_m) {
            if (out_margin_m != NULL) *out_margin_m = minimum_margin;
            return false;
        }
    }
    if (out_margin_m != NULL) *out_margin_m = minimum_margin;
    return true;
}

bool ball_rigid3d_support_points_analyze(
    const BallCollisionVec3* points_m,
    size_t point_count,
    BallCollisionVec3 support_normal,
    BallCollisionVec3 body_center_m,
    double point_epsilon_m,
    double minimum_area_m2,
    double containment_tolerance_m,
    BallRigid3DSupportPatch* out_patch) {
    if (points_m == NULL || out_patch == NULL || point_count < 1u ||
        point_count > 1024u ||
        !isfinite(body_center_m.x) || !isfinite(body_center_m.y) ||
        !isfinite(body_center_m.z) || !isfinite(point_epsilon_m) ||
        point_epsilon_m <= 0.0 || !isfinite(minimum_area_m2) ||
        minimum_area_m2 <= 0.0 || !isfinite(containment_tolerance_m) ||
        containment_tolerance_m < 0.0) return false;

    BallCollisionVec3 normal;
    if (!ball_collision_geometry_vec3_normalize(
            support_normal, &normal)) return false;
    const BallCollisionVec3 reference = fabs(normal.x) < 0.80
        ? (BallCollisionVec3){1.0, 0.0, 0.0}
        : (BallCollisionVec3){0.0, 0.0, 1.0};
    BallCollisionVec3 tangent_u;
    if (!ball_collision_geometry_vec3_normalize(
            ball_collision_geometry_vec3_cross(reference, normal),
            &tangent_u)) return false;
    const BallCollisionVec3 tangent_v =
        ball_collision_geometry_vec3_cross(normal, tangent_u);

    SupportPoint2D* points = calloc(point_count, sizeof(*points));
    SupportPoint2D* hull = calloc(point_count * 2u, sizeof(*hull));
    if (points == NULL || hull == NULL) {
        free(points);
        free(hull);
        return false;
    }
    size_t unique_count = 0u;
    const double epsilon_squared = point_epsilon_m * point_epsilon_m;
    for (size_t index = 0u; index < point_count; ++index) {
        const BallCollisionVec3 point = points_m[index];
        if (!isfinite(point.x) || !isfinite(point.y) || !isfinite(point.z)) {
            free(points);
            free(hull);
            return false;
        }
        const SupportPoint2D projected = {
            ball_collision_geometry_vec3_dot(point, tangent_u),
            ball_collision_geometry_vec3_dot(point, tangent_v),
        };
        bool duplicate = false;
        for (size_t previous = 0u; previous < unique_count; ++previous) {
            if (distance_squared2(projected, points[previous]) <= epsilon_squared) {
                duplicate = true;
                break;
            }
        }
        if (!duplicate) points[unique_count++] = projected;
    }
    sort_points(points, unique_count);

    const size_t hull_count = convex_hull(
        points, unique_count, epsilon_squared, hull);
    const double area_m2 = hull_count >= 3u ? hull_area(hull, hull_count) : 0.0;
    const bool non_collinear = hull_count >= 3u && area_m2 >= minimum_area_m2;
    const SupportPoint2D center = {
        ball_collision_geometry_vec3_dot(body_center_m, tangent_u),
        ball_collision_geometry_vec3_dot(body_center_m, tangent_v),
    };
    double center_margin_m = 0.0;
    const bool center_inside = non_collinear && center_inside_hull(
        hull, hull_count, center, containment_tolerance_m, &center_margin_m);

    *out_patch = (BallRigid3DSupportPatch){
        .point_count = point_count,
        .unique_point_count = unique_count,
        .hull_point_count = hull_count,
        .projected_area_m2 = area_m2,
        .center_margin_m = center_margin_m,
        .non_collinear = non_collinear,
        .center_inside = center_inside,
    };
    free(points);
    free(hull);
    return true;
}

bool ball_rigid3d_support_patch_analyze(
    const BallConvexSupportManifold3D* manifold,
    BallCollisionVec3 body_center_m,
    double point_epsilon_m,
    double minimum_area_m2,
    double containment_tolerance_m,
    BallRigid3DSupportPatch* out_patch) {
    if (manifold == NULL || manifold->point_count < 1 ||
        manifold->point_count > BALL_CONVEX_MANIFOLD_3D_MAX_POINTS) return false;
    BallCollisionVec3 points[BALL_CONVEX_MANIFOLD_3D_MAX_POINTS];
    for (int index = 0; index < manifold->point_count; ++index)
        points[index] = manifold->points[index].point_m;
    return ball_rigid3d_support_points_analyze(
        points, (size_t)manifold->point_count,
        manifold->normal_from_a_to_b, body_center_m, point_epsilon_m,
        minimum_area_m2, containment_tolerance_m, out_patch);
}

static BallCollisionVec3 quat_rotate_support(
    BallCollisionQuat3D q, BallCollisionVec3 value) {
    const BallCollisionVec3 axis = {q.x, q.y, q.z};
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(axis, value);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(axis, uv);
    return ball_collision_geometry_vec3_add(value,
        ball_collision_geometry_vec3_add(
            ball_collision_geometry_vec3_scale(uv, 2.0 * q.w),
            ball_collision_geometry_vec3_scale(uuv, 2.0)));
}

static BallCollisionVec3 compound_vertex_world(
    const BallRigid3DCompoundBody* body,
    const BallCollisionCompoundChild3D* child,
    BallCollisionVec3 vertex) {
    const BallCollisionVec3 child_vertex = ball_collision_geometry_vec3_add(
        ball_collision_geometry_vec3_sub(
            child->local_position_m,
            body->compound->local_center_of_mass_m),
        quat_rotate_support(child->local_orientation, vertex));
    return ball_collision_geometry_vec3_add(body->body.position_m,
        quat_rotate_support(body->body.orientation, child_vertex));
}

bool ball_rigid3d_compound_supporting_face_patch(
    const BallRigid3DCompoundBody* body,
    BallCollisionVec3 support_normal_up,
    double plane_tolerance_m,
    double point_epsilon_m,
    double minimum_area_m2,
    double containment_tolerance_m,
    BallRigid3DSupportPatch* out_patch) {
    if (body == NULL || body->compound == NULL || out_patch == NULL ||
        body->compound->children == NULL || body->compound->child_count == 0 ||
        !isfinite(plane_tolerance_m) || plane_tolerance_m < 0.0)
        return false;
    BallCollisionVec3 up;
    if (!ball_collision_geometry_vec3_normalize(support_normal_up, &up)) return false;
    size_t capacity = 0;
    for (size_t child_index = 0; child_index < body->compound->child_count; ++child_index) {
        const BallCollisionConvexAsset3D* asset =
            body->compound->children[child_index].asset;
        if (asset == NULL || asset->local_vertices == NULL || asset->vertex_count == 0 ||
            capacity > SIZE_MAX - asset->vertex_count) return false;
        capacity += asset->vertex_count;
    }
    BallCollisionVec3* candidates = calloc(capacity, sizeof(*candidates));
    if (candidates == NULL) return false;
    double minimum_projection = DBL_MAX;
    for (size_t child_index = 0; child_index < body->compound->child_count; ++child_index) {
        const BallCollisionCompoundChild3D* child =
            &body->compound->children[child_index];
        for (size_t vertex_index = 0; vertex_index < child->asset->vertex_count;
             ++vertex_index) {
            const BallCollisionVec3 world = compound_vertex_world(
                body, child, child->asset->local_vertices[vertex_index]);
            minimum_projection = fmin(minimum_projection,
                ball_collision_geometry_vec3_dot(world, up));
        }
    }
    size_t candidate_count = 0;
    const double epsilon_squared = point_epsilon_m * point_epsilon_m;
    for (size_t child_index = 0; child_index < body->compound->child_count; ++child_index) {
        const BallCollisionCompoundChild3D* child =
            &body->compound->children[child_index];
        for (size_t vertex_index = 0; vertex_index < child->asset->vertex_count;
             ++vertex_index) {
            const BallCollisionVec3 world = compound_vertex_world(
                body, child, child->asset->local_vertices[vertex_index]);
            if (ball_collision_geometry_vec3_dot(world, up) >
                    minimum_projection + plane_tolerance_m) continue;
            bool duplicate = false;
            for (size_t i = 0; i < candidate_count; ++i)
                if (ball_collision_geometry_vec3_dot(
                        ball_collision_geometry_vec3_sub(world, candidates[i]),
                        ball_collision_geometry_vec3_sub(world, candidates[i])) <=
                        epsilon_squared) {
                    duplicate = true;
                    break;
                }
            if (!duplicate) candidates[candidate_count++] = world;
        }
    }
    const bool analyzed = candidate_count > 0u &&
        ball_rigid3d_support_points_analyze(
            candidates, candidate_count, up, body->body.position_m,
            point_epsilon_m, minimum_area_m2, containment_tolerance_m,
            out_patch);
    free(candidates);
    if (!analyzed) return false;
    out_patch->supporting_face_derived = true;
    return true;
}

bool ball_rigid3d_compound_supporting_face_manifold(
    const BallRigid3DCompoundBody* body,
    BallCollisionVec3 support_normal_up,
    BallCollisionVec3 normal_from_a_to_b,
    double plane_tolerance_m,
    double penetration_depth_m,
    BallConvexSupportManifold3D* out_manifold,
    BallRigid3DSupportPatch* out_patch) {
    if (body == NULL || body->compound == NULL || out_manifold == NULL ||
        out_patch == NULL || !isfinite(plane_tolerance_m) ||
        plane_tolerance_m < 0.0 || !isfinite(penetration_depth_m) ||
        penetration_depth_m < 0.0) return false;
    BallCollisionVec3 up;
    BallCollisionVec3 normal;
    if (!ball_collision_geometry_vec3_normalize(support_normal_up, &up) ||
        !ball_collision_geometry_vec3_normalize(normal_from_a_to_b, &normal))
        return false;
    size_t capacity = 0;
    for (size_t child_index = 0; child_index < body->compound->child_count;
         ++child_index)
        capacity += body->compound->children[child_index].asset->vertex_count;
    BallCollisionVec3* candidates = calloc(capacity, sizeof(*candidates));
    if (candidates == NULL) return false;
    double minimum_projection = DBL_MAX;
    for (size_t child_index = 0; child_index < body->compound->child_count;
         ++child_index) {
        const BallCollisionCompoundChild3D* child =
            &body->compound->children[child_index];
        for (size_t vertex_index = 0; vertex_index < child->asset->vertex_count;
             ++vertex_index) {
            const BallCollisionVec3 world = compound_vertex_world(
                body, child, child->asset->local_vertices[vertex_index]);
            minimum_projection = fmin(minimum_projection,
                ball_collision_geometry_vec3_dot(world, up));
        }
    }
    size_t candidate_count = 0;
    for (size_t child_index = 0; child_index < body->compound->child_count;
         ++child_index) {
        const BallCollisionCompoundChild3D* child =
            &body->compound->children[child_index];
        for (size_t vertex_index = 0; vertex_index < child->asset->vertex_count;
             ++vertex_index) {
            const BallCollisionVec3 world = compound_vertex_world(
                body, child, child->asset->local_vertices[vertex_index]);
            if (ball_collision_geometry_vec3_dot(world, up) <=
                    minimum_projection + plane_tolerance_m)
                candidates[candidate_count++] = world;
        }
    }
    BallRigid3DSupportPatch full_patch;
    if (candidate_count < 3u || !ball_rigid3d_support_points_analyze(
            candidates, candidate_count, up, body->body.position_m,
            1.0e-5, 1.0e-4, 0.008, &full_patch) ||
        !full_patch.non_collinear || !full_patch.center_inside) {
        free(candidates);
        return false;
    }
    const BallCollisionVec3 reference = fabs(up.x) < 0.80
        ? ball_collision_vec3(1.0, 0.0, 0.0)
        : ball_collision_vec3(0.0, 0.0, 1.0);
    BallCollisionVec3 tangent_u;
    if (!ball_collision_geometry_vec3_normalize(
            ball_collision_geometry_vec3_cross(reference, up), &tangent_u)) {
        free(candidates);
        return false;
    }
    const BallCollisionVec3 tangent_v =
        ball_collision_geometry_vec3_cross(up, tangent_u);
    const BallCollisionVec3 directions[4] = {
        ball_collision_geometry_vec3_add(tangent_u, tangent_v),
        ball_collision_geometry_vec3_sub(tangent_u, tangent_v),
        ball_collision_geometry_vec3_sub(tangent_v, tangent_u),
        ball_collision_geometry_vec3_scale(
            ball_collision_geometry_vec3_add(tangent_u, tangent_v), -1.0),
    };
    BallCollisionVec3 selected[4];
    size_t selected_count = 0;
    for (size_t direction = 0; direction < 4u; ++direction) {
        size_t best = 0u;
        double best_projection = -DBL_MAX;
        for (size_t candidate = 0; candidate < candidate_count; ++candidate) {
            const double projection = ball_collision_geometry_vec3_dot(
                candidates[candidate], directions[direction]);
            if (projection > best_projection) {
                best_projection = projection;
                best = candidate;
            }
        }
        bool duplicate = false;
        for (size_t existing = 0; existing < selected_count; ++existing)
            if (ball_collision_geometry_vec3_length(
                    ball_collision_geometry_vec3_sub(
                        selected[existing], candidates[best])) <= 1.0e-5)
                duplicate = true;
        if (!duplicate) selected[selected_count++] = candidates[best];
    }
    free(candidates);
    BallRigid3DSupportPatch selected_patch;
    if (selected_count < 3u || !ball_rigid3d_support_points_analyze(
            selected, selected_count, up, body->body.position_m,
            1.0e-5, 1.0e-4, 0.008, &selected_patch) ||
        !selected_patch.non_collinear || !selected_patch.center_inside)
        return false;
    BallConvexSupportManifold3D manifold = {
        .point_count = (int)selected_count,
        .normal_from_a_to_b = normal,
        .feature_kind = BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK,
        .reference_face_index = -1,
        .incident_face_index = -1,
    };
    for (size_t index = 0; index < selected_count; ++index) {
        manifold.points[index] = (BallConvexManifoldPoint3D){
            .point_m = selected[index],
            .penetration_depth_m = penetration_depth_m,
            .feature_id = 0xf3800000u + (unsigned int)index,
        };
        manifold.points_m[index] = selected[index];
    }
    selected_patch.supporting_face_derived = true;
    *out_manifold = manifold;
    *out_patch = selected_patch;
    return true;
}
