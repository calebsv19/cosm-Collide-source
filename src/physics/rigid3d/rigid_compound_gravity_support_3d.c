#include "physics/rigid3d/rigid_compound_gravity_support_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct GravityPoint {
    BallCollisionVec3 world;
    double u, v;
    unsigned int feature_id;
} GravityPoint;

static BallCollisionVec3 quat_rotate(
    BallCollisionQuat3D q, BallCollisionVec3 value) {
    const BallCollisionVec3 axis = {q.x, q.y, q.z};
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(axis, value);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(axis, uv);
    return ball_collision_geometry_vec3_add(value,
        ball_collision_geometry_vec3_add(
            ball_collision_geometry_vec3_scale(uv, 2.0 * q.w),
            ball_collision_geometry_vec3_scale(uuv, 2.0)));
}

static BallCollisionVec3 vertex_world(
    const BallRigid3DCompoundBody* body,
    const BallCollisionCompoundChild3D* child,
    BallCollisionVec3 vertex) {
    const BallCollisionVec3 child_vertex = ball_collision_geometry_vec3_add(
        ball_collision_geometry_vec3_sub(
            child->local_position_m, body->compound->local_center_of_mass_m),
        quat_rotate(child->local_orientation, vertex));
    return ball_collision_geometry_vec3_add(
        body->body.position_m,
        quat_rotate(body->body.orientation, child_vertex));
}

static double cross2(GravityPoint origin, GravityPoint a, GravityPoint b) {
    return (a.u - origin.u) * (b.v - origin.v) -
        (a.v - origin.v) * (b.u - origin.u);
}

static void sort_points(GravityPoint* points, size_t count) {
    for (size_t index = 1u; index < count; ++index) {
        const GravityPoint value = points[index];
        size_t cursor = index;
        while (cursor > 0u &&
               (points[cursor - 1u].u > value.u ||
                (points[cursor - 1u].u == value.u &&
                 (points[cursor - 1u].v > value.v ||
                  (points[cursor - 1u].v == value.v &&
                   points[cursor - 1u].feature_id > value.feature_id))))) {
            points[cursor] = points[cursor - 1u];
            --cursor;
        }
        points[cursor] = value;
    }
}

static size_t convex_hull(
    const GravityPoint* points, size_t count, GravityPoint* hull) {
    if (count < 3u) {
        for (size_t i = 0u; i < count; ++i) hull[i] = points[i];
        return count;
    }
    size_t hull_count = 0u;
    for (size_t i = 0u; i < count; ++i) {
        while (hull_count >= 2u &&
               cross2(hull[hull_count - 2u], hull[hull_count - 1u], points[i]) <=
                   1.0e-10)
            --hull_count;
        hull[hull_count++] = points[i];
    }
    const size_t lower_count = hull_count;
    for (size_t i = count - 1u; i > 0u; --i) {
        while (hull_count > lower_count &&
               cross2(hull[hull_count - 2u], hull[hull_count - 1u],
                      points[i - 1u]) <= 1.0e-10)
            --hull_count;
        hull[hull_count++] = points[i - 1u];
    }
    if (hull_count > 1u) --hull_count;
    return hull_count;
}

static double point_segment_distance_squared(
    double u, double v, GravityPoint a, GravityPoint b, double* out_t) {
    const double du = b.u - a.u;
    const double dv = b.v - a.v;
    const double length_squared = du * du + dv * dv;
    if (!(length_squared > 0.0)) {
        const double x = u - a.u, y = v - a.v;
        if (out_t != NULL) *out_t = 0.0;
        return x * x + y * y;
    }
    const double t = fmax(0.0, fmin(1.0,
        ((u - a.u) * du + (v - a.v) * dv) / length_squared));
    if (out_t != NULL) *out_t = t;
    const double x = u - (a.u + t * du);
    const double y = v - (a.v + t * dv);
    return x * x + y * y;
}

static bool collect_lowest_points(
    const BallRigid3DCompoundBody* body,
    BallCollisionVec3 up,
    BallCollisionVec3 tangent_u,
    BallCollisionVec3 tangent_v,
    double plane_tolerance_m,
    GravityPoint** out_points,
    size_t* out_count) {
    size_t capacity = 0u;
    for (size_t child_index = 0u; child_index < body->compound->child_count;
         ++child_index) {
        const BallCollisionConvexAsset3D* asset =
            body->compound->children[child_index].asset;
        if (asset == NULL || asset->local_vertices == NULL ||
            asset->vertex_count == 0u || asset->vertex_count > 1024u ||
            child_index > 4095u || capacity > SIZE_MAX - asset->vertex_count)
            return false;
        capacity += asset->vertex_count;
    }
    GravityPoint* all = calloc(capacity, sizeof(*all));
    if (all == NULL) return false;
    double minimum_projection = DBL_MAX;
    size_t cursor = 0u;
    for (size_t child_index = 0u; child_index < body->compound->child_count;
         ++child_index) {
        const BallCollisionCompoundChild3D* child =
            &body->compound->children[child_index];
        for (size_t vertex_index = 0u; vertex_index < child->asset->vertex_count;
             ++vertex_index) {
            const BallCollisionVec3 world = vertex_world(
                body, child, child->asset->local_vertices[vertex_index]);
            all[cursor++] = (GravityPoint){
                .world = world,
                .u = ball_collision_geometry_vec3_dot(world, tangent_u),
                .v = ball_collision_geometry_vec3_dot(world, tangent_v),
                .feature_id = 0xf3900000u +
                    (unsigned int)(child_index * 1024u + vertex_index),
            };
            minimum_projection = fmin(minimum_projection,
                ball_collision_geometry_vec3_dot(world, up));
        }
    }
    size_t count = 0u;
    for (size_t i = 0u; i < capacity; ++i) {
        if (ball_collision_geometry_vec3_dot(all[i].world, up) >
            minimum_projection + plane_tolerance_m) continue;
        bool duplicate = false;
        for (size_t j = 0u; j < count; ++j) {
            const double du = all[i].u - all[j].u;
            const double dv = all[i].v - all[j].v;
            if (du * du + dv * dv <= 1.0e-10) {
                duplicate = true;
                break;
            }
        }
        if (!duplicate) all[count++] = all[i];
    }
    *out_points = all;
    *out_count = count;
    return count > 0u;
}

bool ball_rigid3d_compound_gravity_boundary_manifold(
    const BallRigid3DCompoundBody* body,
    BallCollisionVec3 support_normal_up,
    BallCollisionVec3 normal_from_a_to_b,
    double plane_tolerance_m,
    double penetration_depth_m,
    BallConvexSupportManifold3D* out_manifold,
    BallRigid3DCompoundGravitySupportResult* out_result) {
    if (body == NULL || body->compound == NULL || out_manifold == NULL ||
        out_result == NULL || body->compound->children == NULL ||
        body->compound->child_count == 0u || !isfinite(plane_tolerance_m) ||
        plane_tolerance_m < 0.0 || !isfinite(penetration_depth_m) ||
        penetration_depth_m < 0.0) return false;
    memset(out_result, 0, sizeof(*out_result));
    BallCollisionVec3 up, normal;
    if (!ball_collision_geometry_vec3_normalize(support_normal_up, &up) ||
        !ball_collision_geometry_vec3_normalize(normal_from_a_to_b, &normal))
        return false;
    const BallCollisionVec3 reference = fabs(up.x) < 0.80
        ? ball_collision_vec3(1.0, 0.0, 0.0)
        : ball_collision_vec3(0.0, 0.0, 1.0);
    BallCollisionVec3 tangent_u;
    if (!ball_collision_geometry_vec3_normalize(
            ball_collision_geometry_vec3_cross(reference, up), &tangent_u))
        return false;
    const BallCollisionVec3 tangent_v =
        ball_collision_geometry_vec3_cross(up, tangent_u);
    GravityPoint* points = NULL;
    size_t point_count = 0u;
    if (!collect_lowest_points(body, up, tangent_u, tangent_v,
            plane_tolerance_m, &points, &point_count)) {
        free(points);
        return false;
    }
    BallCollisionVec3* world_points = calloc(point_count, sizeof(*world_points));
    GravityPoint* hull = calloc(point_count * 2u, sizeof(*hull));
    if (world_points == NULL || hull == NULL) {
        free(world_points);
        free(hull);
        free(points);
        return false;
    }
    for (size_t i = 0u; i < point_count; ++i) world_points[i] = points[i].world;
    BallRigid3DSupportPatch patch;
    const bool analyzed = ball_rigid3d_support_points_analyze(
        world_points, point_count, up, body->body.position_m,
        1.0e-5, 1.0e-4, 0.008, &patch);
    free(world_points);
    if (!analyzed || (patch.non_collinear && patch.center_inside)) {
        free(hull);
        free(points);
        return false;
    }
    sort_points(points, point_count);
    const size_t hull_count = convex_hull(points, point_count, hull);
    if (hull_count == 0u) {
        free(hull);
        free(points);
        return false;
    }
    GravityPoint selected = hull[0];
    BallRigid3DCompoundGravitySupportMode mode =
        BALL_RIGID3D_COMPOUND_GRAVITY_SUPPORT_POINT;
    if (hull_count >= 2u) {
        const double center_u = ball_collision_geometry_vec3_dot(
            body->body.position_m, tangent_u);
        const double center_v = ball_collision_geometry_vec3_dot(
            body->body.position_m, tangent_v);
        size_t best_edge = 0u;
        double best_t = 0.0;
        double best_distance_squared = DBL_MAX;
        const size_t edge_count = hull_count >= 3u ? hull_count : 1u;
        for (size_t i = 0u; i < edge_count; ++i) {
            const size_t next = hull_count >= 3u ? (i + 1u) % hull_count : 1u;
            double edge_t = 0.0;
            const double distance_squared = point_segment_distance_squared(
                center_u, center_v, hull[i], hull[next], &edge_t);
            if (distance_squared < best_distance_squared) {
                best_distance_squared = distance_squared;
                best_edge = i;
                best_t = edge_t;
            }
        }
        const size_t next = hull_count >= 3u
            ? (best_edge + 1u) % hull_count : 1u;
        const GravityPoint a = hull[best_edge];
        const GravityPoint b = hull[next];
        selected.world = ball_collision_geometry_vec3_add(
            a.world, ball_collision_geometry_vec3_scale(
                ball_collision_geometry_vec3_sub(b.world, a.world), best_t));
        selected.u = a.u + (b.u - a.u) * best_t;
        selected.v = a.v + (b.v - a.v) * best_t;
        const unsigned int low = a.feature_id < b.feature_id
            ? a.feature_id : b.feature_id;
        const unsigned int high = a.feature_id < b.feature_id
            ? b.feature_id : a.feature_id;
        selected.feature_id = 0xf3a00000u ^
            ((low & 0xffffu) << 8u) ^ (high & 0xffffu);
        mode = BALL_RIGID3D_COMPOUND_GRAVITY_SUPPORT_EDGE;
    }
    BallConvexSupportManifold3D manifold = {
        .point_count = 1,
        .normal_from_a_to_b = normal,
        .feature_kind = BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK,
        .reference_face_index = -1,
        .incident_face_index = -1,
    };
    manifold.points[0] = (BallConvexManifoldPoint3D){
        .point_m = selected.world,
        .penetration_depth_m = penetration_depth_m,
        .feature_id = selected.feature_id,
    };
    manifold.points_m[0] = selected.world;
    out_result->mode = mode;
    out_result->candidate_count = point_count;
    out_result->hull_point_count = hull_count;
    out_result->source_patch = patch;
    *out_manifold = manifold;
    free(hull);
    free(points);
    return true;
}
