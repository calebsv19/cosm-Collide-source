#include "physics/rigid3d/rigid_imported_compound_pair_evidence_3d.h"

#include "physics/collision3d/collision_convex_penetration_3d.h"

#include <float.h>
#include <math.h>

static BallCollisionVec3 rotate(
    BallCollisionQuat3D orientation, BallCollisionVec3 value) {
    const BallCollisionVec3 u = {
        orientation.x, orientation.y, orientation.z};
    const BallCollisionVec3 uv =
        ball_collision_geometry_vec3_cross(u, value);
    const BallCollisionVec3 uuv =
        ball_collision_geometry_vec3_cross(u, uv);
    return ball_collision_geometry_vec3_add(value,
        ball_collision_geometry_vec3_add(
            ball_collision_geometry_vec3_scale(uv, 2.0 * orientation.w),
            ball_collision_geometry_vec3_scale(uuv, 2.0)));
}

static void include_point(BallCollisionAabb3D* aabb, BallCollisionVec3 point) {
    aabb->min_m.x = fmin(aabb->min_m.x, point.x);
    aabb->min_m.y = fmin(aabb->min_m.y, point.y);
    aabb->min_m.z = fmin(aabb->min_m.z, point.z);
    aabb->max_m.x = fmax(aabb->max_m.x, point.x);
    aabb->max_m.y = fmax(aabb->max_m.y, point.y);
    aabb->max_m.z = fmax(aabb->max_m.z, point.z);
}

static bool body_aabb(
    const BallRigid3DCompoundBody* body, BallCollisionAabb3D* out_aabb) {
    if (!ball_rigid3d_compound_body_validate(body) || out_aabb == NULL)
        return false;
    BallCollisionAabb3D aabb = {
        .min_m = {DBL_MAX, DBL_MAX, DBL_MAX},
        .max_m = {-DBL_MAX, -DBL_MAX, -DBL_MAX}};
    for (size_t child = 0; child < body->compound->child_count; ++child) {
        BallGjkShape3D shape;
        if (!ball_rigid3d_compound_body_child_shape(body, child, &shape) ||
            shape.kind != BALL_GJK_SHAPE_3D_CONVEX_ASSET)
            return false;
        const BallCollisionConvexAsset3D* asset = shape.data.convex_asset;
        for (size_t vertex = 0; vertex < asset->vertex_count; ++vertex)
            include_point(&aabb, ball_collision_geometry_vec3_add(
                shape.position_m,
                rotate(shape.orientation, asset->local_vertices[vertex])));
    }
    *out_aabb = aabb;
    return true;
}

bool ball_rigid3d_imported_compound_body_support_clearance(
    const BallRigid3DCompoundBody* body,
    BallCollisionVec3 support_up,
    double support_plane_offset_m,
    double* out_clearance_m) {
    BallCollisionVec3 up;
    if (out_clearance_m == NULL || !isfinite(support_plane_offset_m) ||
        !ball_collision_geometry_vec3_normalize(support_up, &up) ||
        !ball_rigid3d_compound_body_validate(body))
        return false;
    double minimum = DBL_MAX;
    for (size_t child = 0; child < body->compound->child_count; ++child) {
        BallGjkShape3D shape;
        if (!ball_rigid3d_compound_body_child_shape(body, child, &shape) ||
            shape.kind != BALL_GJK_SHAPE_3D_CONVEX_ASSET)
            return false;
        const BallCollisionConvexAsset3D* asset = shape.data.convex_asset;
        for (size_t vertex = 0; vertex < asset->vertex_count; ++vertex) {
            const BallCollisionVec3 world = ball_collision_geometry_vec3_add(
                shape.position_m,
                rotate(shape.orientation, asset->local_vertices[vertex]));
            minimum = fmin(minimum,
                ball_collision_geometry_vec3_dot(world, up));
        }
    }
    *out_clearance_m = minimum - support_plane_offset_m;
    return true;
}

bool ball_rigid3d_imported_compound_body_floor_clearance(
    const BallRigid3DCompoundBody* body,
    double floor_top_m,
    double* out_clearance_m) {
    return ball_rigid3d_imported_compound_body_support_clearance(
        body, (BallCollisionVec3){0.0, 1.0, 0.0}, floor_top_m,
        out_clearance_m);
}

static double axis_gap(double a_min, double a_max, double b_min, double b_max) {
    if (a_max < b_min) return b_min - a_max;
    if (b_max < a_min) return a_min - b_max;
    return 0.0;
}

bool ball_rigid3d_imported_compound_pair_frame_evidence_with_support(
    const BallRigid3DCompoundBody* body_a,
    const BallRigid3DCompoundBody* body_b,
    BallCollisionVec3 support_up,
    double support_plane_offset_m,
    double clearance_tolerance_m,
    BallRigid3DImportedCompoundPairFrameEvidence* out_evidence) {
    BallCollisionVec3 up;
    if (out_evidence == NULL || !isfinite(support_plane_offset_m) ||
        !ball_collision_geometry_vec3_normalize(support_up, &up) ||
        !(clearance_tolerance_m >= 0.0))
        return false;
    BallRigid3DImportedCompoundPairFrameEvidence result = {0};
    result.deepest_overlapping_child_a = SIZE_MAX;
    result.deepest_overlapping_child_b = SIZE_MAX;
    if (!body_aabb(body_a, &result.world_aabb[0]) ||
        !body_aabb(body_b, &result.world_aabb[1]))
        return false;
    for (int i = 0; i < 2; ++i) {
        const BallRigid3DCompoundBody* body = i == 0 ? body_a : body_b;
        if (!ball_rigid3d_imported_compound_body_support_clearance(
                body, up, support_plane_offset_m,
                &result.floor_clearance_m[i]))
            return false;
        result.floor_clear[i] =
            result.floor_clearance_m[i] > clearance_tolerance_m;
        result.maximum_floor_penetration_m = fmax(
            result.maximum_floor_penetration_m,
            fmax(0.0, -result.floor_clearance_m[i]));
    }
    result.aabb_axis_gap_m[0] = axis_gap(
        result.world_aabb[0].min_m.x, result.world_aabb[0].max_m.x,
        result.world_aabb[1].min_m.x, result.world_aabb[1].max_m.x);
    result.aabb_axis_gap_m[1] = axis_gap(
        result.world_aabb[0].min_m.y, result.world_aabb[0].max_m.y,
        result.world_aabb[1].min_m.y, result.world_aabb[1].max_m.y);
    result.aabb_axis_gap_m[2] = axis_gap(
        result.world_aabb[0].min_m.z, result.world_aabb[0].max_m.z,
        result.world_aabb[1].min_m.z, result.world_aabb[1].max_m.z);
    for (size_t a = 0; a < body_a->compound->child_count; ++a) {
        BallGjkShape3D shape_a;
        if (!ball_rigid3d_compound_body_child_shape(body_a, a, &shape_a))
            return false;
        for (size_t b = 0; b < body_b->compound->child_count; ++b) {
            BallGjkShape3D shape_b;
            BallGjkResult3D gjk;
            if (!ball_rigid3d_compound_body_child_shape(body_b, b, &shape_b) ||
                !ball_gjk_intersect_3d(&shape_a, &shape_b, 0, &gjk))
                return false;
            ++result.exact_child_pairs_tested;
            if (gjk.kind == BALL_GJK_INTERSECTION_3D_TOUCHING)
                ++result.exact_touching_child_pairs;
            else if (gjk.kind == BALL_GJK_INTERSECTION_3D_OVERLAP) {
                ++result.exact_overlapping_child_pairs;
                BallConvexPenetrationResult3D penetration;
                if (!ball_convex_penetration_3d(
                        &shape_a, &shape_b, 0, &penetration) ||
                    penetration.kind != BALL_CONVEX_PENETRATION_3D_OVERLAP)
                    return false;
                if (penetration.penetration_depth_m >
                        result.maximum_body_penetration_m) {
                    result.maximum_body_penetration_m =
                        penetration.penetration_depth_m;
                    result.deepest_overlapping_child_a = a;
                    result.deepest_overlapping_child_b = b;
                    result.deepest_body_normal_from_a_to_b =
                        penetration.normal_from_a_to_b;
                }
            } else if (gjk.kind != BALL_GJK_INTERSECTION_3D_SEPARATED)
                return false;
        }
    }
    result.exact_pair_separated =
        result.exact_touching_child_pairs == 0 &&
        result.exact_overlapping_child_pairs == 0;
    *out_evidence = result;
    return true;
}

bool ball_rigid3d_imported_compound_pair_frame_evidence(
    const BallRigid3DCompoundBody* body_a,
    const BallRigid3DCompoundBody* body_b,
    double floor_top_m,
    double clearance_tolerance_m,
    BallRigid3DImportedCompoundPairFrameEvidence* out_evidence) {
    return ball_rigid3d_imported_compound_pair_frame_evidence_with_support(
        body_a, body_b, (BallCollisionVec3){0.0, 1.0, 0.0}, floor_top_m,
        clearance_tolerance_m, out_evidence);
}
