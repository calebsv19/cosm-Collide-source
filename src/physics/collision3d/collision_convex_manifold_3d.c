#include "physics/collision3d/collision_convex_manifold_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <float.h>
#include <limits.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

enum {
    BALL_CONVEX_MANIFOLD_3D_MAX_CLIP_POINTS = 256,
    BALL_CONVEX_MANIFOLD_3D_MAX_ASSET_FACE_VERTICES = 128,
    BALL_CONVEX_MANIFOLD_3D_MAX_EDGES = 384
};

static const double BALL_CONVEX_MANIFOLD_3D_EPSILON = 1.0e-8;
/* A penetration normal is a face contact only when it is numerically the face
 * normal. A looser angular cone can relabel a uniquely limiting edge-cross SAT
 * axis as a face and generate an unrelated clipped polygon/lever arm. */
static const double BALL_CONVEX_MANIFOLD_3D_FACE_ALIGNMENT = 1.0 - 1.0e-7;
static const double BALL_CONVEX_MANIFOLD_3D_POINT_MERGE_M = 1.0e-6;

typedef struct BallConvexFacePolygon3D {
    int face_index;
    int vertex_count;
    BallCollisionVec3 normal;
    BallCollisionVec3 vertices[BALL_CONVEX_MANIFOLD_3D_MAX_ASSET_FACE_VERTICES];
} BallConvexFacePolygon3D;

typedef struct BallConvexEdgeSegment3D {
    int first_vertex_index;
    int second_vertex_index;
    BallCollisionVec3 a_m;
    BallCollisionVec3 b_m;
} BallConvexEdgeSegment3D;

typedef struct BallConvexClipCandidate3D {
    BallCollisionVec3 point_m;
    double penetration_depth_m;
    int source_order;
} BallConvexClipCandidate3D;

static bool finite_vec3(BallCollisionVec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static BallCollisionVec3 negate(BallCollisionVec3 v) {
    return ball_collision_geometry_vec3_scale(v, -1.0);
}

static bool quat_normalize(BallCollisionQuat3D q, BallCollisionQuat3D* out) {
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (out == NULL || !isfinite(length) || length <= BALL_CONVEX_MANIFOLD_3D_EPSILON) return false;
    *out = (BallCollisionQuat3D){q.w/length, q.x/length, q.y/length, q.z/length};
    return true;
}

static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = ball_collision_vec3(q.x, q.y, q.z);
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u, uv);
    return ball_collision_geometry_vec3_add(v, ball_collision_geometry_vec3_add(
        ball_collision_geometry_vec3_scale(uv, 2.0*q.w),
        ball_collision_geometry_vec3_scale(uuv, 2.0)));
}

static BallCollisionVec3 world_point(const BallGjkShape3D* shape, BallCollisionQuat3D q, BallCollisionVec3 local) {
    return ball_collision_geometry_vec3_add(shape->position_m, rotate(q, local));
}

static int shape_face_count(const BallGjkShape3D* shape) {
    if (shape->kind == BALL_GJK_SHAPE_3D_TRIANGLE) return 2;
    if (shape->kind == BALL_GJK_SHAPE_3D_BOX) return 6;
    if (shape->kind == BALL_GJK_SHAPE_3D_HULL) return shape->data.hull->face_count;
    if (shape->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET &&
        shape->data.convex_asset->face_count <= INT_MAX)
        return (int)shape->data.convex_asset->face_count;
    return 0;
}

static bool box_local_vertex(BallCollisionVec3 h, int index, BallCollisionVec3* out) {
    if (out == NULL || index < 0 || index >= 8) return false;
    *out = ball_collision_vec3(
        (index == 1 || index == 2 || index == 5 || index == 6) ? h.x : -h.x,
        (index == 2 || index == 3 || index == 6 || index == 7) ? h.y : -h.y,
        index >= 4 ? h.z : -h.z);
    return true;
}

typedef struct AssetFacePoint {
    BallCollisionVec3 local;
    double u, v;
} AssetFacePoint;

static double face_turn(AssetFacePoint a, AssetFacePoint b, AssetFacePoint c) {
    return (b.u-a.u)*(c.v-a.v) - (b.v-a.v)*(c.u-a.u);
}

/* Imported convex assets retain source triangles. A triangle diagonal is not
 * a physical face boundary: clipping against just one triangle invents an
 * asymmetric support patch and torque even for centered stacked boxes.
 * Reconstruct the bounded convex polygon on the selected supporting plane.
 * Keep source topology/bytes intact; this is derived contact geometry only. */
static int asset_face_polygon(const BallCollisionConvexAsset3D* asset,
    int face_index, BallCollisionVec3* vertices, int* count) {
    const BallCollisionConvexAssetFace3D* face = &asset->faces[face_index];
    const BallCollisionVec3 n = face->outward_normal;
    const BallCollisionVec3 origin = asset->local_vertices[face->vertex_indices[0]];
    BallCollisionVec3 u;
    const BallCollisionVec3 reference = fabs(n.x)<0.8
        ? ball_collision_vec3(1,0,0) : ball_collision_vec3(0,1,0);
    if (!ball_collision_geometry_vec3_normalize(
            ball_collision_geometry_vec3_cross(reference,n), &u)) return false;
    const BallCollisionVec3 v = ball_collision_geometry_vec3_cross(n,u);
    if (asset->vertex_count > SIZE_MAX/(3*sizeof(AssetFacePoint))) return false;
    AssetFacePoint* storage = calloc(3*asset->vertex_count,sizeof(*storage));
    if (!storage) return false;
    AssetFacePoint* points=storage;
    AssetFacePoint* hull=storage+asset->vertex_count;
    size_t length=0;
    for (size_t i=0;i<asset->vertex_count;++i) {
        BallCollisionVec3 delta=ball_collision_geometry_vec3_sub(asset->local_vertices[i],origin);
        if (fabs(ball_collision_geometry_vec3_dot(n,delta)) > BALL_CONVEX_MANIFOLD_3D_EPSILON) continue;
        AssetFacePoint p={asset->local_vertices[i],
            ball_collision_geometry_vec3_dot(u,delta),ball_collision_geometry_vec3_dot(v,delta)};
        size_t j=length++;
        while (j>0 && (points[j-1].u>p.u || (points[j-1].u==p.u && points[j-1].v>p.v))) {
            points[j]=points[j-1];--j;
        }
        points[j]=p;
    }
    size_t h=0;
    for (size_t i=0;i<length;++i) {
        while (h>=2 && face_turn(hull[h-2],hull[h-1],points[i])<=1e-14) --h;
        hull[h++]=points[i];
    }
    const size_t lower=h;
    if (length>=3) {
        for (size_t i=length-1;i>0;--i) {
            while (h>lower && face_turn(hull[h-2],hull[h-1],points[i-1])<=1e-14) --h;
            hull[h++]=points[i-1];
        }
        --h;
    }
    const bool ok=h>=3 && h<=BALL_CONVEX_MANIFOLD_3D_MAX_ASSET_FACE_VERTICES;
    if (ok) {
        for (size_t i=0;i<h;++i) vertices[i]=hull[i].local;
        *count=(int)h;
    }
    free(storage);
    return ok ? 1 : h>BALL_CONVEX_MANIFOLD_3D_MAX_ASSET_FACE_VERTICES ? 2 : 0;
}

static bool shape_face_polygon(const BallGjkShape3D* shape, int face_index, BallConvexFacePolygon3D* out) {
    static const int box_faces[6][4] = {
        {0,3,2,1}, {4,5,6,7}, {0,4,7,3},
        {1,2,6,5}, {0,1,5,4}, {3,7,6,2}
    };
    BallCollisionQuat3D q;
    BallConvexFacePolygon3D face = {0};
    if (shape == NULL || out == NULL || !ball_gjk_shape_3d_validate(shape) ||
        !quat_normalize(shape->orientation, &q) || face_index < 0 || face_index >= shape_face_count(shape)) return false;
    face.face_index = face_index;
    if (shape->kind == BALL_GJK_SHAPE_3D_TRIANGLE) {
        face.vertex_count=3;
        for(int i=0;i<3;i++)face.vertices[i]=shape->data.triangle_vertices_m[face_index?2-i:i];
        BallCollisionVec3 n=ball_collision_geometry_vec3_cross(ball_collision_geometry_vec3_sub(face.vertices[1],face.vertices[0]),ball_collision_geometry_vec3_sub(face.vertices[2],face.vertices[0]));
        double length=ball_collision_geometry_vec3_length(n);if(!isfinite(length)||length<=0)return false;
        face.normal=ball_collision_geometry_vec3_scale(n,1/length);
    } else if (shape->kind == BALL_GJK_SHAPE_3D_BOX) {
        BallCollisionVec3 local[4];
        face.vertex_count = 4;
        for (int i = 0; i < 4; ++i) {
            if (!box_local_vertex(shape->data.box_half_extents_m, box_faces[face_index][i], &local[i])) return false;
            face.vertices[i] = world_point(shape, q, local[i]);
        }
        BallCollisionVec3 local_normal = ball_collision_vec3(0.0, 0.0, 0.0);
        if (face_index == 0) local_normal.z = -1.0;
        else if (face_index == 1) local_normal.z = 1.0;
        else if (face_index == 2) local_normal.x = -1.0;
        else if (face_index == 3) local_normal.x = 1.0;
        else if (face_index == 4) local_normal.y = -1.0;
        else local_normal.y = 1.0;
        face.normal = rotate(q, local_normal);
    } else if (shape->kind == BALL_GJK_SHAPE_3D_HULL) {
        const BallCollisionConvexHullFace3D* source = &shape->data.hull->faces[face_index];
        face.vertex_count = source->vertex_count;
        face.normal = rotate(q, source->outward_normal);
        for (int i = 0; i < source->vertex_count; ++i) {
            face.vertices[i] = world_point(shape, q,
                shape->data.hull->local_vertices[source->vertex_indices[i]]);
        }
    } else if (shape->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET) {
        const BallCollisionConvexAssetFace3D* source =
            &shape->data.convex_asset->faces[face_index];
        face.normal = rotate(q, source->outward_normal);
        BallCollisionVec3 local[BALL_CONVEX_MANIFOLD_3D_MAX_ASSET_FACE_VERTICES];
        const int polygon=asset_face_polygon(shape->data.convex_asset,face_index,local,&face.vertex_count);
        if (!polygon) return false;
        if (polygon==2) {
            /* Outside the compact asset-face profile, retain the legacy route.
             * Qualified 128-vertex assets always fit the full polygon above. */
            face.vertex_count=3;
            for (int i=0;i<3;++i)
                local[i]=shape->data.convex_asset->local_vertices[source->vertex_indices[i]];
        }
        for (int i=0;i<face.vertex_count;++i)
            face.vertices[i]=world_point(shape,q,local[i]);
    } else return false;
    *out = face;
    return true;
}

static bool find_face(const BallGjkShape3D* shape, BallCollisionVec3 direction, bool most_aligned,
    BallConvexFacePolygon3D* out, double* out_alignment) {
    if(shape->kind==BALL_GJK_SHAPE_3D_CONVEX_ASSET){
        BallCollisionQuat3D q;
        if(!quat_normalize(shape->orientation,&q))return false;
        double best=most_aligned?-DBL_MAX:DBL_MAX;int best_index=-1;
        const BallCollisionConvexAsset3D *asset=shape->data.convex_asset;
        if(asset->face_count>INT_MAX)return false;
        for(size_t i=0;i<asset->face_count;i++){
            double alignment=ball_collision_geometry_vec3_dot(rotate(q,asset->faces[i].outward_normal),direction);
            if((most_aligned&&alignment>best)||(!most_aligned&&alignment<best)){best=alignment;best_index=(int)i;}
        }
        if(best_index<0||!shape_face_polygon(shape,best_index,out))return false;
        if(out_alignment)*out_alignment=best;return true;
    }
    const int count = shape_face_count(shape);
    double best = most_aligned ? -DBL_MAX : DBL_MAX;
    int best_index = -1;
    for (int i = 0; i < count; ++i) {
        BallConvexFacePolygon3D face;
        if (!shape_face_polygon(shape, i, &face)) return false;
        const double alignment = ball_collision_geometry_vec3_dot(face.normal, direction);
        if ((most_aligned && alignment > best) || (!most_aligned && alignment < best)) {
            best = alignment;
            best_index = i;
        }
    }
    if (best_index < 0 || !shape_face_polygon(shape, best_index, out)) return false;
    if (out_alignment != NULL) *out_alignment = best;
    return true;
}

static int clip_polygon_against_side(const BallCollisionVec3* input, int input_count,
    BallCollisionVec3 plane_point, BallCollisionVec3 inward_normal, BallCollisionVec3* output) {
    int output_count = 0;
    if (input == NULL || output == NULL || input_count <= 0) return 0;
    BallCollisionVec3 previous = input[input_count - 1];
    double previous_distance = ball_collision_geometry_vec3_dot(
        inward_normal, ball_collision_geometry_vec3_sub(previous, plane_point));
    bool previous_inside = previous_distance >= -BALL_CONVEX_MANIFOLD_3D_EPSILON;
    for (int i = 0; i < input_count; ++i) {
        const BallCollisionVec3 current = input[i];
        const double current_distance = ball_collision_geometry_vec3_dot(
            inward_normal, ball_collision_geometry_vec3_sub(current, plane_point));
        const bool current_inside = current_distance >= -BALL_CONVEX_MANIFOLD_3D_EPSILON;
        if (current_inside != previous_inside) {
            const double denominator = previous_distance - current_distance;
            if (fabs(denominator) > BALL_CONVEX_MANIFOLD_3D_EPSILON) {
                if(output_count==BALL_CONVEX_MANIFOLD_3D_MAX_CLIP_POINTS)return -1;
                const double t = previous_distance / denominator;
                output[output_count++] = ball_collision_geometry_vec3_add(previous,
                    ball_collision_geometry_vec3_scale(
                        ball_collision_geometry_vec3_sub(current, previous), t));
            }
        }
        if (current_inside) {
            if(output_count==BALL_CONVEX_MANIFOLD_3D_MAX_CLIP_POINTS)return -1;
            output[output_count++] = current;
        }
        previous = current;
        previous_distance = current_distance;
        previous_inside = current_inside;
    }
    return output_count;
}

static bool add_manifold_point(BallConvexSupportManifold3D* manifold,
    BallCollisionVec3 point, double depth, unsigned int feature_id) {
    if (manifold == NULL || manifold->point_count >= BALL_CONVEX_MANIFOLD_3D_MAX_POINTS ||
        !finite_vec3(point) || !isfinite(depth) || depth < -BALL_CONVEX_MANIFOLD_3D_EPSILON || feature_id == 0) return false;
    for (int i = 0; i < manifold->point_count; ++i) {
        if (ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(
                manifold->points[i].point_m, point)) <= BALL_CONVEX_MANIFOLD_3D_POINT_MERGE_M) return true;
    }
    const int index = manifold->point_count++;
    manifold->points[index] = (BallConvexManifoldPoint3D){point, fmax(0.0, depth), feature_id};
    manifold->points_m[index] = point;
    return true;
}

static double point_distance_squared(BallCollisionVec3 a, BallCollisionVec3 b) {
    const BallCollisionVec3 d = ball_collision_geometry_vec3_sub(a, b);
    return ball_collision_geometry_vec3_dot(d, d);
}

static double candidate_quad_area(const BallConvexClipCandidate3D* candidates,
    const int indices[4], BallCollisionVec3 normal) {
    BallCollisionVec3 axis = fabs(normal.x) < 0.8 ?
        ball_collision_vec3(1.0, 0.0, 0.0) : ball_collision_vec3(0.0, 1.0, 0.0);
    BallCollisionVec3 u = ball_collision_geometry_vec3_cross(normal, axis);
    BallCollisionVec3 v;
    if (!ball_collision_geometry_vec3_normalize(u, &u)) return 0.0;
    v = ball_collision_geometry_vec3_cross(normal, u);
    typedef struct CandidatePoint2D { double x, y, angle; } CandidatePoint2D;
    CandidatePoint2D points[4];
    double center_x = 0.0, center_y = 0.0;
    for (int i = 0; i < 4; ++i) {
        points[i].x = ball_collision_geometry_vec3_dot(
            candidates[indices[i]].point_m, u);
        points[i].y = ball_collision_geometry_vec3_dot(
            candidates[indices[i]].point_m, v);
        center_x += points[i].x;
        center_y += points[i].y;
    }
    center_x *= 0.25;
    center_y *= 0.25;
    for (int i = 0; i < 4; ++i)
        points[i].angle = atan2(points[i].y - center_y, points[i].x - center_x);
    for (int i = 1; i < 4; ++i) {
        const CandidatePoint2D key = points[i];
        int j = i - 1;
        while (j >= 0 && points[j].angle > key.angle) {
            points[j + 1] = points[j];
            --j;
        }
        points[j + 1] = key;
    }
    double twice_area = 0.0;
    for (int i = 0; i < 4; ++i) {
        const int next = (i + 1) % 4;
        twice_area += points[i].x * points[next].y -
            points[i].y * points[next].x;
    }
    return 0.5 * fabs(twice_area);
}

#include "physics/collision3d/collision_convex_large_patch_3d.inc"

static int select_reduced_candidates(const BallConvexClipCandidate3D* candidates,
    int count, BallCollisionVec3 normal, int selected[4]) {
    int selected_count = 0;
    if (count <= 0) return 0;
    if (count <= BALL_CONVEX_MANIFOLD_3D_MAX_POINTS) {
        for (int i = 0; i < count; ++i) selected[selected_count++] = i;
    } else if(count>24){
        selected_count=select_large_patch(candidates,count,normal,selected);
    } else {
        double best_area = -1.0;
        double best_depth = -1.0;
        for (int a = 0; a < count - 3; ++a)
            for (int b = a + 1; b < count - 2; ++b)
                for (int c = b + 1; c < count - 1; ++c)
                    for (int d = c + 1; d < count; ++d) {
                        const int indices[4] = {a, b, c, d};
                        const double area = candidate_quad_area(candidates,
                            indices, normal);
                        const double depth =
                            candidates[a].penetration_depth_m +
                            candidates[b].penetration_depth_m +
                            candidates[c].penetration_depth_m +
                            candidates[d].penetration_depth_m;
                        if (area > best_area + BALL_CONVEX_MANIFOLD_3D_EPSILON ||
                            (fabs(area - best_area) <=
                                BALL_CONVEX_MANIFOLD_3D_EPSILON &&
                             depth > best_depth)) {
                            best_area = area;
                            best_depth = depth;
                            memcpy(selected, indices, sizeof(indices));
                        }
                    }
        selected_count = BALL_CONVEX_MANIFOLD_3D_MAX_POINTS;
    }
    for (int i = 0; i < selected_count; ++i) {
        for (int j = i + 1; j < selected_count; ++j) {
            if (candidates[selected[j]].source_order < candidates[selected[i]].source_order) {
                const int swap = selected[i]; selected[i] = selected[j]; selected[j] = swap;
            }
        }
    }
    return selected_count;
}

/* A vertex against a flat face has a unique tangential witness on the
 * incident shape. Averaging arbitrary support vertices invents a lever arm.
 * Retain that witness only when its normal projection is inside the actual
 * reference polygon; edge/edge and curved cases keep their own builders. */
static bool build_support_face_point(const BallConvexFacePolygon3D *face,
    BallCollisionVec3 reference_normal, BallCollisionVec3 incident,
    BallConvexManifoldFeatureKind3D kind, BallConvexSupportManifold3D *out) {
    if (ball_collision_geometry_vec3_dot(face->normal,reference_normal) < 1.0-1e-10)
        return false;
    const double separation=ball_collision_geometry_vec3_dot(reference_normal,
        ball_collision_geometry_vec3_sub(incident,face->vertices[0]));
    if (!isfinite(separation) || separation>BALL_CONVEX_MANIFOLD_3D_EPSILON)
        return false;
    const BallCollisionVec3 projected=ball_collision_geometry_vec3_sub(incident,
        ball_collision_geometry_vec3_scale(reference_normal,separation));
    for (int i=0;i<face->vertex_count;i++) {
        BallCollisionVec3 inward=ball_collision_geometry_vec3_cross(reference_normal,
            ball_collision_geometry_vec3_sub(face->vertices[(i+1)%face->vertex_count],face->vertices[i]));
        if (!ball_collision_geometry_vec3_normalize(inward,&inward) ||
            ball_collision_geometry_vec3_dot(inward,ball_collision_geometry_vec3_sub(projected,face->vertices[i])) < -BALL_CONVEX_MANIFOLD_3D_EPSILON)
            return false;
    }
    out->feature_kind=kind;
    out->reference_face_index=face->face_index;
    out->incident_face_index=-1;
    return add_manifold_point(out,ball_collision_geometry_vec3_scale(
        ball_collision_geometry_vec3_add(projected,incident),.5),fmax(0,-separation),
        ((unsigned int)kind<<28)|((unsigned int)(face->face_index&0xff)<<16)|0xff01u);
}

static bool build_face_manifold(const BallGjkShape3D* reference_shape,
    const BallGjkShape3D* incident_shape, const BallConvexFacePolygon3D* reference_face,
    BallCollisionVec3 reference_normal, BallConvexManifoldFeatureKind3D feature_kind,
    BallConvexSupportManifold3D* manifold, bool *capacity_refused) {
    if(capacity_refused)*capacity_refused=false;
    BallConvexFacePolygon3D incident_face;
    BallCollisionVec3 buffers[2][BALL_CONVEX_MANIFOLD_3D_MAX_CLIP_POINTS];
    BallConvexClipCandidate3D candidates[BALL_CONVEX_MANIFOLD_3D_MAX_CLIP_POINTS];
    int candidate_count = 0;
    (void)reference_shape;
    if (!find_face(incident_shape, reference_normal, false, &incident_face, NULL)) return false;
    int count = incident_face.vertex_count;
    memcpy(buffers[0], incident_face.vertices, (size_t)count * sizeof(buffers[0][0]));
    int source_buffer = 0;
    for (int edge_index = 0; edge_index < reference_face->vertex_count; ++edge_index) {
        const BallCollisionVec3 a = reference_face->vertices[edge_index];
        const BallCollisionVec3 b = reference_face->vertices[(edge_index + 1) % reference_face->vertex_count];
        BallCollisionVec3 inward = ball_collision_geometry_vec3_cross(
            reference_normal, ball_collision_geometry_vec3_sub(b, a));
        if (!ball_collision_geometry_vec3_normalize(inward, &inward)) return false;
        count = clip_polygon_against_side(buffers[source_buffer], count, a, inward, buffers[1 - source_buffer]);
        source_buffer = 1 - source_buffer;
        if (count < 0) {if(capacity_refused)*capacity_refused=true;return false;}
        if (count == 0) return false;
    }
    const BallCollisionVec3 plane_point = reference_face->vertices[0];
    for (int i = 0; i < count; ++i) {
        const double separation = ball_collision_geometry_vec3_dot(reference_normal,
            ball_collision_geometry_vec3_sub(buffers[source_buffer][i], plane_point));
        if (separation <= BALL_CONVEX_MANIFOLD_3D_EPSILON &&
            candidate_count < BALL_CONVEX_MANIFOLD_3D_MAX_CLIP_POINTS) {
            const double depth = fmax(0.0, -separation);
            const BallCollisionVec3 midpoint = ball_collision_geometry_vec3_sub(
                buffers[source_buffer][i], ball_collision_geometry_vec3_scale(reference_normal, 0.5 * separation));
            bool duplicate = false;
            for (int j = 0; j < candidate_count; ++j)
                if (point_distance_squared(candidates[j].point_m, midpoint) <=
                    BALL_CONVEX_MANIFOLD_3D_POINT_MERGE_M * BALL_CONVEX_MANIFOLD_3D_POINT_MERGE_M) duplicate = true;
            if (!duplicate) candidates[candidate_count++] = (BallConvexClipCandidate3D){midpoint, depth, i};
        }
    }
    if (candidate_count == 0) return false;
    int selected[4];
    const int selected_count = select_reduced_candidates(candidates,
        candidate_count, reference_normal, selected);
    manifold->feature_kind = feature_kind;
    manifold->reference_face_index = reference_face->face_index;
    manifold->incident_face_index = incident_face.face_index;
    const bool large=reference_face->vertex_count>8||incident_face.vertex_count>8;
    if(large&&(reference_face->face_index>511||incident_face.face_index>511)){
        if(capacity_refused)*capacity_refused=true;return false;
    }
    const unsigned int feature_base = ((unsigned int)feature_kind << 28) |
        (large ? (1u<<27)|((unsigned int)reference_face->face_index<<18)|
                 ((unsigned int)incident_face.face_index<<9) :
         ((unsigned int)(reference_face->face_index & 0xff)<<16)|
         ((unsigned int)(incident_face.face_index & 0xff)<<8));
    for (int i = 0; i < selected_count; ++i) {
        const BallConvexClipCandidate3D* candidate = &candidates[selected[i]];
        if (!add_manifold_point(manifold, candidate->point_m, candidate->penetration_depth_m,
            feature_base | (unsigned int)(candidate->source_order + 1))) return false;
    }
    return manifold->point_count > 0;
}

static int collect_edges(const BallGjkShape3D* shape, BallConvexEdgeSegment3D* edges) {
    static const int box_edge_indices[12][2] = {
        {0,1},{1,2},{2,3},{3,0},{4,5},{5,6},{6,7},{7,4},{0,4},{1,5},{2,6},{3,7}
    };
    BallCollisionQuat3D q;
    int count = 0;
    if (shape == NULL || edges == NULL || !quat_normalize(shape->orientation, &q)) return 0;
    if (shape->kind == BALL_GJK_SHAPE_3D_BOX) {
        for (int i = 0; i < 12; ++i) {
            BallCollisionVec3 a, b;
            if (!box_local_vertex(shape->data.box_half_extents_m, box_edge_indices[i][0], &a) ||
                !box_local_vertex(shape->data.box_half_extents_m, box_edge_indices[i][1], &b)) return 0;
            edges[count++] = (BallConvexEdgeSegment3D){box_edge_indices[i][0], box_edge_indices[i][1],
                world_point(shape, q, a), world_point(shape, q, b)};
        }
    } else if (shape->kind == BALL_GJK_SHAPE_3D_HULL) {
        const BallCollisionConvexHull3D* hull = shape->data.hull;
        for (int f = 0; f < hull->face_count; ++f) {
            const BallCollisionConvexHullFace3D* face = &hull->faces[f];
            for (int i = 0; i < face->vertex_count; ++i) {
                int a_index = face->vertex_indices[i];
                int b_index = face->vertex_indices[(i + 1) % face->vertex_count];
                if (a_index > b_index) { const int swap = a_index; a_index = b_index; b_index = swap; }
                bool duplicate = false;
                for (int e = 0; e < count; ++e)
                    if (edges[e].first_vertex_index == a_index && edges[e].second_vertex_index == b_index) duplicate = true;
                if (!duplicate) {
                    if(count == BALL_CONVEX_MANIFOLD_3D_MAX_EDGES)return -1;
                    edges[count++] = (BallConvexEdgeSegment3D){a_index, b_index,
                        world_point(shape, q, hull->local_vertices[a_index]),
                        world_point(shape, q, hull->local_vertices[b_index])};
                }
            }
        }
    } else if (shape->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET) {
        const BallCollisionConvexAsset3D* asset = shape->data.convex_asset;
        for (size_t f = 0; f < asset->face_count; ++f) {
            const BallCollisionConvexAssetFace3D* face = &asset->faces[f];
            for (int i = 0; i < 3; ++i) {
                size_t a_index = face->vertex_indices[i];
                size_t b_index = face->vertex_indices[(i + 1) % 3];
                if (a_index > b_index) { const size_t swap = a_index; a_index = b_index; b_index = swap; }
                bool duplicate = false;
                for (int e = 0; e < count; ++e)
                    if ((size_t)edges[e].first_vertex_index == a_index &&
                        (size_t)edges[e].second_vertex_index == b_index) duplicate = true;
                if (!duplicate) {
                    if(count == BALL_CONVEX_MANIFOLD_3D_MAX_EDGES || a_index > INT_MAX || b_index > INT_MAX)return -1;
                    edges[count++] = (BallConvexEdgeSegment3D){(int)a_index, (int)b_index,
                        world_point(shape, q, asset->local_vertices[a_index]),
                        world_point(shape, q, asset->local_vertices[b_index])};
                }
            }
        }
    }
    return count;
}

static void closest_segment_points(BallCollisionVec3 p1, BallCollisionVec3 q1,
    BallCollisionVec3 p2, BallCollisionVec3 q2, BallCollisionVec3* out_a, BallCollisionVec3* out_b) {
    const BallCollisionVec3 d1 = ball_collision_geometry_vec3_sub(q1, p1);
    const BallCollisionVec3 d2 = ball_collision_geometry_vec3_sub(q2, p2);
    const BallCollisionVec3 r = ball_collision_geometry_vec3_sub(p1, p2);
    const double a = ball_collision_geometry_vec3_dot(d1, d1);
    const double e = ball_collision_geometry_vec3_dot(d2, d2);
    const double b = ball_collision_geometry_vec3_dot(d1, d2);
    const double c = ball_collision_geometry_vec3_dot(d1, r);
    const double f = ball_collision_geometry_vec3_dot(d2, r);
    double s = 0.0;
    double t = 0.0;
    /* The determinant has units of length^4. A fixed absolute epsilon
     * incorrectly treats small, perpendicular edges as parallel. The cross
     * product avoids subtracting nearly equal squared dot products. */
    const BallCollisionVec3 cross = ball_collision_geometry_vec3_cross(d1,d2);
    const double denominator = ball_collision_geometry_vec3_dot(cross,cross);
    if(a > 0 && e > 0) {
        if(denominator > 0) s = fmax(0.0,fmin(1.0,
            ball_collision_geometry_vec3_dot(ball_collision_geometry_vec3_cross(d2,r),cross)/denominator));
        t = (b*s+f)/e;
        if(t < 0){t=0;s=fmax(0.0,fmin(1.0,-c/a));}
        else if(t > 1){t=1;s=fmax(0.0,fmin(1.0,(b-c)/a));}
    } else if(a > 0) s=fmax(0.0,fmin(1.0,-c/a));
    else if(e > 0) t=fmax(0.0,fmin(1.0,f/e));
    *out_a = ball_collision_geometry_vec3_add(p1, ball_collision_geometry_vec3_scale(d1, s));
    *out_b = ball_collision_geometry_vec3_add(p2, ball_collision_geometry_vec3_scale(d2, t));
}

static int build_edge_manifold(const BallGjkShape3D* a, const BallGjkShape3D* b,
    const BallConvexPenetrationResult3D* penetration, BallConvexSupportManifold3D* manifold) {
    BallConvexEdgeSegment3D edges_a[BALL_CONVEX_MANIFOLD_3D_MAX_EDGES];
    BallConvexEdgeSegment3D edges_b[BALL_CONVEX_MANIFOLD_3D_MAX_EDGES];
    const int count_a = collect_edges(a, edges_a);
    const int count_b = collect_edges(b, edges_b);
    if(count_a == 0 || count_b == 0)return 0; /* Curved/triangle fallback needs no edge pairs. */
    if(count_a < 0 || count_b < 0)return -1;
    int best_a = -1, best_b = -1;
    double best_score = DBL_MAX;
    const double support_a_projection = ball_collision_geometry_vec3_dot(penetration->support_a_m, manifold->normal_from_a_to_b);
    const double support_b_projection = ball_collision_geometry_vec3_dot(penetration->support_b_m, manifold->normal_from_a_to_b);
    for (int i = 0; i < count_a; ++i) {
        BallCollisionVec3 direction_a;
        if (!ball_collision_geometry_vec3_normalize(ball_collision_geometry_vec3_sub(edges_a[i].b_m, edges_a[i].a_m), &direction_a)) continue;
        const BallCollisionVec3 midpoint_a = ball_collision_geometry_vec3_scale(
            ball_collision_geometry_vec3_add(edges_a[i].a_m, edges_a[i].b_m), 0.5);
        for (int j = 0; j < count_b; ++j) {
            BallCollisionVec3 direction_b, cross;
            if (!ball_collision_geometry_vec3_normalize(ball_collision_geometry_vec3_sub(edges_b[j].b_m, edges_b[j].a_m), &direction_b) ||
                !ball_collision_geometry_vec3_normalize(ball_collision_geometry_vec3_cross(direction_a, direction_b), &cross)) continue;
            const double alignment = fabs(ball_collision_geometry_vec3_dot(cross, manifold->normal_from_a_to_b));
            if (alignment < BALL_CONVEX_MANIFOLD_3D_FACE_ALIGNMENT) continue;
            const BallCollisionVec3 midpoint_b = ball_collision_geometry_vec3_scale(
                ball_collision_geometry_vec3_add(edges_b[j].a_m, edges_b[j].b_m), 0.5);
            const double score = (1.0 - alignment) +
                fabs(ball_collision_geometry_vec3_dot(midpoint_a, manifold->normal_from_a_to_b) - support_a_projection) +
                fabs(ball_collision_geometry_vec3_dot(midpoint_b, manifold->normal_from_a_to_b) - support_b_projection);
            if (score < best_score) { best_score = score; best_a = i; best_b = j; }
        }
    }
    if (best_a < 0 || best_b < 0) return false;
    BallCollisionVec3 point_a, point_b;
    closest_segment_points(edges_a[best_a].a_m, edges_a[best_a].b_m,
        edges_b[best_b].a_m, edges_b[best_b].b_m, &point_a, &point_b);
    manifold->feature_kind = BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE;
    manifold->reference_face_index = -1;
    manifold->incident_face_index = -1;
    /* Nine bits per edge preserve distinct cache identities through edge383. */
    const unsigned int feature_id = ((unsigned int)BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE << 28) |
        ((unsigned int)(best_a & 0x1ff) << 13) | ((unsigned int)(best_b & 0x1ff) << 4) | 1u;
    return add_manifold_point(manifold,
        ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_add(point_a, point_b), 0.5),
        penetration->penetration_depth_m, feature_id);
}

static BallCollisionVec3 support_fallback_point(
    const BallGjkShape3D* a, const BallGjkShape3D* b,
    const BallConvexPenetrationResult3D* penetration,
    BallCollisionVec3 normal_from_a_to_b) {
    const double half_depth = 0.5 * penetration->penetration_depth_m;
    /* A polytope support query may choose any vertex on a flat support face.
     * Averaging that arbitrary corner with a sphere's unique support point
     * invents a tangential lever arm.  Preserve the curved witness's tangent
     * coordinates and move only along the contact normal. */
    if (a->kind == BALL_GJK_SHAPE_3D_SPHERE)
        return ball_collision_geometry_vec3_sub(penetration->support_a_m,
            ball_collision_geometry_vec3_scale(normal_from_a_to_b, half_depth));
    if (b->kind == BALL_GJK_SHAPE_3D_SPHERE)
        return ball_collision_geometry_vec3_add(penetration->support_b_m,
            ball_collision_geometry_vec3_scale(normal_from_a_to_b, half_depth));
    return penetration->solver_point_m;
}

const char* ball_convex_manifold_feature_kind_3d_name(BallConvexManifoldFeatureKind3D kind) {
    switch (kind) {
        case BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A: return "face_a";
        case BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B: return "face_b";
        case BALL_CONVEX_MANIFOLD_FEATURE_3D_EDGE_EDGE: return "edge_edge";
        case BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK: return "support_fallback";
        case BALL_CONVEX_MANIFOLD_FEATURE_3D_INVALID:
        default: return "invalid";
    }
}

bool ball_convex_manifold_3d_validate(const BallConvexSupportManifold3D* manifold) {
    BallCollisionVec3 normal;
    if (manifold == NULL || manifold->point_count <= 0 ||
        manifold->point_count > BALL_CONVEX_MANIFOLD_3D_MAX_POINTS ||
        manifold->feature_kind <= BALL_CONVEX_MANIFOLD_FEATURE_3D_INVALID ||
        manifold->feature_kind > BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK ||
        !ball_collision_geometry_vec3_normalize(manifold->normal_from_a_to_b, &normal) ||
        fabs(ball_collision_geometry_vec3_length(manifold->normal_from_a_to_b) - 1.0) > 1.0e-6) return false;
    for (int i = 0; i < manifold->point_count; ++i) {
        if (!finite_vec3(manifold->points[i].point_m) ||
            !isfinite(manifold->points[i].penetration_depth_m) ||
            manifold->points[i].penetration_depth_m < 0.0 || manifold->points[i].feature_id == 0 ||
            point_distance_squared(manifold->points[i].point_m, manifold->points_m[i]) >
                BALL_CONVEX_MANIFOLD_3D_EPSILON * BALL_CONVEX_MANIFOLD_3D_EPSILON) return false;
        for (int j = i + 1; j < manifold->point_count; ++j)
            if (point_distance_squared(manifold->points[i].point_m, manifold->points[j].point_m) <=
                BALL_CONVEX_MANIFOLD_3D_POINT_MERGE_M * BALL_CONVEX_MANIFOLD_3D_POINT_MERGE_M ||
                manifold->points[i].feature_id == manifold->points[j].feature_id) return false;
    }
    return true;
}

bool ball_convex_support_manifold_3d(const BallGjkShape3D* a, const BallGjkShape3D* b,
    const BallConvexPenetrationResult3D* penetration, BallConvexSupportManifold3D* out) {
    BallConvexSupportManifold3D manifold = {0};
    BallConvexFacePolygon3D face_a, face_b;
    double alignment_a = -DBL_MAX, alignment_b = -DBL_MAX;
    if (a == NULL || b == NULL || penetration == NULL || out == NULL ||
        !ball_gjk_shape_3d_validate(a) || !ball_gjk_shape_3d_validate(b) ||
        penetration->kind != BALL_CONVEX_PENETRATION_3D_OVERLAP ||
        !ball_collision_geometry_vec3_normalize(penetration->normal_from_a_to_b,
            &manifold.normal_from_a_to_b)) return false;
    const bool has_face_a = find_face(a, manifold.normal_from_a_to_b, true, &face_a, &alignment_a);
    const bool has_face_b = find_face(b, negate(manifold.normal_from_a_to_b), true, &face_b, &alignment_b);
    bool built = false, capacity_refused = false;
    if ((has_face_a && alignment_a >= BALL_CONVEX_MANIFOLD_3D_FACE_ALIGNMENT) ||
        (has_face_b && alignment_b >= BALL_CONVEX_MANIFOLD_3D_FACE_ALIGNMENT)) {
        if (alignment_a >= alignment_b) {
            built = build_face_manifold(a, b, &face_a, manifold.normal_from_a_to_b,
                BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A, &manifold, &capacity_refused);
        } else {
            built = build_face_manifold(b, a, &face_b, negate(manifold.normal_from_a_to_b),
                BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B, &manifold, &capacity_refused);
        }
    }
    if(capacity_refused)return false;
    if (!built && b->kind!=BALL_GJK_SHAPE_3D_SPHERE && has_face_a && alignment_a>=1-1e-10)
        built=build_support_face_point(&face_a,manifold.normal_from_a_to_b,
            penetration->support_b_m,BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A,&manifold);
    if (!built && a->kind!=BALL_GJK_SHAPE_3D_SPHERE && has_face_b && alignment_b>=1-1e-10)
        built=build_support_face_point(&face_b,negate(manifold.normal_from_a_to_b),
            penetration->support_a_m,BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_B,&manifold);
    if (!built) {
        const int edge = build_edge_manifold(a, b, penetration, &manifold);
        if(edge < 0)return false; /* Capacity pressure cannot invent a witness. */
        built = edge > 0;
    }
    if (!built) {
        manifold.feature_kind = BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK;
        manifold.reference_face_index = -1;
        manifold.incident_face_index = -1;
        built = add_manifold_point(&manifold,
            support_fallback_point(a, b, penetration, manifold.normal_from_a_to_b),
            penetration->penetration_depth_m,
            ((unsigned int)BALL_CONVEX_MANIFOLD_FEATURE_3D_SUPPORT_FALLBACK << 28) | 1u);
    }
    if (!built || !ball_convex_manifold_3d_validate(&manifold)) return false;
    *out = manifold;
    return true;
}

/* Reuse the same face polygon/clipping owner for a query certificate. This
 * creates no penetration-query record and changes no body/world pose. */
bool ball_convex_face_contact_patch_3d(const BallGjkShape3D* a,
    const BallGjkShape3D* b,BallCollisionVec3 normal,BallConvexSupportManifold3D* out) {
    BallConvexSupportManifold3D m={0};BallConvexFacePolygon3D fa,fb;bool capacity_refused=false;
    double aa,ab;
    if(!a||!b||!out||!ball_gjk_shape_3d_validate(a)||!ball_gjk_shape_3d_validate(b)||
       !ball_collision_geometry_vec3_normalize(normal,&m.normal_from_a_to_b)||
       !find_face(a,m.normal_from_a_to_b,true,&fa,&aa)||
       !find_face(b,negate(m.normal_from_a_to_b),true,&fb,&ab)||
       aa<BALL_CONVEX_MANIFOLD_3D_FACE_ALIGNMENT||ab<BALL_CONVEX_MANIFOLD_3D_FACE_ALIGNMENT||
       !build_face_manifold(a,b,&fa,m.normal_from_a_to_b,BALL_CONVEX_MANIFOLD_FEATURE_3D_FACE_A,&m,&capacity_refused)||
       m.point_count<3||!ball_convex_manifold_3d_validate(&m))return false;
    double area=0;
    for(int i=1;i<m.point_count;i++)for(int j=i+1;j<m.point_count;j++) {
      BallCollisionVec3 u=ball_collision_geometry_vec3_sub(m.points[i].point_m,m.points[0].point_m);
      BallCollisionVec3 v=ball_collision_geometry_vec3_sub(m.points[j].point_m,m.points[0].point_m);
      area=fmax(area,ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_cross(u,v)));
    }
    if(area<=BALL_CONVEX_MANIFOLD_3D_POINT_MERGE_M*BALL_CONVEX_MANIFOLD_3D_POINT_MERGE_M)return false;
    *out=m;return true;
}
