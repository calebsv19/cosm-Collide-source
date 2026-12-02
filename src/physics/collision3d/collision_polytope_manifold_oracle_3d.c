#include "physics/collision3d/collision_polytope_manifold_oracle_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <float.h>
#include <math.h>
#include <string.h>

enum { ORACLE_MAX_EDGES = 64 };

static const double ORACLE_EPSILON = 1.0e-8;
static const double ORACLE_MERGE_M = 1.0e-6;

typedef struct OracleVec2 { double x, y; } OracleVec2;

typedef struct OracleFace {
    int index;
    int count;
    BallCollisionVec3 normal;
    BallCollisionVec3 points[BALL_COLLISION_CONVEX_HULL_3D_MAX_FACE_VERTICES];
} OracleFace;

typedef struct OracleClipVertex {
    OracleVec2 p;
    double separation;
} OracleClipVertex;

typedef struct OracleEdge {
    int vertex_a;
    int vertex_b;
    BallCollisionVec3 a;
    BallCollisionVec3 b;
} OracleEdge;

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}

static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a, b);
}

static BallCollisionVec3 scale_vec(BallCollisionVec3 v, double s) {
    return ball_collision_geometry_vec3_scale(v, s);
}

static double dot(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_dot(a, b);
}

static bool finite_vec3(BallCollisionVec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static bool normalize_quat(BallCollisionQuat3D q, BallCollisionQuat3D* out) {
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (out == NULL || !isfinite(length) || length <= ORACLE_EPSILON) return false;
    *out = (BallCollisionQuat3D){q.w/length, q.x/length, q.y/length, q.z/length};
    return true;
}

static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = {q.x, q.y, q.z};
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u, uv);
    return add(v, add(scale_vec(uv, 2.0*q.w), scale_vec(uuv, 2.0)));
}

static BallCollisionVec3 world_point(const BallGjkShape3D* shape,
    BallCollisionQuat3D q, BallCollisionVec3 local) {
    return add(shape->position_m, rotate(q, local));
}

static bool box_vertex(BallCollisionVec3 h, int index, BallCollisionVec3* out) {
    if (out == NULL || index < 0 || index >= 8) return false;
    *out = ball_collision_vec3(
        (index == 1 || index == 2 || index == 5 || index == 6) ? h.x : -h.x,
        (index == 2 || index == 3 || index == 6 || index == 7) ? h.y : -h.y,
        index >= 4 ? h.z : -h.z);
    return true;
}

static int face_count(const BallGjkShape3D* shape) {
    if (shape->kind == BALL_GJK_SHAPE_3D_BOX) return 6;
    if (shape->kind == BALL_GJK_SHAPE_3D_HULL) return shape->data.hull->face_count;
    return 0;
}

static bool get_face(const BallGjkShape3D* shape, int index, OracleFace* out) {
    static const int box_faces[6][4] = {
        {0,3,2,1}, {4,5,6,7}, {0,4,7,3},
        {1,2,6,5}, {0,1,5,4}, {3,7,6,2}
    };
    static const BallCollisionVec3 box_normals[6] = {
        {0.0,0.0,-1.0}, {0.0,0.0,1.0}, {-1.0,0.0,0.0},
        {1.0,0.0,0.0}, {0.0,-1.0,0.0}, {0.0,1.0,0.0}
    };
    BallCollisionQuat3D q;
    OracleFace face = {0};
    if (shape == NULL || out == NULL || index < 0 || index >= face_count(shape) ||
        !ball_gjk_shape_3d_validate(shape) || !normalize_quat(shape->orientation, &q))
        return false;
    face.index = index;
    if (shape->kind == BALL_GJK_SHAPE_3D_BOX) {
        face.count = 4;
        face.normal = rotate(q, box_normals[index]);
        for (int i = 0; i < 4; ++i) {
            BallCollisionVec3 local;
            if (!box_vertex(shape->data.box_half_extents_m, box_faces[index][i], &local))
                return false;
            face.points[i] = world_point(shape, q, local);
        }
    } else {
        const BallCollisionConvexHullFace3D* source = &shape->data.hull->faces[index];
        face.count = source->vertex_count;
        face.normal = rotate(q, source->outward_normal);
        for (int i = 0; i < face.count; ++i)
            face.points[i] = world_point(shape, q,
                shape->data.hull->local_vertices[source->vertex_indices[i]]);
    }
    *out = face;
    return true;
}

static bool select_face(const BallGjkShape3D* shape, BallCollisionVec3 direction,
    bool maximum, OracleFace* out) {
    int best_index = -1;
    double best = maximum ? -DBL_MAX : DBL_MAX;
    for (int i = 0; i < face_count(shape); ++i) {
        OracleFace face;
        if (!get_face(shape, i, &face)) return false;
        const double value = dot(face.normal, direction);
        if ((maximum && value > best) || (!maximum && value < best)) {
            best = value;
            best_index = i;
        }
    }
    return best_index >= 0 && get_face(shape, best_index, out);
}

static double cross2(OracleVec2 a, OracleVec2 b) {
    return a.x*b.y - a.y*b.x;
}

static OracleVec2 sub2(OracleVec2 a, OracleVec2 b) {
    return (OracleVec2){a.x-b.x, a.y-b.y};
}

static OracleClipVertex mix_clip(OracleClipVertex a, OracleClipVertex b, double t) {
    return (OracleClipVertex){
        {a.p.x + (b.p.x-a.p.x)*t, a.p.y + (b.p.y-a.p.y)*t},
        a.separation + (b.separation-a.separation)*t
    };
}

static int clip_2d(const OracleClipVertex* input, int count,
    OracleVec2 edge_a, OracleVec2 edge_b, double orientation,
    OracleClipVertex* output) {
    int output_count = 0;
    OracleClipVertex previous = input[count-1];
    double previous_side = orientation * cross2(sub2(edge_b, edge_a),
        sub2(previous.p, edge_a));
    bool previous_inside = previous_side >= -ORACLE_EPSILON;
    for (int i = 0; i < count; ++i) {
        const OracleClipVertex current = input[i];
        const double current_side = orientation * cross2(sub2(edge_b, edge_a),
            sub2(current.p, edge_a));
        const bool current_inside = current_side >= -ORACLE_EPSILON;
        if (current_inside != previous_inside) {
            const double denominator = previous_side - current_side;
            if (fabs(denominator) > ORACLE_EPSILON &&
                output_count < BALL_POLYTOPE_MANIFOLD_ORACLE_3D_MAX_CANDIDATES)
                output[output_count++] = mix_clip(previous, current,
                    previous_side / denominator);
        }
        if (current_inside &&
            output_count < BALL_POLYTOPE_MANIFOLD_ORACLE_3D_MAX_CANDIDATES)
            output[output_count++] = current;
        previous = current;
        previous_side = current_side;
        previous_inside = current_inside;
    }
    return output_count;
}

static double polygon_area_points(
    const BallPolytopeManifoldOraclePoint3D* points, const int* indices,
    int count, BallCollisionVec3 origin, BallCollisionVec3 u, BallCollisionVec3 v) {
    if (count < 3) return 0.0;
    OracleVec2 p[BALL_POLYTOPE_MANIFOLD_ORACLE_3D_MAX_CANDIDATES];
    double cx = 0.0, cy = 0.0;
    for (int i = 0; i < count; ++i) {
        const BallCollisionVec3 delta = sub(points[indices ? indices[i] : i].point_m, origin);
        p[i] = (OracleVec2){dot(delta, u), dot(delta, v)};
        cx += p[i].x; cy += p[i].y;
    }
    cx /= count; cy /= count;
    for (int i = 1; i < count; ++i) {
        OracleVec2 key = p[i];
        int j = i - 1;
        const double key_angle = atan2(key.y-cy, key.x-cx);
        while (j >= 0 && atan2(p[j].y-cy, p[j].x-cx) > key_angle) {
            p[j+1] = p[j]; --j;
        }
        p[j+1] = key;
    }
    double twice = 0.0;
    for (int i = 0; i < count; ++i)
        twice += cross2(p[i], p[(i+1)%count]);
    return 0.5 * fabs(twice);
}

static BallCollisionVec3 centroid_points(
    const BallPolytopeManifoldOraclePoint3D* points, int count) {
    BallCollisionVec3 sum = ball_collision_vec3(0.0, 0.0, 0.0);
    for (int i = 0; i < count; ++i) sum = add(sum, points[i].point_m);
    return count > 0 ? scale_vec(sum, 1.0/count) : sum;
}

static void reduce_maximum_area(BallPolytopeManifoldOracleResult3D* result,
    BallCollisionVec3 origin, BallCollisionVec3 u, BallCollisionVec3 v) {
    if (result->candidate_count <= 4) {
        result->reduced_point_count = result->candidate_count;
        memcpy(result->reduced_points, result->candidates,
            (size_t)result->candidate_count * sizeof(result->candidates[0]));
    } else {
        int best[4] = {0,1,2,3};
        double best_area = -1.0;
        double best_depth = -1.0;
        for (int a = 0; a < result->candidate_count-3; ++a)
            for (int b = a+1; b < result->candidate_count-2; ++b)
                for (int c = b+1; c < result->candidate_count-1; ++c)
                    for (int d = c+1; d < result->candidate_count; ++d) {
                        const int indices[4] = {a,b,c,d};
                        const double area = polygon_area_points(result->candidates,
                            indices, 4, origin, u, v);
                        const double depth = result->candidates[a].penetration_depth_m +
                            result->candidates[b].penetration_depth_m +
                            result->candidates[c].penetration_depth_m +
                            result->candidates[d].penetration_depth_m;
                        if (area > best_area + ORACLE_EPSILON ||
                            (fabs(area-best_area) <= ORACLE_EPSILON && depth > best_depth)) {
                            best_area = area; best_depth = depth;
                            memcpy(best, indices, sizeof(best));
                        }
                    }
        result->reduced_point_count = 4;
        for (int i = 0; i < 4; ++i) result->reduced_points[i] = result->candidates[best[i]];
    }
    result->reduced_centroid_m = centroid_points(result->reduced_points,
        result->reduced_point_count);
    result->reduced_area_m2 = polygon_area_points(result->reduced_points, NULL,
        result->reduced_point_count, origin, u, v);
}

static bool add_candidate(BallPolytopeManifoldOracleResult3D* result,
    BallCollisionVec3 point, double depth) {
    for (int i = 0; i < result->candidate_count; ++i)
        if (ball_collision_geometry_vec3_length(sub(result->candidates[i].point_m,
                point)) <= ORACLE_MERGE_M) return true;
    if (result->candidate_count >= BALL_POLYTOPE_MANIFOLD_ORACLE_3D_MAX_CANDIDATES)
        return false;
    result->candidates[result->candidate_count++] =
        (BallPolytopeManifoldOraclePoint3D){point, fmax(0.0, depth)};
    return true;
}

static bool build_face_result(const BallGjkShape3D* reference,
    const BallGjkShape3D* incident, BallCollisionVec3 reference_normal,
    BallPolytopeManifoldOracleKind3D kind,
    BallPolytopeManifoldOracleResult3D* result) {
    OracleFace reference_face, incident_face;
    if (!select_face(reference, reference_normal, true, &reference_face) ||
        !select_face(incident, reference_normal, false, &incident_face)) return false;
    BallCollisionVec3 u;
    if (!ball_collision_geometry_vec3_normalize(
            sub(reference_face.points[1], reference_face.points[0]), &u)) return false;
    BallCollisionVec3 v = ball_collision_geometry_vec3_cross(reference_normal, u);
    if (!ball_collision_geometry_vec3_normalize(v, &v)) return false;
    const BallCollisionVec3 origin = reference_face.points[0];
    OracleVec2 reference_2d[BALL_COLLISION_CONVEX_HULL_3D_MAX_FACE_VERTICES];
    OracleClipVertex buffers[2][BALL_POLYTOPE_MANIFOLD_ORACLE_3D_MAX_CANDIDATES];
    double twice_area = 0.0;
    for (int i = 0; i < reference_face.count; ++i) {
        const BallCollisionVec3 delta = sub(reference_face.points[i], origin);
        reference_2d[i] = (OracleVec2){dot(delta,u), dot(delta,v)};
    }
    for (int i = 0; i < reference_face.count; ++i)
        twice_area += cross2(reference_2d[i], reference_2d[(i+1)%reference_face.count]);
    const double orientation = twice_area >= 0.0 ? 1.0 : -1.0;
    int count = incident_face.count;
    for (int i = 0; i < count; ++i) {
        const BallCollisionVec3 delta = sub(incident_face.points[i], origin);
        buffers[0][i] = (OracleClipVertex){
            {dot(delta,u), dot(delta,v)}, dot(reference_normal, delta)
        };
    }
    int source = 0;
    for (int edge = 0; edge < reference_face.count; ++edge) {
        count = clip_2d(buffers[source], count, reference_2d[edge],
            reference_2d[(edge+1)%reference_face.count], orientation,
            buffers[1-source]);
        source = 1-source;
        if (count <= 0) return false;
    }
    result->kind = kind;
    result->reference_face_index = reference_face.index;
    result->incident_face_index = incident_face.index;
    result->reference_vertex_count = reference_face.count;
    result->incident_vertex_count = incident_face.count;
    for (int i = 0; i < count; ++i) {
        if (buffers[source][i].separation > ORACLE_EPSILON) continue;
        const BallCollisionVec3 projected = add(origin,
            add(scale_vec(u, buffers[source][i].p.x),
                scale_vec(v, buffers[source][i].p.y)));
        const BallCollisionVec3 incident_point = add(projected,
            scale_vec(reference_normal, buffers[source][i].separation));
        if (!add_candidate(result, scale_vec(add(projected, incident_point), 0.5),
                -buffers[source][i].separation)) return false;
    }
    if (result->candidate_count <= 0) return false;
    result->candidate_centroid_m = centroid_points(result->candidates,
        result->candidate_count);
    result->candidate_area_m2 = polygon_area_points(result->candidates, NULL,
        result->candidate_count, origin, u, v);
    reduce_maximum_area(result, origin, u, v);
    return true;
}

static int collect_edges(const BallGjkShape3D* shape, OracleEdge* edges) {
    static const int box_edges[12][2] = {
        {0,1},{1,2},{2,3},{3,0},{4,5},{5,6},{6,7},{7,4},{0,4},{1,5},{2,6},{3,7}
    };
    BallCollisionQuat3D q;
    int count = 0;
    if (!normalize_quat(shape->orientation, &q)) return 0;
    if (shape->kind == BALL_GJK_SHAPE_3D_BOX) {
        for (int i = 0; i < 12; ++i) {
            BallCollisionVec3 a, b;
            if (!box_vertex(shape->data.box_half_extents_m, box_edges[i][0], &a) ||
                !box_vertex(shape->data.box_half_extents_m, box_edges[i][1], &b)) return 0;
            edges[count++] = (OracleEdge){box_edges[i][0], box_edges[i][1],
                world_point(shape,q,a), world_point(shape,q,b)};
        }
    } else {
        const BallCollisionConvexHull3D* hull = shape->data.hull;
        for (int f = 0; f < hull->face_count; ++f) {
            const BallCollisionConvexHullFace3D* face = &hull->faces[f];
            for (int i = 0; i < face->vertex_count; ++i) {
                int a = face->vertex_indices[i];
                int b = face->vertex_indices[(i+1)%face->vertex_count];
                if (a > b) { const int swap=a; a=b; b=swap; }
                bool duplicate = false;
                for (int e = 0; e < count; ++e)
                    if (edges[e].vertex_a == a && edges[e].vertex_b == b) duplicate = true;
                if (!duplicate && count < ORACLE_MAX_EDGES)
                    edges[count++] = (OracleEdge){a,b,
                        world_point(shape,q,hull->local_vertices[a]),
                        world_point(shape,q,hull->local_vertices[b])};
            }
        }
    }
    return count;
}

static void closest_segments(BallCollisionVec3 p1, BallCollisionVec3 q1,
    BallCollisionVec3 p2, BallCollisionVec3 q2,
    BallCollisionVec3* out_a, BallCollisionVec3* out_b) {
    const BallCollisionVec3 d1=sub(q1,p1), d2=sub(q2,p2), r=sub(p1,p2);
    const double a=dot(d1,d1), e=dot(d2,d2), b=dot(d1,d2);
    const double c=dot(d1,r), f=dot(d2,r), denominator=a*e-b*b;
    double s=0.0, t=0.0;
    if (denominator > ORACLE_EPSILON) s=fmax(0.0,fmin(1.0,(b*f-c*e)/denominator));
    if (e > ORACLE_EPSILON) t=(b*s+f)/e;
    if (t < 0.0) { t=0.0; if (a > ORACLE_EPSILON) s=fmax(0.0,fmin(1.0,-c/a)); }
    else if (t > 1.0) { t=1.0; if (a > ORACLE_EPSILON) s=fmax(0.0,fmin(1.0,(b-c)/a)); }
    *out_a=add(p1,scale_vec(d1,s)); *out_b=add(p2,scale_vec(d2,t));
}

static bool build_edge_result(const BallGjkShape3D* a, const BallGjkShape3D* b,
    const BallPolytopeSatOracleResult3D* sat,
    BallPolytopeManifoldOracleResult3D* result) {
    OracleEdge edges_a[ORACLE_MAX_EDGES], edges_b[ORACLE_MAX_EDGES];
    const int count_a=collect_edges(a,edges_a), count_b=collect_edges(b,edges_b);
    const double support_a=dot(sat->support_a_m,sat->normal_from_a_to_b);
    const double support_b=dot(sat->support_b_m,sat->normal_from_a_to_b);
    int best_a=-1,best_b=-1; double best_score=DBL_MAX;
    BallCollisionVec3 best_pa={0}, best_pb={0};
    for (int i=0;i<count_a;++i) for (int j=0;j<count_b;++j) {
        BallCollisionVec3 da,db,cross;
        if (!ball_collision_geometry_vec3_normalize(sub(edges_a[i].b,edges_a[i].a),&da) ||
            !ball_collision_geometry_vec3_normalize(sub(edges_b[j].b,edges_b[j].a),&db) ||
            !ball_collision_geometry_vec3_normalize(
                ball_collision_geometry_vec3_cross(da,db),&cross)) continue;
        const double alignment=fabs(dot(cross,sat->normal_from_a_to_b));
        if (alignment < 0.9995) continue;
        const double a_error=fabs(dot(edges_a[i].a,sat->normal_from_a_to_b)-support_a)+
            fabs(dot(edges_a[i].b,sat->normal_from_a_to_b)-support_a);
        const double b_error=fabs(dot(edges_b[j].a,sat->normal_from_a_to_b)-support_b)+
            fabs(dot(edges_b[j].b,sat->normal_from_a_to_b)-support_b);
        BallCollisionVec3 pa,pb; closest_segments(edges_a[i].a,edges_a[i].b,
            edges_b[j].a,edges_b[j].b,&pa,&pb);
        const double tangential=ball_collision_geometry_vec3_length(sub(
            sub(pa,pb), scale_vec(sat->normal_from_a_to_b,dot(sub(pa,pb),sat->normal_from_a_to_b))));
        const double score=a_error+b_error+tangential+1.0e-6*(1.0-alignment);
        if (score < best_score) { best_score=score; best_a=i; best_b=j; best_pa=pa; best_pb=pb; }
    }
    if (best_a < 0) return false;
    result->kind=BALL_POLYTOPE_MANIFOLD_ORACLE_3D_EDGE_EDGE;
    result->edge_index_a=best_a; result->edge_index_b=best_b;
    result->edge_witness_a_m=best_pa; result->edge_witness_b_m=best_pb;
    result->candidate_count=1; result->reduced_point_count=1;
    result->candidates[0]=(BallPolytopeManifoldOraclePoint3D){
        scale_vec(add(best_pa,best_pb),0.5), sat->penetration_depth_m};
    result->reduced_points[0]=result->candidates[0];
    result->candidate_centroid_m=result->candidates[0].point_m;
    result->reduced_centroid_m=result->candidates[0].point_m;
    return true;
}

const char* ball_polytope_manifold_oracle_kind_3d_name(
    BallPolytopeManifoldOracleKind3D kind) {
    switch (kind) {
        case BALL_POLYTOPE_MANIFOLD_ORACLE_3D_FACE_A: return "face_a";
        case BALL_POLYTOPE_MANIFOLD_ORACLE_3D_FACE_B: return "face_b";
        case BALL_POLYTOPE_MANIFOLD_ORACLE_3D_EDGE_EDGE: return "edge_edge";
        default: return "invalid";
    }
}

bool ball_polytope_manifold_oracle_result_3d_validate(
    const BallPolytopeManifoldOracleResult3D* r) {
    if (r == NULL || r->kind < BALL_POLYTOPE_MANIFOLD_ORACLE_3D_FACE_A ||
        r->kind > BALL_POLYTOPE_MANIFOLD_ORACLE_3D_EDGE_EDGE ||
        r->candidate_count <= 0 ||
        r->candidate_count > BALL_POLYTOPE_MANIFOLD_ORACLE_3D_MAX_CANDIDATES ||
        r->reduced_point_count <= 0 || r->reduced_point_count > 4 ||
        r->reduced_point_count > r->candidate_count ||
        !finite_vec3(r->normal_from_a_to_b) ||
        fabs(ball_collision_geometry_vec3_length(r->normal_from_a_to_b)-1.0) > 1.0e-6 ||
        !finite_vec3(r->candidate_centroid_m) || !finite_vec3(r->reduced_centroid_m) ||
        !isfinite(r->candidate_area_m2) || !isfinite(r->reduced_area_m2) ||
        r->candidate_area_m2 < 0.0 || r->reduced_area_m2 < 0.0) return false;
    for (int i=0;i<r->candidate_count;++i)
        if (!finite_vec3(r->candidates[i].point_m) ||
            !isfinite(r->candidates[i].penetration_depth_m) ||
            r->candidates[i].penetration_depth_m < 0.0) return false;
    if (r->kind == BALL_POLYTOPE_MANIFOLD_ORACLE_3D_EDGE_EDGE)
        return r->candidate_count == 1 && r->reduced_point_count == 1 &&
            r->edge_index_a >= 0 && r->edge_index_b >= 0 &&
            finite_vec3(r->edge_witness_a_m) && finite_vec3(r->edge_witness_b_m);
    return r->reference_face_index >= 0 && r->incident_face_index >= 0 &&
        r->reference_vertex_count >= 3 && r->incident_vertex_count >= 3;
}

bool ball_polytope_manifold_oracle_3d(const BallGjkShape3D* a,
    const BallGjkShape3D* b, const BallPolytopeSatOracleResult3D* sat,
    BallPolytopeManifoldOracleResult3D* out) {
    BallPolytopeManifoldOracleResult3D result = {0};
    if (a == NULL || b == NULL || sat == NULL || out == NULL ||
        !ball_gjk_shape_3d_validate(a) || !ball_gjk_shape_3d_validate(b) ||
        (a->kind != BALL_GJK_SHAPE_3D_BOX && a->kind != BALL_GJK_SHAPE_3D_HULL) ||
        (b->kind != BALL_GJK_SHAPE_3D_BOX && b->kind != BALL_GJK_SHAPE_3D_HULL) ||
        !ball_polytope_sat_oracle_result_3d_validate(sat) ||
        sat->kind != BALL_POLYTOPE_SAT_ORACLE_3D_OVERLAP) return false;
    result.normal_from_a_to_b=sat->normal_from_a_to_b;
    result.reference_face_index=-1; result.incident_face_index=-1;
    result.edge_index_a=-1; result.edge_index_b=-1;
    bool built=false;
    if (sat->limiting_axis_kind == BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_FACE_A)
        built=build_face_result(a,b,sat->normal_from_a_to_b,
            BALL_POLYTOPE_MANIFOLD_ORACLE_3D_FACE_A,&result);
    else if (sat->limiting_axis_kind == BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_FACE_B)
        built=build_face_result(b,a,scale_vec(sat->normal_from_a_to_b,-1.0),
            BALL_POLYTOPE_MANIFOLD_ORACLE_3D_FACE_B,&result);
    else if (sat->limiting_axis_kind == BALL_POLYTOPE_SAT_ORACLE_AXIS_3D_EDGE_EDGE)
        built=build_edge_result(a,b,sat,&result);
    if (!built || !ball_polytope_manifold_oracle_result_3d_validate(&result)) return false;
    *out=result;
    return true;
}
