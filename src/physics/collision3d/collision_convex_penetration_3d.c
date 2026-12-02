#include "physics/collision3d/collision_convex_penetration_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"
#include "physics/collision3d/collision_polytope_closest_point_3d.h"

#include <math.h>

enum { BALL_CONVEX_PENETRATION_3D_MAX_DIRECTIONS = 128, BALL_CONVEX_PENETRATION_3D_DEFAULT_DIRECTIONS = 128, BALL_CONVEX_PENETRATION_3D_MAX_EDGE_DIRECTIONS = 24 };
static const double BALL_CONVEX_PENETRATION_3D_EPSILON = 1.0e-8;

static BallCollisionVec3 penetration_negate(BallCollisionVec3 v) { return ball_collision_geometry_vec3_scale(v, -1.0); }

static bool penetration_quat_normalize(BallCollisionQuat3D q, BallCollisionQuat3D* out) {
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    if (out == NULL || !isfinite(length) || length <= BALL_CONVEX_PENETRATION_3D_EPSILON) return false;
    *out = (BallCollisionQuat3D){q.w/length, q.x/length, q.y/length, q.z/length};
    return true;
}

static BallCollisionVec3 penetration_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = ball_collision_vec3(q.x, q.y, q.z);
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u, uv);
    return ball_collision_geometry_vec3_add(v, ball_collision_geometry_vec3_add(
        ball_collision_geometry_vec3_scale(uv, 2.0*q.w), ball_collision_geometry_vec3_scale(uuv, 2.0)));
}

static bool penetration_add_direction(BallCollisionVec3* directions, int* count, BallCollisionVec3 direction, int limit) {
    BallCollisionVec3 unit;
    if (directions == NULL || count == NULL || *count >= limit || !ball_collision_geometry_vec3_normalize(direction, &unit)) return false;
    for (int i = 0; i < *count; ++i) {
        if (fabs(ball_collision_geometry_vec3_dot(directions[i], unit)) > 1.0 - BALL_CONVEX_PENETRATION_3D_EPSILON) return true;
    }
    directions[(*count)++] = unit;
    return true;
}

static void penetration_add_shape_directions(const BallGjkShape3D* shape, BallCollisionVec3* directions, int* count, int limit) {
    BallCollisionQuat3D q;
    if (shape == NULL || !penetration_quat_normalize(shape->orientation, &q)) return;
    if (shape->kind == BALL_GJK_SHAPE_3D_BOX) {
        penetration_add_direction(directions, count, penetration_rotate(q, ball_collision_vec3(1,0,0)), limit);
        penetration_add_direction(directions, count, penetration_rotate(q, ball_collision_vec3(0,1,0)), limit);
        penetration_add_direction(directions, count, penetration_rotate(q, ball_collision_vec3(0,0,1)), limit);
    } else if (shape->kind == BALL_GJK_SHAPE_3D_HULL) {
        for (int i = 0; i < shape->data.hull->face_count && *count < limit; ++i)
            penetration_add_direction(directions, count, penetration_rotate(q, shape->data.hull->faces[i].outward_normal), limit);
    } else if (shape->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET) {
        for (size_t i = 0; i < shape->data.convex_asset->face_count && *count < limit; ++i)
            penetration_add_direction(directions, count, penetration_rotate(q,
                shape->data.convex_asset->faces[i].outward_normal), limit);
    }
}

static void penetration_collect_edge_directions(const BallGjkShape3D* shape, BallCollisionVec3* edges, int* count) {
    BallCollisionQuat3D q;
    if (shape == NULL || edges == NULL || count == NULL || !penetration_quat_normalize(shape->orientation, &q)) return;
    if (shape->kind == BALL_GJK_SHAPE_3D_BOX) {
        const BallCollisionVec3 axes[3] = {{1,0,0},{0,1,0},{0,0,1}};
        for (int i=0;i<3 && *count<BALL_CONVEX_PENETRATION_3D_MAX_EDGE_DIRECTIONS;++i)
            penetration_add_direction(edges,count,penetration_rotate(q,axes[i]),BALL_CONVEX_PENETRATION_3D_MAX_EDGE_DIRECTIONS);
        return;
    }
    if (shape->kind == BALL_GJK_SHAPE_3D_HULL) {
      for (int f=0;f<shape->data.hull->face_count && *count<BALL_CONVEX_PENETRATION_3D_MAX_EDGE_DIRECTIONS;++f) {
        const BallCollisionConvexHullFace3D* face=&shape->data.hull->faces[f];
        for (int i=0;i<face->vertex_count && *count<BALL_CONVEX_PENETRATION_3D_MAX_EDGE_DIRECTIONS;++i) {
            const BallCollisionVec3 a=shape->data.hull->local_vertices[face->vertex_indices[i]];
            const BallCollisionVec3 b=shape->data.hull->local_vertices[face->vertex_indices[(i+1)%face->vertex_count]];
            penetration_add_direction(edges,count,penetration_rotate(q,ball_collision_geometry_vec3_sub(b,a)),BALL_CONVEX_PENETRATION_3D_MAX_EDGE_DIRECTIONS);
        }
      }
    } else if (shape->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET) {
      for (size_t f=0;f<shape->data.convex_asset->face_count && *count<BALL_CONVEX_PENETRATION_3D_MAX_EDGE_DIRECTIONS;++f) {
        const BallCollisionConvexAssetFace3D* face=&shape->data.convex_asset->faces[f];
        for (int i=0;i<3 && *count<BALL_CONVEX_PENETRATION_3D_MAX_EDGE_DIRECTIONS;++i) {
            const BallCollisionVec3 a=shape->data.convex_asset->local_vertices[face->vertex_indices[i]];
            const BallCollisionVec3 b=shape->data.convex_asset->local_vertices[face->vertex_indices[(i+1)%3]];
            penetration_add_direction(edges,count,penetration_rotate(q,ball_collision_geometry_vec3_sub(b,a)),BALL_CONVEX_PENETRATION_3D_MAX_EDGE_DIRECTIONS);
        }
      }
    }
}

/* Exhaustive compact-polytope SAT. No face/edge direction is silently dropped.
 * Posed vertices are projected directly after full shape validation. This avoids
 * both repeated asset validation per support query and adjacency-search error. */
enum { SAT_VERTICES=128, SAT_FACES=256, SAT_EDGES=384 };
typedef struct CompleteSatShape {
    size_t vertices, faces, edges;
    BallCollisionVec3 points[SAT_VERTICES], normals[SAT_FACES], directions[SAT_EDGES];
    size_t edge_a[SAT_EDGES],edge_b[SAT_EDGES];
} CompleteSatShape;
typedef struct CompleteSatResult {
    BallConvexPenetrationKind3D kind;
    int axes;
    double depth;
    BallCollisionVec3 normal,a,b;
} CompleteSatResult;
static bool complete_sat_supported(const BallGjkShape3D *s) {
    if(s->kind==BALL_GJK_SHAPE_3D_BOX)return true;
    if(s->kind==BALL_GJK_SHAPE_3D_HULL)return s->data.hull->vertex_count<=SAT_VERTICES&&s->data.hull->face_count<=SAT_FACES;
    if(s->kind==BALL_GJK_SHAPE_3D_CONVEX_ASSET)return s->data.convex_asset->vertex_count<=SAT_VERTICES&&s->data.convex_asset->face_count<=SAT_FACES;
    return false;
}
static BallCollisionVec3 complete_sat_vertex(const BallGjkShape3D *s,size_t i) {
    if(s->kind==BALL_GJK_SHAPE_3D_HULL)return s->data.hull->local_vertices[i];
    return s->data.convex_asset->local_vertices[i];
}
static bool complete_sat_edge(CompleteSatShape *out,const BallGjkShape3D *s,
    BallCollisionQuat3D q,size_t a,size_t b) {
    if(a>b){size_t swap=a;a=b;b=swap;}
    for(size_t i=0;i<out->edges;i++)if(out->edge_a[i]==a&&out->edge_b[i]==b)return true;
    if(out->edges==SAT_EDGES)return false;
    out->edge_a[out->edges]=a;out->edge_b[out->edges]=b;
    out->directions[out->edges++]=penetration_rotate(q,
        ball_collision_geometry_vec3_sub(complete_sat_vertex(s,b),complete_sat_vertex(s,a)));
    return true;
}
static bool complete_sat_build(const BallGjkShape3D *s,BallCollisionVec3 origin,CompleteSatShape *out) {
    *out=(CompleteSatShape){0};
    BallCollisionQuat3D q;if(!penetration_quat_normalize(s->orientation,&q))return false;
    BallCollisionVec3 offset=ball_collision_geometry_vec3_sub(s->position_m,origin);
    if(s->kind==BALL_GJK_SHAPE_3D_BOX) {
        out->vertices=8;out->faces=out->edges=3;
        BallCollisionVec3 h=s->data.box_half_extents_m;
        for(size_t i=0;i<8;i++)out->points[i]=ball_collision_geometry_vec3_add(offset,
            penetration_rotate(q,(BallCollisionVec3){i&1?h.x:-h.x,i&2?h.y:-h.y,i&4?h.z:-h.z}));
        const BallCollisionVec3 axes[3]={{1,0,0},{0,1,0},{0,0,1}};
        for(int i=0;i<3;i++)out->normals[i]=out->directions[i]=penetration_rotate(q,axes[i]);
    } else {
        out->vertices=s->kind==BALL_GJK_SHAPE_3D_HULL?(size_t)s->data.hull->vertex_count:s->data.convex_asset->vertex_count;
        out->faces=s->kind==BALL_GJK_SHAPE_3D_HULL?(size_t)s->data.hull->face_count:s->data.convex_asset->face_count;
        for(size_t i=0;i<out->vertices;i++)out->points[i]=ball_collision_geometry_vec3_add(offset,penetration_rotate(q,complete_sat_vertex(s,i)));
        for(size_t f=0;f<out->faces;f++) {
            BallCollisionVec3 normal=s->kind==BALL_GJK_SHAPE_3D_HULL?s->data.hull->faces[f].outward_normal:s->data.convex_asset->faces[f].outward_normal;
            out->normals[f]=penetration_rotate(q,normal);
            size_t count=s->kind==BALL_GJK_SHAPE_3D_HULL?(size_t)s->data.hull->faces[f].vertex_count:3;
            for(size_t i=0;i<count;i++) {
                size_t a=s->kind==BALL_GJK_SHAPE_3D_HULL?(size_t)s->data.hull->faces[f].vertex_indices[i]:s->data.convex_asset->faces[f].vertex_indices[i];
                size_t b=s->kind==BALL_GJK_SHAPE_3D_HULL?(size_t)s->data.hull->faces[f].vertex_indices[(i+1)%count]:s->data.convex_asset->faces[f].vertex_indices[(i+1)%count];
                if(!complete_sat_edge(out,s,q,a,b))return false;
            }
        }
    }
    for(size_t i=0;i<out->vertices;i++)if(!isfinite(out->points[i].x)||!isfinite(out->points[i].y)||!isfinite(out->points[i].z))return false;
    return out->vertices>0&&out->faces>0&&out->edges>0;
}
static bool complete_sat_axis(const CompleteSatShape *a,const CompleteSatShape *b,
    BallCollisionVec3 axis, CompleteSatResult *r) {
    double length=hypot(hypot(axis.x,axis.y),axis.z);
    if(!isfinite(length))return false;
    if(length==0)return true;
    axis=(BallCollisionVec3){axis.x/length,axis.y/length,axis.z/length};
    if(++r->axes>BALL_CONVEX_PENETRATION_3D_COMPLETE_AXIS_LIMIT)return false;
    double amin=INFINITY,amax=-INFINITY,bmin=INFINITY,bmax=-INFINITY;
    size_t alo=0,ahi=0,blo=0,bhi=0;
    for(size_t i=0;i<a->vertices;i++){double p=ball_collision_geometry_vec3_dot(a->points[i],axis);if(p<amin){amin=p;alo=i;}if(p>amax){amax=p;ahi=i;}}
    for(size_t i=0;i<b->vertices;i++){double p=ball_collision_geometry_vec3_dot(b->points[i],axis);if(p<bmin){bmin=p;blo=i;}if(p>bmax){bmax=p;bhi=i;}}
    double ab=amax-bmin,ba=bmax-amin,depth=fmin(ab,ba);
    if(!isfinite(depth))return false;
    if(depth < -BALL_CONVEX_PENETRATION_3D_EPSILON){r->kind=BALL_CONVEX_PENETRATION_3D_SEPARATED;r->depth=0;r->normal=(BallCollisionVec3){0};r->a=r->b=(BallCollisionVec3){0};return true;}
    const bool positive = ab < ba;
    const double directed_depth = positive ? ab : ba;
    if (directed_depth < r->depth) {
        r->depth = directed_depth;
        r->normal = positive ? axis : penetration_negate(axis);
        r->a = a->points[positive ? ahi : alo];
        r->b = b->points[positive ? blo : bhi];
    }
    return true;
}
static bool complete_sat(const BallGjkShape3D *sa,const BallGjkShape3D *sb,CompleteSatResult *r) {
    CompleteSatShape a,b;
    if(!complete_sat_build(sa,sa->position_m,&a)||!complete_sat_build(sb,sa->position_m,&b))return false;
    *r=(CompleteSatResult){.depth=INFINITY};
    const BallCollisionVec3 world[4]={{1,0,0},{0,1,0},{0,0,1},
        {sb->position_m.x-sa->position_m.x,sb->position_m.y-sa->position_m.y,sb->position_m.z-sa->position_m.z}};
    for(size_t i=0;i<4;i++){if(!complete_sat_axis(&a,&b,world[i],r))return false;if(r->kind==BALL_CONVEX_PENETRATION_3D_SEPARATED)return true;}
    for(size_t i=0;i<a.faces;i++){if(!complete_sat_axis(&a,&b,a.normals[i],r))return false;if(r->kind==BALL_CONVEX_PENETRATION_3D_SEPARATED)return true;}
    for(size_t i=0;i<b.faces;i++){if(!complete_sat_axis(&a,&b,b.normals[i],r))return false;if(r->kind==BALL_CONVEX_PENETRATION_3D_SEPARATED)return true;}
    for(size_t i=0;i<a.edges;i++)for(size_t j=0;j<b.edges;j++){
        if(!complete_sat_axis(&a,&b,ball_collision_geometry_vec3_cross(a.directions[i],b.directions[j]),r))return false;
        if(r->kind==BALL_CONVEX_PENETRATION_3D_SEPARATED)return true;
    }
    if(!r->axes||!isfinite(r->depth))return false;
    r->kind=r->depth>BALL_CONVEX_PENETRATION_3D_EPSILON?BALL_CONVEX_PENETRATION_3D_OVERLAP:BALL_CONVEX_PENETRATION_3D_TOUCHING;
    r->depth=r->kind==BALL_CONVEX_PENETRATION_3D_OVERLAP?r->depth:0;
    r->a=ball_collision_geometry_vec3_add(sa->position_m,r->a);r->b=ball_collision_geometry_vec3_add(sa->position_m,r->b);
    return true;
}

/* Intersect the triangle with the solid at its separating translation.
 * All retained points stay on the finite triangle, including when the
 * support feature collapses to an edge or a vertex. */
static bool triangle_contact_point(const CompleteSatShape* solid,
    const CompleteSatShape* triangle, const CompleteSatResult* sat,
    bool box, BallCollisionVec3* point) {
    enum { CLIP_CAPACITY = SAT_FACES + 6 };
    BallCollisionVec3 polygon[2][CLIP_CAPACITY];
    for (size_t i = 0; i < triangle->vertices; ++i)
        polygon[0][i] = triangle->points[i];
    size_t count = triangle->vertices;
    const size_t planes = box ? 2 * solid->faces : solid->faces;
    for (size_t i = 0; i < planes; ++i) {
        const BallCollisionVec3* in = polygon[i % 2];
        BallCollisionVec3* out = polygon[(i + 1) % 2];
        BallCollisionVec3 normal = solid->normals[i % solid->faces];
        if (box && i >= solid->faces) normal = penetration_negate(normal);
        double support = -INFINITY;
        for (size_t j = 0; j < solid->vertices; ++j)
            support = fmax(support, ball_collision_geometry_vec3_dot(normal, solid->points[j]));
        /* The expansion covers plane arithmetic at an exact contact. It
         * does not enter the SAT depth or the solver acceptance limit. */
        const double bound = support - sat->depth *
            ball_collision_geometry_vec3_dot(normal, sat->normal) +
            BALL_CONVEX_PENETRATION_3D_EPSILON;
        BallCollisionVec3 previous = in[count - 1];
        double from = bound - ball_collision_geometry_vec3_dot(normal, previous);
        size_t retained = 0;
        for (size_t j = 0; j < count; ++j) {
            BallCollisionVec3 current = in[j];
            double to = bound - ball_collision_geometry_vec3_dot(normal, current);
            if ((from < 0.0 && to > 0.0) || (from > 0.0 && to < 0.0)) {
                if (retained == CLIP_CAPACITY) return false;
                out[retained++] = ball_collision_geometry_vec3_add(previous,
                    ball_collision_geometry_vec3_scale(
                        ball_collision_geometry_vec3_sub(current, previous), from / (from - to)));
            }
            if (to >= 0.0) {
                if (retained == CLIP_CAPACITY) return false;
                out[retained++] = current;
            }
            previous = current;
            from = to;
        }
        if (retained == 0) return false;
        count = retained;
    }
    BallCollisionVec3 total = {0};
    for (size_t i = 0; i < count; ++i)
        total = ball_collision_geometry_vec3_add(total, polygon[planes % 2][i]);
    *point = ball_collision_geometry_vec3_scale(total, 1.0 / (double)count);
    return isfinite(point->x) && isfinite(point->y) && isfinite(point->z);
}

/* The finite triangle contributes its plane normal and all three edges.
 * Testing each of those edges against every convex edge lets a rim or a tip
 * supply the limiting direction even when travel is tangent to the wall. */
bool ball_convex_triangle_contact_3d(const BallGjkShape3D* solid,
    const BallGjkShape3D* triangle, BallConvexTriangleContact3D* out) {
    if (!out || !ball_gjk_shape_3d_validate(solid) ||
        !ball_gjk_shape_3d_validate(triangle) ||
        !complete_sat_supported(solid) || triangle->kind != BALL_GJK_SHAPE_3D_TRIANGLE)
        return false;
    *out = (BallConvexTriangleContact3D){0};
    CompleteSatShape a, b = {.vertices = 3, .edges = 3};
    if (!complete_sat_build(solid, solid->position_m, &a)) return false;
    for (size_t i = 0; i < 3; ++i)
        b.points[i] = ball_collision_geometry_vec3_sub(
            triangle->data.triangle_vertices_m[i], solid->position_m);
    for (size_t i = 0; i < 3; ++i)
        b.directions[i] = ball_collision_geometry_vec3_sub(b.points[(i + 1) % 3], b.points[i]);
    CompleteSatResult sat = {.depth = INFINITY};
    BallCollisionVec3 plane = ball_collision_geometry_vec3_cross(b.directions[0], b.directions[1]);
    if (!complete_sat_axis(&a, &b, plane, &sat)) return false;
    for (size_t i = 0; i < a.faces && sat.kind != BALL_CONVEX_PENETRATION_3D_SEPARATED; ++i)
        if (!complete_sat_axis(&a, &b, a.normals[i], &sat)) return false;
    for (size_t i = 0; i < a.edges && sat.kind != BALL_CONVEX_PENETRATION_3D_SEPARATED; ++i)
        for (size_t j = 0; j < b.edges && sat.kind != BALL_CONVEX_PENETRATION_3D_SEPARATED; ++j)
            if (!complete_sat_axis(&a, &b,
                ball_collision_geometry_vec3_cross(a.directions[i], b.directions[j]), &sat))
                return false;
    if (sat.kind == BALL_CONVEX_PENETRATION_3D_SEPARATED) return true;
    if (!sat.axes || !isfinite(sat.depth)) return false;
    BallCollisionVec3 point;
    if (!triangle_contact_point(&a, &b, &sat, solid->kind == BALL_GJK_SHAPE_3D_BOX, &point))
        return false;

    *out = (BallConvexTriangleContact3D){
        .point_on_triangle_m = ball_collision_geometry_vec3_add(solid->position_m, point),
        .hit = true,
        .normal_from_solid_to_triangle = sat.normal,
        .penetration_depth_m = fmax(0.0, sat.depth)
    };
    return true;
}

const char* ball_convex_penetration_kind_3d_name(BallConvexPenetrationKind3D kind) {
    switch (kind) {
        case BALL_CONVEX_PENETRATION_3D_SEPARATED: return "separated";
        case BALL_CONVEX_PENETRATION_3D_TOUCHING: return "touching";
        case BALL_CONVEX_PENETRATION_3D_OVERLAP: return "overlap";
        case BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT: return "iteration_limit";
        case BALL_CONVEX_PENETRATION_3D_INVALID:
        default: return "invalid";
    }
}

static bool penetration_finite_vec3(BallCollisionVec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

bool ball_convex_penetration_result_3d_validate(
    const BallConvexPenetrationResult3D* result) {
    if (result == NULL ||
        result->kind < BALL_CONVEX_PENETRATION_3D_SEPARATED ||
        result->kind > BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT ||
        result->gjk_kind < BALL_GJK_INTERSECTION_3D_SEPARATED ||
        result->gjk_kind > BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT ||
        result->gjk_iterations <= 0 ||
        result->gjk_iterations > BALL_GJK_3D_MAX_ITERATION_LIMIT ||
        result->gjk_simplex_count <= 0 || result->gjk_simplex_count > 4 ||
        (result->gjk_analytic_recovery_used &&
            result->gjk_kind == BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT) ||
        result->tested_direction_count < 0 ||
        result->tested_direction_count > (result->polytope_sat_used ? BALL_CONVEX_PENETRATION_3D_COMPLETE_AXIS_LIMIT : BALL_CONVEX_PENETRATION_3D_MAX_DIRECTIONS) ||
        !penetration_finite_vec3(result->normal_from_a_to_b) ||
        !penetration_finite_vec3(result->support_a_m) ||
        !penetration_finite_vec3(result->support_b_m) ||
        !penetration_finite_vec3(result->solver_point_m) ||
        !isfinite(result->penetration_depth_m) || result->penetration_depth_m < 0.0)
        return false;
    if (result->kind != BALL_CONVEX_PENETRATION_3D_OVERLAP)
        return result->penetration_depth_m == 0.0;
    const BallCollisionVec3 midpoint = ball_collision_geometry_vec3_scale(
        ball_collision_geometry_vec3_add(result->support_a_m, result->support_b_m), 0.5);
    return (result->polytope_sat_used || result->gjk_kind == BALL_GJK_INTERSECTION_3D_OVERLAP) &&
        result->tested_direction_count > 0 && result->penetration_depth_m > 0.0 &&
        fabs(ball_collision_geometry_vec3_length(result->normal_from_a_to_b) - 1.0) <= 1.0e-6 &&
        ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(
            midpoint, result->solver_point_m)) <= 1.0e-6 *
                (1.0 + ball_collision_geometry_vec3_length(midpoint));
}

bool ball_convex_penetration_3d(const BallGjkShape3D* a, const BallGjkShape3D* b, int direction_limit, BallConvexPenetrationResult3D* out_result) {
    BallGjkResult3D gjk;
    BallCollisionVec3 directions[BALL_CONVEX_PENETRATION_3D_MAX_DIRECTIONS];
    int direction_count = 0;
    double best_depth = INFINITY;
    BallConvexPenetrationResult3D result = {0};
    if (out_result == NULL || !ball_gjk_shape_3d_validate(a) || !ball_gjk_shape_3d_validate(b)) return false;
    if (!ball_gjk_intersect_3d(a, b, 32, &gjk)) return false;
    result.gjk_kind = gjk.kind;
    result.gjk_iterations = gjk.iterations;
    result.gjk_simplex_count = gjk.simplex_count;
    result.gjk_analytic_recovery_used = gjk.analytic_recovery_used;
    if ((direction_limit<=0 || direction_limit>BALL_CONVEX_PENETRATION_3D_MAX_DIRECTIONS) &&
        complete_sat_supported(a) && complete_sat_supported(b)) {
        CompleteSatResult sat;
        if(!complete_sat(a,b,&sat))return false;
        result.polytope_sat_used=true;result.tested_direction_count=sat.axes;
        result.kind=sat.kind;result.penetration_depth_m=sat.depth;
        result.normal_from_a_to_b=sat.normal;result.support_a_m=sat.a;result.support_b_m=sat.b;
        if(sat.kind==BALL_CONVEX_PENETRATION_3D_OVERLAP){
            /* Keep established support tie-breaking when the support search
             * agrees with the independent full-vertex projection certificate. */
            BallCollisionVec3 pa,pb;
            if(!ball_gjk_shape_support_3d(a,sat.normal,&pa)||!ball_gjk_shape_support_3d(b,penetration_negate(sat.normal),&pb))return false;
            double projection=ball_collision_geometry_vec3_dot(ball_collision_geometry_vec3_sub(pa,pb),sat.normal);
            if(fabs(projection-sat.depth)<=BALL_CONVEX_PENETRATION_3D_EPSILON){result.support_a_m=pa;result.support_b_m=pb;}
        }
        result.solver_point_m=ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_add(result.support_a_m,result.support_b_m),.5);
        *out_result=result;return ball_convex_penetration_result_3d_validate(out_result);
    }
    if (gjk.kind == BALL_GJK_INTERSECTION_3D_SEPARATED) { result.kind = BALL_CONVEX_PENETRATION_3D_SEPARATED; *out_result = result; return ball_convex_penetration_result_3d_validate(out_result); }
    if (gjk.kind == BALL_GJK_INTERSECTION_3D_TOUCHING) { result.kind = BALL_CONVEX_PENETRATION_3D_TOUCHING; *out_result = result; return ball_convex_penetration_result_3d_validate(out_result); }
    /* A limited simplex search is inconclusive. Any support-projection gap
     * below is still a valid separation certificate, including for polytope
     * pairs whose GJK simplices cycle. Keep the original GJK diagnostics and
     * never infer overlap/touching from this bounded, possibly incomplete set. */
    const bool gjk_limited = gjk.kind == BALL_GJK_INTERSECTION_3D_ITERATION_LIMIT;
    if (direction_limit <= 0 || direction_limit > BALL_CONVEX_PENETRATION_3D_MAX_DIRECTIONS) direction_limit = BALL_CONVEX_PENETRATION_3D_DEFAULT_DIRECTIONS;
    const BallGjkShape3D* sphere = NULL;
    const BallGjkShape3D* polytope = NULL;
    if (a->kind == BALL_GJK_SHAPE_3D_SPHERE &&
        (b->kind == BALL_GJK_SHAPE_3D_BOX || b->kind == BALL_GJK_SHAPE_3D_HULL ||
            b->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET)) {
        sphere = a;
        polytope = b;
    } else if (b->kind == BALL_GJK_SHAPE_3D_SPHERE &&
        (a->kind == BALL_GJK_SHAPE_3D_BOX || a->kind == BALL_GJK_SHAPE_3D_HULL ||
            a->kind == BALL_GJK_SHAPE_3D_CONVEX_ASSET)) {
        sphere = b;
        polytope = a;
    }
    if (sphere != NULL) {
        BallPolytopeClosestPointResult3D closest;
        if (!ball_polytope_closest_point_3d(polytope, sphere->position_m,
                &closest) ||
            !penetration_add_direction(directions, &direction_count,
                closest.direction_from_point_to_surface, direction_limit))
            return false;
    }
    penetration_add_direction(directions, &direction_count, ball_collision_vec3(1,0,0), direction_limit);
    penetration_add_direction(directions, &direction_count, ball_collision_vec3(0,1,0), direction_limit);
    penetration_add_direction(directions, &direction_count, ball_collision_vec3(0,0,1), direction_limit);
    penetration_add_direction(directions, &direction_count, ball_collision_geometry_vec3_sub(b->position_m, a->position_m), direction_limit);
    penetration_add_shape_directions(a, directions, &direction_count, direction_limit);
    penetration_add_shape_directions(b, directions, &direction_count, direction_limit);
    BallCollisionVec3 edges_a[BALL_CONVEX_PENETRATION_3D_MAX_EDGE_DIRECTIONS], edges_b[BALL_CONVEX_PENETRATION_3D_MAX_EDGE_DIRECTIONS];
    int edge_count_a=0, edge_count_b=0;
    penetration_collect_edge_directions(a,edges_a,&edge_count_a);
    penetration_collect_edge_directions(b,edges_b,&edge_count_b);
    for (int i=0;i<edge_count_a && direction_count<direction_limit;++i)
        for (int j=0;j<edge_count_b && direction_count<direction_limit;++j)
            penetration_add_direction(directions,&direction_count,ball_collision_geometry_vec3_cross(edges_a[i],edges_b[j]),direction_limit);
    for (int i = 0; i < direction_count; ++i) {
        result.tested_direction_count = i + 1;
        BallCollisionVec3 n = directions[i];
        BallCollisionVec3 a_max, a_min, b_max, b_min;
        if (ball_collision_geometry_vec3_dot(ball_collision_geometry_vec3_sub(b->position_m, a->position_m), n) < 0.0) n = penetration_negate(n);
        if (!ball_gjk_shape_support_3d(a, n, &a_max) || !ball_gjk_shape_support_3d(a, penetration_negate(n), &a_min) ||
            !ball_gjk_shape_support_3d(b, n, &b_max) || !ball_gjk_shape_support_3d(b, penetration_negate(n), &b_min)) return false;
        const double a_to_b = ball_collision_geometry_vec3_dot(ball_collision_geometry_vec3_sub(a_max, b_min), n);
        const double b_to_a = ball_collision_geometry_vec3_dot(ball_collision_geometry_vec3_sub(b_max, a_min), n);
        const double depth = a_to_b < b_to_a ? a_to_b : b_to_a;
        if (!isfinite(depth) || depth < -BALL_CONVEX_PENETRATION_3D_EPSILON) { result.kind = BALL_CONVEX_PENETRATION_3D_SEPARATED; *out_result = result; return ball_convex_penetration_result_3d_validate(out_result); }
        if (depth < best_depth) {
            best_depth = depth;
            /* The shorter projection overlap determines which direction moves
             * A out of B.  Keep the normal and witnesses paired: a_to_b means
             * move A by -n, while b_to_a means move A by +n.  The previous
             * implementation changed witnesses without flipping the normal,
             * which made deep-overlap response direction inconsistent. */
            if (a_to_b < b_to_a) {
                result.normal_from_a_to_b = n;
                result.support_a_m = a_max;
                result.support_b_m = b_min;
            } else {
                result.normal_from_a_to_b = penetration_negate(n);
                result.support_a_m = a_min;
                result.support_b_m = b_max;
            }
        }
    }
    result.tested_direction_count = direction_count;
    if (gjk_limited) {
        result.kind = BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT;
        *out_result = result;
        return ball_convex_penetration_result_3d_validate(out_result);
    }
    if (!isfinite(best_depth) || direction_count == 0) { result.kind = BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT; *out_result = result; return ball_convex_penetration_result_3d_validate(out_result); }
    if (best_depth <= BALL_CONVEX_PENETRATION_3D_EPSILON) { result.kind = BALL_CONVEX_PENETRATION_3D_TOUCHING; *out_result = result; return ball_convex_penetration_result_3d_validate(out_result); }
    result.kind = BALL_CONVEX_PENETRATION_3D_OVERLAP;
    result.penetration_depth_m = best_depth;
    result.solver_point_m = ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_add(result.support_a_m, result.support_b_m), 0.5);
    *out_result = result;
    return ball_convex_penetration_result_3d_validate(out_result);
}
