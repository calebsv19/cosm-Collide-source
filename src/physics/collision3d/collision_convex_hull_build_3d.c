#include "physics/collision3d/collision_convex_hull_build_3d.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

typedef struct HullFace3D { size_t v[3]; BallCollisionVec3 normal; double offset; } HullFace3D;
typedef struct HullEdge3D { size_t a, b; } HullEdge3D;

static void fail(BallCollisionConvexHullBuild3DFailure value,
                 BallCollisionConvexHullBuild3DFailure* out) {
    if (out != NULL) *out = value;
}

static bool finite_vec(BallCollisionVec3 v) {
    return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

static int compare_point(const void* lhs, const void* rhs) {
    const BallCollisionVec3* a = lhs; const BallCollisionVec3* b = rhs;
    if (a->x < b->x) return -1; if (a->x > b->x) return 1;
    if (a->y < b->y) return -1; if (a->y > b->y) return 1;
    if (a->z < b->z) return -1; if (a->z > b->z) return 1;
    return 0;
}

static double distance_squared(BallCollisionVec3 a, BallCollisionVec3 b) {
    const BallCollisionVec3 d = ball_collision_geometry_vec3_sub(a, b);
    return ball_collision_geometry_vec3_dot(d, d);
}

static bool make_face(const BallCollisionVec3* points, size_t a, size_t b,
                      size_t c, BallCollisionVec3 interior, double epsilon,
                      HullFace3D* out) {
    HullFace3D face = {.v={a,b,c}};
    BallCollisionVec3 normal = ball_collision_geometry_vec3_cross(
        ball_collision_geometry_vec3_sub(points[b], points[a]),
        ball_collision_geometry_vec3_sub(points[c], points[a]));
    const double length = ball_collision_geometry_vec3_length(normal);
    if (!(length > epsilon) || !isfinite(length)) return false;
    normal = ball_collision_geometry_vec3_scale(normal, 1.0 / length);
    if (ball_collision_geometry_vec3_dot(normal,
            ball_collision_geometry_vec3_sub(interior, points[a])) > 0.0) {
        const size_t swap = face.v[1]; face.v[1] = face.v[2]; face.v[2] = swap;
        normal = ball_collision_geometry_vec3_scale(normal, -1.0);
    }
    face.normal = normal;
    face.offset = ball_collision_geometry_vec3_dot(normal, points[face.v[0]]);
    *out = face;
    return true;
}

static double face_distance(const HullFace3D* face, BallCollisionVec3 point) {
    return ball_collision_geometry_vec3_dot(face->normal, point) - face->offset;
}

static bool horizon_add(HullEdge3D* edges, size_t* count, size_t capacity,
                        size_t a, size_t b) {
    for (size_t i = 0; i < *count; ++i) {
        if (edges[i].a == b && edges[i].b == a) {
            edges[i] = edges[--(*count)];
            return true;
        }
    }
    if (*count >= capacity) return false;
    edges[(*count)++] = (HullEdge3D){a,b};
    return true;
}

static void canonicalize_face(HullFace3D* face) {
    if (face->v[1] < face->v[0] && face->v[1] < face->v[2]) {
        const size_t a=face->v[0], b=face->v[1], c=face->v[2];
        face->v[0]=b; face->v[1]=c; face->v[2]=a;
    } else if (face->v[2] < face->v[0]) {
        const size_t a=face->v[0], b=face->v[1], c=face->v[2];
        face->v[0]=c; face->v[1]=a; face->v[2]=b;
    }
}

static int compare_face(const void* lhs, const void* rhs) {
    const HullFace3D* a=lhs; const HullFace3D* b=rhs;
    for (int i=0;i<3;++i) { if(a->v[i]<b->v[i])return -1; if(a->v[i]>b->v[i])return 1; }
    return 0;
}

bool ball_collision_convex_hull_build_3d_from_points(
    const char* asset_id, const BallCollisionVec3* input, size_t input_count,
    BallCollisionConvexAsset3D* out_asset,
    BallCollisionConvexHullBuild3DFailure* out_failure) {
    fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_NONE, out_failure);
    if (asset_id == NULL || asset_id[0] == '\0' || input == NULL ||
        input_count < 4 || out_asset == NULL) {
        fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_INVALID_INPUT, out_failure); return false;
    }
    BallCollisionVec3* points = malloc(input_count * sizeof(*points));
    if (points == NULL) { fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_ALLOCATION,out_failure); return false; }
    for (size_t i=0;i<input_count;++i) { if(!finite_vec(input[i])) { free(points); fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_INVALID_INPUT,out_failure); return false; } points[i]=input[i]; }
    qsort(points,input_count,sizeof(*points),compare_point);
    size_t count=0;
    for(size_t i=0;i<input_count;++i) if(count==0 || compare_point(&points[i],&points[count-1])!=0) points[count++]=points[i];
    if(count<4){free(points);fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_INSUFFICIENT_POINTS,out_failure);return false;}
    BallCollisionAabb3D bounds={.min_m=points[0],.max_m=points[0]};
    for(size_t i=1;i<count;++i){
        bounds.min_m.x=fmin(bounds.min_m.x,points[i].x);bounds.min_m.y=fmin(bounds.min_m.y,points[i].y);bounds.min_m.z=fmin(bounds.min_m.z,points[i].z);
        bounds.max_m.x=fmax(bounds.max_m.x,points[i].x);bounds.max_m.y=fmax(bounds.max_m.y,points[i].y);bounds.max_m.z=fmax(bounds.max_m.z,points[i].z);
    }
    const double scale=ball_collision_geometry_vec3_length(ball_collision_geometry_vec3_sub(bounds.max_m,bounds.min_m));
    const double epsilon=1e-10*(1.0+scale);
    size_t i0=0,i1=1,i2=0,i3=0; double best=0.0;
    for(size_t i=1;i<count;++i){double d=distance_squared(points[i],points[i0]);if(d>best){best=d;i1=i;}}
    if(!(best>epsilon*epsilon)){free(points);fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_INSUFFICIENT_POINTS,out_failure);return false;}
    BallCollisionVec3 line=ball_collision_geometry_vec3_sub(points[i1],points[i0]); best=0.0;
    for(size_t i=0;i<count;++i){BallCollisionVec3 c=ball_collision_geometry_vec3_cross(line,ball_collision_geometry_vec3_sub(points[i],points[i0]));double d=ball_collision_geometry_vec3_dot(c,c);if(d>best){best=d;i2=i;}}
    if(!(best>epsilon*epsilon)){free(points);fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_COLLINEAR,out_failure);return false;}
    BallCollisionVec3 plane=ball_collision_geometry_vec3_cross(ball_collision_geometry_vec3_sub(points[i1],points[i0]),ball_collision_geometry_vec3_sub(points[i2],points[i0])); best=0.0;
    for(size_t i=0;i<count;++i){double d=fabs(ball_collision_geometry_vec3_dot(plane,ball_collision_geometry_vec3_sub(points[i],points[i0])));if(d>best){best=d;i3=i;}}
    if(!(best>epsilon*ball_collision_geometry_vec3_length(plane))){free(points);fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_COPLANAR,out_failure);return false;}
    const BallCollisionVec3 interior=ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_add(ball_collision_geometry_vec3_add(points[i0],points[i1]),ball_collision_geometry_vec3_add(points[i2],points[i3])),0.25);
    const size_t capacity=8*count+32; HullFace3D* faces=calloc(capacity,sizeof(*faces)); HullFace3D* next=calloc(capacity,sizeof(*next)); HullEdge3D* horizon=calloc(3*capacity,sizeof(*horizon)); bool* visible=calloc(capacity,sizeof(*visible));
    if(!faces||!next||!horizon||!visible){free(points);free(faces);free(next);free(horizon);free(visible);fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_ALLOCATION,out_failure);return false;}
    size_t face_count=0; const size_t tetra[4][3]={{i0,i1,i2},{i0,i3,i1},{i0,i2,i3},{i1,i3,i2}};
    for(int f=0;f<4;++f) if(!make_face(points,tetra[f][0],tetra[f][1],tetra[f][2],interior,epsilon,&faces[face_count++])) goto topology;
    for(size_t p=0;p<count;++p){
        size_t visible_count=0; for(size_t f=0;f<face_count;++f){visible[f]=face_distance(&faces[f],points[p])>epsilon;if(visible[f])++visible_count;}
        if(visible_count==0)continue;
        size_t horizon_count=0,next_count=0;
        for(size_t f=0;f<face_count;++f){if(!visible[f])next[next_count++]=faces[f];else for(int e=0;e<3;++e)if(!horizon_add(horizon,&horizon_count,3*capacity,faces[f].v[e],faces[f].v[(e+1)%3]))goto topology;}
        if(horizon_count<3||next_count+horizon_count>capacity)goto topology;
        for(size_t e=0;e<horizon_count;++e)if(!make_face(points,horizon[e].b,horizon[e].a,p,interior,epsilon,&next[next_count++]))goto topology;
        HullFace3D* swap=faces;faces=next;next=swap;face_count=next_count;
    }
    for(size_t f=0;f<face_count;++f)canonicalize_face(&faces[f]); qsort(faces,face_count,sizeof(*faces),compare_face);
    bool* used=calloc(count,sizeof(*used));size_t* remap=malloc(count*sizeof(*remap));
    if(!used||!remap){free(used);free(remap);fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_ALLOCATION,out_failure);goto cleanup;}
    for(size_t f=0;f<face_count;++f)for(int j=0;j<3;++j)used[faces[f].v[j]]=true;
    size_t used_count=0;for(size_t i=0;i<count;++i)if(used[i])remap[i]=used_count++;
    CoreMeshAssetRuntimeVertex* vertices=calloc(used_count,sizeof(*vertices));CoreMeshAssetRuntimeTriangle* triangles=calloc(face_count,sizeof(*triangles));
    if(!vertices||!triangles){free(vertices);free(triangles);free(used);free(remap);fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_ALLOCATION,out_failure);goto cleanup;}
    for(size_t i=0;i<count;++i)if(used[i])vertices[remap[i]].position=(CoreObjectVec3){points[i].x,points[i].y,points[i].z};
    for(size_t f=0;f<face_count;++f){triangles[f].a=remap[faces[f].v[0]];triangles[f].b=remap[faces[f].v[1]];triangles[f].c=remap[faces[f].v[2]];strcpy(triangles[f].surface_group_id,"collision");}
    CoreMeshAssetRuntimeDocument document={0};strncpy(document.contract.asset_id,asset_id,sizeof(document.contract.asset_id)-1);document.contract.asset_type=CORE_MESH_ASSET_TYPE_SOLID_MESH;document.contract.vertex_count=document.vertex_count=used_count;document.contract.triangle_count=document.triangle_count=face_count;document.contract.local_bounds=(CoreMeshAssetBounds3){.min={bounds.min_m.x,bounds.min_m.y,bounds.min_m.z},.max={bounds.max_m.x,bounds.max_m.y,bounds.max_m.z}};document.vertices=vertices;document.triangles=triangles;
    BallCollisionMeshSource3D source={0};BallCollisionMeshSource3DFailure source_failure;BallCollisionConvexAsset3DFailure asset_failure;
    bool ok=ball_collision_mesh_source_3d_from_runtime_document(&document,&source,&source_failure)&&ball_collision_convex_asset_3d_from_mesh_source(&source,out_asset,&asset_failure);
    free(vertices);free(triangles);free(used);free(remap);
    if(!ok){fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_ASSET,out_failure);goto cleanup;}
    free(points);free(faces);free(next);free(horizon);free(visible);return true;
topology: fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_TOPOLOGY,out_failure);
cleanup: free(points);free(faces);free(next);free(horizon);free(visible);return false;
}

bool ball_collision_convex_hull_build_3d_from_mesh_source(const BallCollisionMeshSource3D* source,BallCollisionConvexAsset3D* out,BallCollisionConvexHullBuild3DFailure* failure){
    if(!ball_collision_mesh_source_3d_validate(source)){fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_INVALID_INPUT,failure);return false;}
    BallCollisionVec3* points=malloc(source->vertex_count*sizeof(*points));if(!points){fail(BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_ALLOCATION,failure);return false;}
    for(size_t i=0;i<source->vertex_count;++i)points[i]=ball_collision_vec3(source->vertices[i].position.x,source->vertices[i].position.y,source->vertices[i].position.z);
    bool ok=ball_collision_convex_hull_build_3d_from_points(source->asset_id,points,source->vertex_count,out,failure);free(points);return ok;
}

const char* ball_collision_convex_hull_build_3d_failure_name(BallCollisionConvexHullBuild3DFailure f){switch(f){case BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_NONE:return"none";case BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_INVALID_INPUT:return"invalid_input";case BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_ALLOCATION:return"allocation";case BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_INSUFFICIENT_POINTS:return"insufficient_points";case BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_COLLINEAR:return"collinear";case BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_COPLANAR:return"coplanar";case BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_TOPOLOGY:return"topology";case BALL_COLLISION_CONVEX_HULL_BUILD_3D_FAILURE_ASSET:return"asset";}return"unknown";}
