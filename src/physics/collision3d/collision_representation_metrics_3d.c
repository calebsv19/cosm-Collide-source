#include "physics/collision3d/collision_representation_metrics_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static BallCollisionVec3 transpose_mul(BallCollisionMat3D m, BallCollisionVec3 v) {
    return ball_collision_vec3(m.m[0][0]*v.x+m.m[1][0]*v.y+m.m[2][0]*v.z,
                               m.m[0][1]*v.x+m.m[1][1]*v.y+m.m[2][1]*v.z,
                               m.m[0][2]*v.x+m.m[1][2]*v.y+m.m[2][2]*v.z);
}

static BallCollisionVec3 quat_inverse_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    BallCollisionVec3 u = {-q.x,-q.y,-q.z};
    BallCollisionVec3 t = ball_collision_geometry_vec3_scale(
        ball_collision_geometry_vec3_cross(u,v), 2.0);
    return ball_collision_geometry_vec3_add(
        v, ball_collision_geometry_vec3_add(
            ball_collision_geometry_vec3_scale(t,q.w),
            ball_collision_geometry_vec3_cross(u,t)));
}

static bool point_inside_asset(const BallCollisionConvexAsset3D* asset,
                               BallCollisionVec3 point) {
    for (size_t i = 0; i < asset->face_count; ++i) {
        const BallCollisionConvexAssetFace3D* face = &asset->faces[i];
        BallCollisionVec3 origin = asset->local_vertices[face->vertex_indices[0]];
        if (ball_collision_geometry_vec3_dot(
                face->outward_normal,
                ball_collision_geometry_vec3_sub(point, origin)) > 1e-8)
            return false;
    }
    return true;
}

static size_t compound_coverage(const BallCollisionCompoundAsset3D* compound,
                                BallCollisionVec3 principal_point) {
    size_t count = 0;
    for (size_t i = 0; i < compound->child_count; ++i) {
        const BallCollisionCompoundChild3D* child = &compound->children[i];
        BallCollisionVec3 translated = ball_collision_geometry_vec3_sub(
            principal_point, child->local_position_m);
        if (point_inside_asset(child->asset,
                quat_inverse_rotate(child->local_orientation, translated)))
            ++count;
    }
    return count;
}

static double point_surface_distance(const BallCollisionConvexAsset3D* asset,
                                     BallCollisionVec3 point) {
    double nearest = INFINITY;
    double maximum_signed = -INFINITY;
    for (size_t i = 0; i < asset->face_count; ++i) {
        const BallCollisionConvexAssetFace3D* face = &asset->faces[i];
        BallCollisionVec3 origin = asset->local_vertices[face->vertex_indices[0]];
        const double signed_distance = ball_collision_geometry_vec3_dot(
            face->outward_normal,
            ball_collision_geometry_vec3_sub(point, origin));
        nearest = fmin(nearest, fabs(signed_distance));
        maximum_signed = fmax(maximum_signed, signed_distance);
    }
    return maximum_signed > 0 ? maximum_signed : nearest;
}

static void measure_compiler_surface(const BallCollisionRepresentationSet3D* set,
                                     BallCollisionRepresentationMetrics3D* output) {
    const BallCollisionCompoundAsset3D* compound = set->views[1].compound;
    const BallCollisionAabb3D bounds = set->source.local_bounds;
    const double dx=bounds.max_m.x-bounds.min_m.x,dy=bounds.max_m.y-bounds.min_m.y,dz=bounds.max_m.z-bounds.min_m.z;
    const double tolerance = sqrt(dx*dx+dy*dy+dz*dz) *
        set->fixture->compiler_surface_tolerance_relative;
    size_t covered=0, ambiguous=0;
    for(size_t i=0;i<set->source.triangle_count;++i){const CoreMeshAssetRuntimeTriangle*t=&set->source.triangles[i];CoreObjectVec3 a=set->source.vertices[t->a].position,b=set->source.vertices[t->b].position,c=set->source.vertices[t->c].position;BallCollisionVec3 source={(a.x+b.x+c.x)/3,(a.y+b.y+c.y)/3,(a.z+b.z+c.z)/3};BallCollisionVec3 principal=transpose_mul(set->source_principal_frame.principal_to_source,ball_collision_geometry_vec3_sub(source,set->source_principal_frame.source_center_m));double nearest=INFINITY;size_t matches=0;for(size_t child_index=0;child_index<compound->child_count;++child_index){const BallCollisionCompoundChild3D*child=&compound->children[child_index];BallCollisionVec3 local=quat_inverse_rotate(child->local_orientation,ball_collision_geometry_vec3_sub(principal,child->local_position_m));double d=point_surface_distance(child->asset,local);nearest=fmin(nearest,d);if(d<=tolerance)++matches;}output->compiler_surface_plane_error_m=fmax(output->compiler_surface_plane_error_m,nearest);if(nearest<=tolerance)++covered;if(matches>1)++ambiguous;}
    output->compiler_triangle_coverage_ratio=set->source.triangle_count?(double)covered/set->source.triangle_count:0;output->compiler_triangle_ambiguous_ratio=set->source.triangle_count?(double)ambiguous/set->source.triangle_count:0;
}

static void source_bounds_2d(const BallCollisionRepresentationFixture3D* fixture,
                             double* min_x,double* min_y,double* max_x,double* max_y) {
    *min_x=*min_y=INFINITY;*max_x=*max_y=-INFINITY;
    for(size_t i=0;i<fixture->outline_count;++i){
        *min_x=fmin(*min_x,fixture->outline[i].x);*min_y=fmin(*min_y,fixture->outline[i].y);
        *max_x=fmax(*max_x,fixture->outline[i].x);*max_y=fmax(*max_y,fixture->outline[i].y);
    }
    const double padx=(*max_x-*min_x)*.08,pady=(*max_y-*min_y)*.08;
    *min_x-=padx;*max_x+=padx;*min_y-=pady;*max_y+=pady;
}

static BallCollisionVec3 source_to_principal(const BallCollisionRepresentationSet3D*set,BallCollisionRepresentationPoint2D p){
    BallCollisionVec3 source={p.x,0,-p.y};
    return transpose_mul(set->source_principal_frame.principal_to_source,
        ball_collision_geometry_vec3_sub(source,set->source_principal_frame.source_center_m));
}

static uint64_t fnv_byte(uint64_t hash,unsigned char value){hash^=value;return hash*UINT64_C(1099511628211);}

static bool measure_role(const BallCollisionRepresentationSet3D*set,const BallCollisionRepresentationView3D*view,BallCollisionRepresentationRoleMetrics3D*out,unsigned char*pixels){
    double minx,miny,maxx,maxy;source_bounds_2d(set->fixture,&minx,&miny,&maxx,&maxy);memset(out,0,sizeof(*out));out->child_count=view->child_count;uint64_t hash=UINT64_C(1469598103934665603);
    for(size_t y=0;y<BALL_COLLISION_REPRESENTATION_METRICS_3D_GRID;++y)for(size_t x=0;x<BALL_COLLISION_REPRESENTATION_METRICS_3D_GRID;++x){
        BallCollisionRepresentationPoint2D p={minx+(x+.5)*(maxx-minx)/BALL_COLLISION_REPRESENTATION_METRICS_3D_GRID,miny+(y+.5)*(maxy-miny)/BALL_COLLISION_REPRESENTATION_METRICS_3D_GRID};
        bool source=ball_collision_representation_fixture_3d_point_inside_source(set->fixture,p);size_t coverage=compound_coverage(view->compound,source_to_principal(set,p));bool occupied=coverage>0;unsigned char pixel=occupied?255:0;if(pixels)pixels[y*BALL_COLLISION_REPRESENTATION_METRICS_3D_GRID+x]=pixel;hash=fnv_byte(hash,pixel);
        if(source){++out->source_samples;if(!occupied)++out->gap_samples;}else{++out->exterior_samples;if(occupied)++out->fill_samples;}if(coverage>1)++out->multiply_covered_samples;
    }
    out->gap_ratio=out->source_samples?(double)out->gap_samples/out->source_samples:1;out->fill_ratio=out->exterior_samples?(double)out->fill_samples/out->exterior_samples:1;out->overlap_ratio=(double)out->multiply_covered_samples/(BALL_COLLISION_REPRESENTATION_METRICS_3D_GRID*BALL_COLLISION_REPRESENTATION_METRICS_3D_GRID);out->silhouette_mismatch_ratio=(double)(out->gap_samples+out->fill_samples)/(BALL_COLLISION_REPRESENTATION_METRICS_3D_GRID*BALL_COLLISION_REPRESENTATION_METRICS_3D_GRID);out->silhouette_hash=hash;
    double sum=0;for(size_t i=0;i<view->compound->child_count;++i)sum+=view->compound->children[i].asset->volume_m3;out->aggregate_child_volume_bias=fabs(sum-set->source_unit_mass.volume_m3)/set->source_unit_mass.volume_m3;
    out->cavity_probe_clear=compound_coverage(view->compound,source_to_principal(set,set->fixture->cavity_probe))==0;return true;
}

bool ball_collision_representation_metrics_3d_measure(const BallCollisionRepresentationSet3D*set,BallCollisionRepresentationMetrics3D*out){
    if(!set||!out)return false;memset(out,0,sizeof(*out));for(size_t i=0;i<3;++i)if(!measure_role(set,&set->views[i],&out->roles[i],NULL))return false;
    out->roles[0].silhouette_mismatch_ratio=(double)(out->roles[0].gap_samples+out->roles[0].fill_samples)/(96*96);
    out->reference_exact=out->roles[0].gap_ratio<=.002&&out->roles[0].fill_ratio<=.002&&out->roles[0].overlap_ratio<=.002;
    const BallCollisionRepresentationRoleMetrics3D*c=&out->roles[1];const BallCollisionRepresentationFixture3D*f=set->fixture;
    out->compiler_within_fixture_thresholds=c->child_count>=f->expected_compiler_child_min&&c->child_count<=f->expected_compiler_child_max&&c->gap_ratio<=f->compiler_gap_ratio_max&&c->fill_ratio<=f->compiler_fill_ratio_max&&c->overlap_ratio<=f->compiler_overlap_ratio_max&&c->silhouette_mismatch_ratio<=f->compiler_silhouette_mismatch_max&&(!f->cavity_required||c->cavity_probe_clear);
    measure_compiler_surface(set,out);
    out->compiler_within_fixture_thresholds =
        out->compiler_within_fixture_thresholds &&
        out->compiler_triangle_coverage_ratio >=
            f->compiler_triangle_coverage_min &&
        out->compiler_triangle_ambiguous_ratio <=
            f->compiler_triangle_ambiguous_max;
    out->common_source_body=ball_collision_representation_set_3d_validate_common_source_body(set,1e-8);out->capacity_within_runtime_limit=set->reference.part_count<=BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN&&c->child_count<=BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN;return true;
}

bool ball_collision_representation_metrics_3d_write_silhouette_pgm(const BallCollisionRepresentationSet3D*set,BallCollisionRepresentationRole3D role,const char*path){if(!set||role<0||role>2||!path)return false;unsigned char pixels[96*96];BallCollisionRepresentationRoleMetrics3D metrics;if(!measure_role(set,&set->views[role],&metrics,pixels))return false;FILE*f=fopen(path,"wb");if(!f)return false;bool ok=fprintf(f,"P5\n96 96\n255\n")>0&&fwrite(pixels,1,sizeof(pixels),f)==sizeof(pixels)&&fclose(f)==0;if(!ok)fclose(f);return ok;}

bool ball_collision_representation_metrics_3d_write_source_silhouette_pgm(const BallCollisionRepresentationSet3D*set,const char*path){if(!set||!path)return false;unsigned char pixels[96*96];double minx,miny,maxx,maxy;source_bounds_2d(set->fixture,&minx,&miny,&maxx,&maxy);for(size_t y=0;y<96;++y)for(size_t x=0;x<96;++x){BallCollisionRepresentationPoint2D p={minx+(x+.5)*(maxx-minx)/96,miny+(y+.5)*(maxy-miny)/96};pixels[y*96+x]=ball_collision_representation_fixture_3d_point_inside_source(set->fixture,p)?255:0;}FILE*f=fopen(path,"wb");if(!f)return false;bool ok=fprintf(f,"P5\n96 96\n255\n")>0&&fwrite(pixels,1,sizeof(pixels),f)==sizeof(pixels)&&fclose(f)==0;if(!ok)fclose(f);return ok;}
