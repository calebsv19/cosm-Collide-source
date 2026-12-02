#include "physics/collision3d/collision_child_mask_3d.h"
#include "physics/collision3d/collision_representation_limits_3d.h"
#include "physics/collision3d/collision_geometry_certificate_3d.h"
#include <float.h>
#include <math.h>
#include <stdint.h>
#include <string.h>
static BallCollisionVec3 add(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_add(a,b);}
static BallCollisionVec3 sub(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_sub(a,b);}
static BallCollisionVec3 mul(BallCollisionVec3 a,double x){return ball_collision_geometry_vec3_scale(a,x);}
static double length(BallCollisionVec3 a){return hypot(hypot(a.x,a.y),a.z);}
static double margin(const BallGeometryOracleSet3D *s) {
    double result=0;for(size_t i=0;i<s->count;i++)result=fmax(result,s->children[i].numeric_margin_m);return result;
}
static bool valid(const BallGeometryOracleSet3D *s,const BallGeometryCertificateConfig3D *c) {
    return s&&s->children&&s->count&&s->count<=BALL_COLLISION_COMPLEX_CHILDREN_3D&&c&&isfinite(c->tolerance_m)&&c->tolerance_m>0&&
        c->max_depth>0&&c->max_depth<=48&&c->max_cells>0&&c->max_cells<=1048576&&
        ball_collision_aabb_3d_validate(&s->bounds);
}
static bool point(const BallGeometryOracleSet3D *s,BallCollisionVec3 p,
    BallSourceGeometryBudget3D *b,double *d) {
    return ball_source_geometry_oracle_3d_union(s->children,s->count,p,b,d);
}
static bool cell(BallGeometryCertificate3D *r,const BallGeometryCertificateConfig3D *c,unsigned depth) {
    if(r->cells>=c->max_cells||depth>c->max_depth)return false;
    ++r->cells;return true;
}
static bool triangle_cover(const BallGeometryOracleSet3D *to,BallCollisionVec3 a,
    BallCollisionVec3 b,BallCollisionVec3 c,unsigned depth,const BallGeometryCertificateConfig3D *config,
    BallSourceGeometryBudget3D *budget,BallGeometryCertificate3D *r) {
    if(!cell(r,config,depth))return false;
    BallCollisionVec3 vertices[]={a,b,c};
    for(size_t i=0;i<to->count;i++) {
        bool contained;
        if(!ball_source_geometry_oracle_3d_contains(&to->children[i],vertices,3,budget,&contained))return false;
        if(contained) {r->certified_upper_m=fmax(r->certified_upper_m,4*margin(to));return true;}
    }
    BallCollisionVec3 p=mul(add(add(a,b),c),1.0/3);double d;
    if(!point(to,p,budget,&d))return false;
    double error=margin(to),radius=fmax(length(sub(p,a)),fmax(length(sub(p,b)),length(sub(p,c))));
    if(d-error>config->tolerance_m) {
        r->witness_lower_m=d-error;r->witness_m=p;r->status=BALL_GEOMETRY_CERTIFICATE_WITNESS_FAILURE;return false;
    }
    for(size_t i=0;i<to->count;i++) {
        BallSourceGeometryPoint3D nearest;bool covered;
        if(!ball_source_geometry_oracle_3d_point(&to->children[i],p,budget,&nearest)||
           !ball_source_geometry_oracle_3d_triangle_covers(&to->children[i],nearest.closest_triangle,vertices,
                config->tolerance_m,budget,&covered))return false;
        if(covered) {r->certified_upper_m=fmax(r->certified_upper_m,config->tolerance_m);return true;}
    }
    if(d+radius+error<=config->tolerance_m) {
        r->certified_upper_m=fmax(r->certified_upper_m,fmax(0,d+radius+error));return true;
    }
    if(depth==config->max_depth)return false;
    double ab=length(sub(a,b)),bc=length(sub(b,c)),ca=length(sub(c,a));
    if(ab>=bc&&ab>=ca) {BallCollisionVec3 m=mul(add(a,b),.5);
        return triangle_cover(to,a,m,c,depth+1,config,budget,r)&&triangle_cover(to,m,b,c,depth+1,config,budget,r);}
    if(bc>=ca) {BallCollisionVec3 m=mul(add(b,c),.5);
        return triangle_cover(to,a,b,m,depth+1,config,budget,r)&&triangle_cover(to,a,m,c,depth+1,config,budget,r);}
    BallCollisionVec3 m=mul(add(c,a),.5);
    return triangle_cover(to,a,b,m,depth+1,config,budget,r)&&triangle_cover(to,m,b,c,depth+1,config,budget,r);
}
static bool region_cover(const BallGeometryOracleSet3D *,const BallGeometryOracleSet3D *,
    const BallGeometryCertificateConfig3D *,BallSourceGeometryBudget3D *,BallGeometryCertificate3D *,bool *);
bool ball_geometry_certificate_3d_surface(const BallGeometryOracleSet3D *from,
    const BallGeometryOracleSet3D *to,const BallGeometryCertificateConfig3D *config,
    BallSourceGeometryBudget3D *budget,BallGeometryCertificate3D *out) {
    if(!out||!valid(from,config)||!valid(to,config)||!budget)return false;
    BallGeometryCertificate3D r={0};bool covered=true;
    if(to->count>64){
        /* The partition proof checks every clipped ORIGINAL surface polygon,
         * in addition to its solid proof. Reuse that same bounded certificate
         * for directed surface coverage; never infer coverage from samples. */
        bool regions=false;
        if(!region_cover(from,to,config,budget,&r,&regions)){*out=r;return true;}
        if(regions){r.status=BALL_GEOMETRY_CERTIFICATE_WITHIN_BOUND;r.certified_upper_m=config->tolerance_m;*out=r;return true;}
    }
    for(size_t child=0;child<from->count;child++) {
        const BallCollisionMeshSource3D *s=from->children[child].bvh.source;
        for(size_t t=0;t<s->triangle_count;t++) {
            CoreMeshAssetRuntimeTriangle f=s->triangles[t];size_t ids[]={f.a,f.b,f.c};BallCollisionVec3 p[3];
            for(int k=0;k<3;k++) {CoreObjectVec3 v=s->vertices[ids[k]].position;p[k]=(BallCollisionVec3){v.x,v.y,v.z};}
            ++r.source_triangles;
            if(!triangle_cover(to,p[0],p[1],p[2],0,config,budget,&r)) {
                covered=false;
                if(r.status==BALL_GEOMETRY_CERTIFICATE_WITNESS_FAILURE || budget->failure || r.cells>=config->max_cells){*out=r;return true;}
            }
        }
    }
    if(covered)r.status=BALL_GEOMETRY_CERTIFICATE_WITHIN_BOUND;*out=r;return true;
}
#include "physics/collision3d/collision_geometry_union_cover_3d.inc"
#include "physics/collision3d/collision_geometry_source_cell_3d.inc"
#include "physics/collision3d/collision_geometry_region_cover_3d.inc"
static bool volume_cover(const BallGeometryOracleSet3D *from,const BallGeometryOracleSet3D *to,
    BallCollisionAabb3D bounds,unsigned depth,const BallGeometryCertificateConfig3D *c,
    BallSourceGeometryBudget3D *budget,BallGeometryCertificate3D *r) {
    if(!cell(r,c,depth))return false;
    BallCollisionVec3 corners[8];
    for(int k=0;k<8;k++)corners[k]=(BallCollisionVec3){k&1?bounds.max_m.x:bounds.min_m.x,
        k&2?bounds.max_m.y:bounds.min_m.y,k&4?bounds.max_m.z:bounds.min_m.z};
    for(size_t i=0;i<to->count;i++) {
        bool contained;
        if(!ball_source_geometry_oracle_3d_contains(&to->children[i],corners,8,budget,&contained))return false;
        if(contained){r->certified_upper_m=fmax(r->certified_upper_m,4*margin(to));return true;}
    }
    for(size_t i=0;i<to->count;i++) {
        bool covered=false;
        if(!ball_source_geometry_oracle_3d_convex_covers(&to->children[i],corners,8,c->tolerance_m,budget,&covered))return false;
        if(covered){r->certified_upper_m=fmax(r->certified_upper_m,c->tolerance_m);return true;}
    }
    BallCollisionVec3 p=mul(add(bounds.min_m,bounds.max_m),.5),span=sub(bounds.max_m,bounds.min_m);
    double radius=length(span)*.5,origin,target;
    if(!point(from,p,budget,&origin))return false;
    if(origin-radius>margin(from))return true; /* Entire cell outside every origin solid. */
    if(origin>margin(from)) {
        bool outside=true;
        for(size_t i=0;i<from->count&&outside;i++) {
            BallSourceGeometryPoint3D q;bool boundary;
            /* A singleton's signed distance was already queried above. */
            if(from->count==1)q.signed_distance_m=origin;
            else if(!ball_source_geometry_oracle_3d_point(&from->children[i],p,budget,&q))return false;
            if(!ball_source_geometry_oracle_3d_boundary_in_open_box(&from->children[i],bounds,budget,&boundary))return false;
            outside=q.signed_distance_m>margin(from)&&!boundary;
        }
        if(outside)return true;
    }
    bool carrier_covered=false;
    if(!source_cell_cover(from,to,corners,bounds,depth,c,budget,r,&carrier_covered))return false;
    if(carrier_covered){r->certified_upper_m=fmax(r->certified_upper_m,c->tolerance_m);return true;}
    bool union_covered=false;
    if(!union_box_cover(to,corners,bounds,depth,c,budget,r,&union_covered))return false;
    if(union_covered){r->certified_upper_m=fmax(r->certified_upper_m,c->tolerance_m);return true;}
    if(!point(to,p,budget,&target))return false;
    if(origin < -margin(from)&&target-margin(to)>c->tolerance_m) {
        r->status=BALL_GEOMETRY_CERTIFICATE_WITNESS_FAILURE;r->witness_m=p;
        r->witness_lower_m=target-margin(to);return false;
    }
    for(size_t i=0;i<to->count;i++) {
        BallSourceGeometryPoint3D q;bool boundary;
        /* An interior center must lie in the child's exact vertex bounds. */
        BallCollisionAabb3D b=to->children[i].bvh.source->local_bounds;
        if(p.x<b.min_m.x||p.x>b.max_m.x||p.y<b.min_m.y||p.y>b.max_m.y||p.z<b.min_m.z||p.z>b.max_m.z)continue;
        if(!ball_source_geometry_oracle_3d_point(&to->children[i],p,budget,&q))return false;
        if(q.signed_distance_m>=-margin(to))continue;
        double inset=fmin(c->tolerance_m/(4*sqrt(3)),fmin(span.x,fmin(span.y,span.z))/4);
        BallCollisionAabb3D inner={add(bounds.min_m,(BallCollisionVec3){inset,inset,inset}),
            sub(bounds.max_m,(BallCollisionVec3){inset,inset,inset})};
        if(!ball_source_geometry_oracle_3d_boundary_in_open_box(&to->children[i],inner,budget,&boundary))return false;
        /* No boundary in this connected inner box and an interior center
         * imply the inner box is inside. Clamping any original-box point
         * into it moves at most sqrt(3)*inset, a directed-distance bound. */
        if(!boundary){r->certified_upper_m=fmax(r->certified_upper_m,sqrt(3)*inset+margin(to));return true;}
    }
    if(target+radius+margin(to)<=c->tolerance_m) {
        r->certified_upper_m=fmax(r->certified_upper_m,fmax(0,target+radius+margin(to)));return true;
    }
    if(depth==c->max_depth)return false;
    BallCollisionAabb3D left=bounds,right=bounds;
    if(span.x>=span.y&&span.x>=span.z){left.max_m.x=right.min_m.x=p.x;}
    else if(span.y>=span.z){left.max_m.y=right.min_m.y=p.y;}
    else {left.max_m.z=right.min_m.z=p.z;}
    /* An unresolved subcell is not a counterexample, nor a proof that later
     * cells cannot contain one. Keep searching under the same finite budget;
     * any unresolved branch still prevents a final WITHIN_BOUND result. */
    bool left_ok=volume_cover(from,to,left,depth+1,c,budget,r);
    if(!left_ok && (r->status==BALL_GEOMETRY_CERTIFICATE_WITNESS_FAILURE || budget->failure || r->cells>=c->max_cells))return false;
    bool right_ok=volume_cover(from,to,right,depth+1,c,budget,r);
    return left_ok && right_ok;
}
bool ball_geometry_certificate_3d_volume(const BallGeometryOracleSet3D *from,
    const BallGeometryOracleSet3D *to,const BallGeometryCertificateConfig3D *c,
    BallSourceGeometryBudget3D *budget,BallGeometryCertificate3D *out) {
    if(!out||!valid(from,c)||!valid(to,c)||!budget)return false;
    BallGeometryCertificate3D r={0};
    bool covered=true;
    bool regions=false;
    if(!region_cover(from,to,c,budget,&r,&regions)){*out=r;return true;}
    if(regions){r.status=BALL_GEOMETRY_CERTIFICATE_WITHIN_BOUND;r.certified_upper_m=c->tolerance_m;*out=r;return true;}
    for(size_t i=0;i<from->count;i++) {
        BallGeometryOracleSet3D part={&from->children[i],1,from->children[i].bvh.source->local_bounds};
        bool star=to->count==1&&(to->children[0].kernel_box_valid||to->children[0].kernel_ball_valid);
        BallGeometryCertificateConfig3D first=*c;
        if(star)first.max_depth=0; /* Try the cheap whole-box proof first. */
        bool part_covered=volume_cover(&part,to,part.bounds,0,&first,budget,&r);
        if(star&&!part_covered&&r.status!=BALL_GEOMETRY_CERTIFICATE_WITNESS_FAILURE&&!budget->failure&&r.cells<c->max_cells) {
            /* For k in the verified target kernel, every segment k-q to a
             * target point stays in that target. Each origin-solid point is
             * on a ray from k ending at an origin boundary point p. A target
             * witness within t of p covers the whole segment within t.
             * Thus a complete surface proof also proves solid coverage.
             * Target cavities cannot be hidden: ALL original face planes
             * were checked when proving the nonempty visibility kernel. */
            BallGeometryCertificateConfig3D remaining=*c;remaining.max_cells-=r.cells;
            BallGeometryCertificate3D surface;
            if(!ball_geometry_certificate_3d_surface(&part,to,&remaining,budget,&surface))return false;
            r.cells+=surface.cells;r.source_triangles+=surface.source_triangles;
            r.certified_upper_m=fmax(r.certified_upper_m,surface.certified_upper_m);
            if(surface.status==BALL_GEOMETRY_CERTIFICATE_WITNESS_FAILURE) {
                r.status=surface.status;r.witness_m=surface.witness_m;r.witness_lower_m=surface.witness_lower_m;
            }
            part_covered=surface.status==BALL_GEOMETRY_CERTIFICATE_WITHIN_BOUND;
        }
        covered=covered && part_covered;
        if(!part_covered && (r.status==BALL_GEOMETRY_CERTIFICATE_WITNESS_FAILURE || budget->failure || r.cells>=c->max_cells))break;
    }
    if(covered)r.status=BALL_GEOMETRY_CERTIFICATE_WITHIN_BOUND;
    *out=r;return true;
}
static bool passage_cover(const BallGeometryOracleSet3D *s,BallCollisionVec3 a,BallCollisionVec3 b,
    double radius,unsigned depth,const BallGeometryCertificateConfig3D *c,
    BallSourceGeometryBudget3D *budget,BallGeometryCertificate3D *r) {
    if(!cell(r,c,depth))return false;
    BallCollisionVec3 p=mul(add(a,b),.5);double d;
    if(!point(s,p,budget,&d))return false;
    if(d+margin(s)<radius) {r->status=BALL_GEOMETRY_CERTIFICATE_WITNESS_FAILURE;
        r->witness_m=p;r->witness_lower_m=radius-d-margin(s);return false;}
    if(d-length(sub(b,a))*.5-margin(s)>radius)return true;
    if(depth==c->max_depth)return false;
    return passage_cover(s,a,p,radius,depth+1,c,budget,r)&&passage_cover(s,p,b,radius,depth+1,c,budget,r);
}
bool ball_geometry_certificate_3d_passage(const BallGeometryOracleSet3D *s,
    BallCollisionVec3 start,BallCollisionVec3 end,double radius,
    const BallGeometryCertificateConfig3D *c,BallSourceGeometryBudget3D *budget,
    BallGeometryCertificate3D *out) {
    if(!out||!valid(s,c)||!isfinite(radius)||radius<0||!budget||
       !isfinite(start.x)||!isfinite(start.y)||!isfinite(start.z)||
       !isfinite(end.x)||!isfinite(end.y)||!isfinite(end.z))return false;
    BallGeometryCertificate3D r={0};
    if(passage_cover(s,start,end,radius,0,c,budget,&r))r.status=BALL_GEOMETRY_CERTIFICATE_WITHIN_BOUND;
    *out=r;return true;
}
