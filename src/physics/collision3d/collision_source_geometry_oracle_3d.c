#include "physics/collision3d/collision_representation_limits_3d.h"
#include "physics/collision3d/collision_source_geometry_oracle_3d.h"
#include <float.h>
#include <stdint.h>
#include <math.h>
#include <string.h>
static BallCollisionVec3 add(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_add(a,b);}
static BallCollisionVec3 sub(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_sub(a,b);}
static BallCollisionVec3 mul(BallCollisionVec3 a,double x) {return ball_collision_geometry_vec3_scale(a,x);}
static double dot(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_dot(a,b);}
static BallCollisionVec3 cross(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_cross(a,b);}
static bool finite_point(BallCollisionVec3 p) {return isfinite(p.x)&&isfinite(p.y)&&isfinite(p.z);}
static bool spend(BallSourceGeometryBudget3D *b) {
    if(!b)return false;
    if(!b->remaining){b->failure=1;return false;}
    --b->remaining;++b->used;return true;
}
static BallCollisionVec3 vertex(const BallCollisionMeshSource3D *s,size_t i) {
    CoreObjectVec3 p=s->vertices[i].position;return (BallCollisionVec3){p.x,p.y,p.z};
}
static double box_distance2(BallCollisionAabb3D b,BallCollisionVec3 p) {
    double x=fmax(0,fmax(b.min_m.x-p.x,p.x-b.max_m.x));
    double y=fmax(0,fmax(b.min_m.y-p.y,p.y-b.max_m.y));
    double z=fmax(0,fmax(b.min_m.z-p.z,p.z-b.max_m.z));return x*x+y*y+z*z;
}
static BallCollisionVec3 segment(BallCollisionVec3 p,BallCollisionVec3 a,BallCollisionVec3 b) {
    BallCollisionVec3 e=sub(b,a);double t=dot(sub(p,a),e)/dot(e,e);
    return add(a,mul(e,fmin(1,fmax(0,t))));
}
static bool nearest_triangle(const BallCollisionMeshSource3D *s,size_t id,
    BallCollisionVec3 p,double *best,BallCollisionVec3 *closest) {
    CoreMeshAssetRuntimeTriangle t=s->triangles[id];
    BallCollisionVec3 a=vertex(s,t.a),b=vertex(s,t.b),c=vertex(s,t.c);
    BallCollisionVec3 n=cross(sub(b,a),sub(c,a));double nn=dot(n,n);
    if(!(nn>0)||!isfinite(nn))return false;
    BallCollisionVec3 q=sub(p,mul(n,dot(sub(p,a),n)/nn));
    bool projected=dot(cross(sub(b,a),sub(q,a)),n)>=0 &&
        dot(cross(sub(c,b),sub(q,b)),n)>=0 && dot(cross(sub(a,c),sub(q,c)),n)>=0;
    BallCollisionVec3 qs[3];size_t count=projected?1:3;
    if(projected)qs[0]=q;
    else {qs[0]=segment(p,a,b);qs[1]=segment(p,b,c);qs[2]=segment(p,c,a);}
    for(size_t i=0;i<count;i++) {double d=dot(sub(p,qs[i]),sub(p,qs[i]));
        if(!isfinite(d))return false;if(d<*best){*best=d;*closest=qs[i];}}
    return true;
}
static bool nearest_node(const BallSourceGeometryOracle3D *o,size_t id,BallCollisionVec3 p,
    BallSourceGeometryBudget3D *budget,double *best,BallCollisionVec3 *q,size_t *tri) {
    if(!spend(budget))return false;
    const BallCollisionStaticMeshBvhNode3D *n=&o->bvh.nodes[id];
    if(box_distance2(n->bounds,p)>*best)return true;
    if(n->leaf) {
        for(size_t k=0;k<n->count;k++) {
            size_t t=o->bvh.triangle_indices[n->start+k];double before=*best;
            if(!spend(budget)||!nearest_triangle(o->bvh.source,t,p,best,q))return false;
            if(*best<before)*tri=t;
        }
        return true;
    }
    size_t first=n->left,second=n->right;
    if(box_distance2(o->bvh.nodes[first].bounds,p)>box_distance2(o->bvh.nodes[second].bounds,p)) {
        size_t tmp=first;first=second;second=tmp;
    }
    return nearest_node(o,first,p,budget,best,q,tri)&&nearest_node(o,second,p,budget,best,q,tri);
}
static bool ray_box(BallCollisionAabb3D b,BallCollisionVec3 p,BallCollisionVec3 d) {
    double lo=0,hi=INFINITY;
    double ps[]={p.x,p.y,p.z},ds[]={d.x,d.y,d.z};
    double bs[]={b.min_m.x,b.min_m.y,b.min_m.z},be[]={b.max_m.x,b.max_m.y,b.max_m.z};
    for(int i=0;i<3;i++) {
        double a=(bs[i]-ps[i])/ds[i],z=(be[i]-ps[i])/ds[i];
        lo=fmax(lo,fmin(a,z));hi=fmin(hi,fmax(a,z));
    }
    return hi>=lo;
}
/* Long-double determinant predicates, with explicit edge/coplanar ambiguity.
 * A different fixed ray is tried instead of perturbing or guessing a hit. */
static int ray_triangle(const BallCollisionMeshSource3D *s,size_t id,
    BallCollisionVec3 p,BallCollisionVec3 d,int *winding) {
    CoreMeshAssetRuntimeTriangle t=s->triangles[id];
    BallCollisionVec3 av=vertex(s,t.a),bv=vertex(s,t.b),cv=vertex(s,t.c);
    long double e[3]={bv.x-av.x,bv.y-av.y,bv.z-av.z};
    long double f[3]={cv.x-av.x,cv.y-av.y,cv.z-av.z};
    long double v[3]={p.x-av.x,p.y-av.y,p.z-av.z},dv[3]={d.x,d.y,d.z};
    long double h[3]={dv[1]*f[2]-dv[2]*f[1],dv[2]*f[0]-dv[0]*f[2],dv[0]*f[1]-dv[1]*f[0]};
    long double det=e[0]*h[0]+e[1]*h[1]+e[2]*h[2];
    long double scale=sqrtl((e[0]*e[0]+e[1]*e[1]+e[2]*e[2])*(f[0]*f[0]+f[1]*f[1]+f[2]*f[2]));
    if(fabsl(det)<=128*LDBL_EPSILON*scale) {
        long double n[3]={e[1]*f[2]-e[2]*f[1],e[2]*f[0]-e[0]*f[2],e[0]*f[1]-e[1]*f[0]};
        long double plane=n[0]*v[0]+n[1]*v[1]+n[2]*v[2];
        return fabsl(plane)<=128*LDBL_EPSILON*scale*(1+fabsl(v[0])+fabsl(v[1])+fabsl(v[2]))?0:1;
    }
    long double u=(v[0]*h[0]+v[1]*h[1]+v[2]*h[2])/det;
    long double q[3]={v[1]*e[2]-v[2]*e[1],v[2]*e[0]-v[0]*e[2],v[0]*e[1]-v[1]*e[0]};
    long double w=(dv[0]*q[0]+dv[1]*q[1]+dv[2]*q[2])/det;
    long double distance=(f[0]*q[0]+f[1]*q[1]+f[2]*q[2])/det;
    const long double eps=512*LDBL_EPSILON;
    if(distance<=0||u < -eps||w < -eps||u+w>1+eps)return 1;
    if(u<=eps||w<=eps||1-u-w<=eps)return 0;
    *winding+=det<0?1:-1;return 1;
}
static bool winding_node(const BallSourceGeometryOracle3D *o,size_t id,
    BallCollisionVec3 p,BallCollisionVec3 d,BallSourceGeometryBudget3D *budget,
    int *winding,bool *clear) {
    if(!spend(budget))return false;
    const BallCollisionStaticMeshBvhNode3D *n=&o->bvh.nodes[id];
    if(!ray_box(n->bounds,p,d))return true;
    if(n->leaf) {
        for(size_t k=0;k<n->count;k++) {
            if(!spend(budget))return false;
            if(!ray_triangle(o->bvh.source,o->bvh.triangle_indices[n->start+k],p,d,winding))*clear=false;
        }
        return true;
    }
    return winding_node(o,n->left,p,d,budget,winding,clear)&&winding_node(o,n->right,p,d,budget,winding,clear);
}
#include "physics/collision3d/collision_source_geometry_kernel_3d.inc"
bool ball_source_geometry_oracle_3d_build(const BallCollisionMeshSource3D *source,
    double margin,BallSourceGeometryOracle3D *out) {
    if(!out||!ball_collision_mesh_source_3d_validate_for_decomposition(source)||
       !isfinite(margin)||margin<=0)return false;
    long double volume6=0;
    for(size_t i=0;i<source->triangle_count;i++) {
        CoreMeshAssetRuntimeTriangle f=source->triangles[i];
        BallCollisionVec3 a=vertex(source,f.a),b=vertex(source,f.b),c=vertex(source,f.c);
        volume6+=(long double)a.x*((long double)b.y*c.z-(long double)b.z*c.y)+
            (long double)a.y*((long double)b.z*c.x-(long double)b.x*c.z)+
            (long double)a.z*((long double)b.x*c.y-(long double)b.y*c.x);
    }
    if(!(volume6>6*(long double)margin*margin*margin))return false;
    BallSourceGeometryOracle3D result={.numeric_margin_m=margin};
    if(!ball_collision_static_mesh_3d_build(source,(BallCollisionVec3){0},
       (BallCollisionQuat3D){1,0,0,0},false,&result.bvh))return false;
    if(source->vertex_count<=256&&source->triangle_count<=512) {
        result.convex=true;
        for(size_t t=0;t<source->triangle_count&&result.convex;t++) {
            CoreMeshAssetRuntimeTriangle f=source->triangles[t];BallCollisionVec3 a=vertex(source,f.a);
            BallCollisionVec3 n=cross(sub(vertex(source,f.b),a),sub(vertex(source,f.c),a));
            for(size_t v=0;v<source->vertex_count;v++)
                if(dot(n,sub(vertex(source,v),a))>0){result.convex=false;break;}
        }
    }
    kernel_build(&result);
    *out=result;return true;
}
bool ball_source_geometry_oracle_3d_contains(const BallSourceGeometryOracle3D *o,
    const BallCollisionVec3 *points,size_t count,BallSourceGeometryBudget3D *budget,bool *out) {
    if(!o||!o->bvh.source||!points||!count||!budget||!out)return false;
    *out=false;
    const BallCollisionMeshSource3D *s=o->bvh.source;
    for(size_t i=0;i<count;i++)if(!finite_point(points[i]))return false;
    for(size_t i=0;i<count;i++) {
        if(!spend(budget))return false;
        if(box_distance2(s->local_bounds,points[i])>0)return true;
    }
    if(!kernel_contains(o,points,count,budget,out))return false;
    if(*out)return true;
    /* A bounded all-face half-space test proves kernel inclusion even when
     * floating coplanarity prevented the optional exact convex recognition. */
    if(!o->convex&&s->triangle_count>512)return true;
    for(size_t i=0;i<count;i++) {
        if(!finite_point(points[i]))return false;
        bool vertex_match=false;
        for(size_t v=0;o->convex&&v<s->vertex_count;v++) {
            if(!spend(budget))return false;
            BallCollisionVec3 p=vertex(s,v);
            if(p.x==points[i].x&&p.y==points[i].y&&p.z==points[i].z){vertex_match=true;break;}
        }
        if(vertex_match)continue;
        for(size_t t=0;t<s->triangle_count;t++) {
            if(!spend(budget))return false;
            CoreMeshAssetRuntimeTriangle f=s->triangles[t];BallCollisionVec3 a=vertex(s,f.a);
            BallCollisionVec3 n=cross(sub(vertex(s,f.b),a),sub(vertex(s,f.c),a));double norm=sqrt(dot(n,n));
            double side=dot(n,sub(points[i],a));
            bool axis_aligned=(n.x==0&&n.y==0)||(n.x==0&&n.z==0)||(n.y==0&&n.z==0);
            /* Non-axis planes require a strict interior margin. Boundary
             * vertex matches and exact axis planes avoid ill-conditioned
             * inflated-halfspace claims at edges/corners. */
            if(axis_aligned ? side>0 : side > -o->numeric_margin_m*norm)return true;
        }
    }
    *out=true;return true;
}
void ball_source_geometry_oracle_3d_free(BallSourceGeometryOracle3D *o) {
    if(o){ball_collision_static_mesh_3d_free(&o->bvh);memset(o,0,sizeof(*o));}
}
bool ball_source_geometry_oracle_3d_point(const BallSourceGeometryOracle3D *o,
    BallCollisionVec3 p,BallSourceGeometryBudget3D *budget,BallSourceGeometryPoint3D *out) {
    if(!o||!o->bvh.nodes||!out||!budget||!finite_point(p))return false;
    budget->failure_oracle=o->debug_id;budget->failure_point_m=p;
    BallSourceGeometryPoint3D result={.closest_triangle=SIZE_MAX};double best=DBL_MAX;
    if(!nearest_node(o,0,p,budget,&best,&result.closest_point_m,&result.closest_triangle)||
       result.closest_triangle==SIZE_MAX)return false;
    result.signed_distance_m=sqrt(best);
    if(result.signed_distance_m<=o->numeric_margin_m)result.signed_distance_m=0;
    else if(box_distance2(o->bvh.source->local_bounds,p)==0) {
        bool interior=false;
        if(!kernel_contains(o,&p,1,budget,&interior))return false;
        if(interior){result.inside=true;result.signed_distance_m=-result.signed_distance_m;*out=result;return true;}
        static const BallCollisionVec3 directions[]={{1,.371390676,.529281521},{-.283171,1,.417193},{.193173,.367213,1},
            {1,-.731219,.312713},{.612319,1,-.817381},{-.419713,.287931,1},{1,.812371,-.618713}};
        int agreed=-1;unsigned valid=0;
        for(size_t i=0;i<sizeof(directions)/sizeof(*directions)&&valid<3;i++) {
            int winding=0;bool clear=true;
            if(!winding_node(o,0,p,directions[i],budget,&winding,&clear))return false;
            if(!clear)continue;
            if(winding<0||winding>1||(agreed>=0&&agreed!=winding)){budget->failure=3;budget->observed_winding=winding;return false;}
            agreed=winding;++valid;
        }
        if(valid<3){budget->failure=2;return false;}
        result.inside=agreed==1;
        if(result.inside)result.signed_distance_m=-result.signed_distance_m;
    }
    *out=result;return true;
}
bool ball_source_geometry_oracle_3d_convex_covers(const BallSourceGeometryOracle3D *o,
 const BallCollisionVec3 *points,size_t count,double tolerance,BallSourceGeometryBudget3D *budget,bool *out) {
 if(!o||!o->bvh.source||!points||!count||!budget||!out||!isfinite(tolerance)||tolerance<=0)return false;
 *out=false;
 for(size_t i=0;i<count;i++)if(!finite_point(points[i]))return false;
 if(!o->kernel_hull_valid)return true;
 /* Reject the ENTIRE cloud by cheap necessary bounds before evaluating any
  * individual nearest witness. This is not a positive distance certificate. */
 for(size_t i=0;i<count;i++) {
  if(!spend(budget))return false;
  if(box_distance2(o->bvh.source->local_bounds,points[i])>tolerance*tolerance)return true;
 }
 for(size_t i=0;i<count;i++) {
  bool contained=false;
  if(!ball_source_geometry_oracle_3d_contains(o,&points[i],1,budget,&contained))return false;
  if(contained)continue;
  double best=DBL_MAX;BallCollisionVec3 nearest;size_t triangle=SIZE_MAX;
  if(!nearest_node(o,0,points[i],budget,&best,&nearest,&triangle)||triangle==SIZE_MAX)return false;
  BallCollisionVec3 witness=add(o->kernel_center,mul(sub(nearest,o->kernel_center),o->kernel_scale));
  BallCollisionVec3 delta=sub(points[i],witness);
  if(sqrt(dot(delta,delta))+4*o->numeric_margin_m>tolerance)return true;
 }
 /* Each witness lies in the SAME convex kernel. Convex combinations of
  * witnesses cover the entire input hull with the maximum vertex error. */
 *out=true;return true;
}
bool ball_source_geometry_oracle_3d_union(const BallSourceGeometryOracle3D *children,
    size_t count,BallCollisionVec3 p,BallSourceGeometryBudget3D *budget,double *out) {
    if(!children||!count||count>BALL_COLLISION_COMPLEX_CHILDREN_3D||!out||!finite_point(p))return false;
    double best=DBL_MAX;
    for(size_t i=0;i<count;i++) {
        double lower2=box_distance2(children[i].bvh.source->local_bounds,p);
        if(lower2>0 && (best<=0||lower2>best*best))continue;
        BallSourceGeometryPoint3D q;
        if(!ball_source_geometry_oracle_3d_point(&children[i],p,budget,&q))return false;
        best=fmin(best,q.signed_distance_m);
    }
    if(!isfinite(best)||best==DBL_MAX)return false;
    *out=best;return true;
}

bool ball_source_geometry_oracle_3d_triangle_covers(const BallSourceGeometryOracle3D *o,
    size_t triangle,const BallCollisionVec3 points[3],double tolerance,
    BallSourceGeometryBudget3D *budget,bool *out) {
    if(!o||!points||!out||triangle>=o->bvh.source->triangle_count||!isfinite(tolerance)||tolerance<=0)return false;
    *out=false;
    for(int i=0;i<3;i++) {
        double d=DBL_MAX;BallCollisionVec3 q;
        if(!spend(budget)||!nearest_triangle(o->bvh.source,triangle,points[i],&d,&q))return false;
        if(sqrt(d)+o->numeric_margin_m>tolerance)return true;
    }
    /* Distance to one fixed triangle is convex: its value over the entire
     * input triangle is bounded by the maximum at its three vertices. */
    *out=true;return true;
}
static bool open_overlap(BallCollisionAabb3D a,BallCollisionAabb3D b) {
    return a.max_m.x>b.min_m.x&&a.min_m.x<b.max_m.x&&a.max_m.y>b.min_m.y&&a.min_m.y<b.max_m.y&&a.max_m.z>b.min_m.z&&a.min_m.z<b.max_m.z;
}
static bool triangle_may_enter_box(BallCollisionVec3 a,BallCollisionVec3 c,BallCollisionVec3 d,
    BallCollisionAabb3D b,double margin) {
    BallCollisionVec3 center=mul(add(b.min_m,b.max_m),.5),half=mul(sub(b.max_m,b.min_m),.5);
    BallCollisionVec3 v[3]={sub(a,center),sub(c,center),sub(d,center)};
    BallCollisionVec3 e[3]={sub(c,a),sub(d,c),sub(a,d)};
    BallCollisionVec3 axes[10];axes[0]=cross(e[0],e[1]);size_t count=1;
    const BallCollisionVec3 basis[]={{1,0,0},{0,1,0},{0,0,1}};
    for(int i=0;i<3;i++)for(int k=0;k<3;k++)axes[count++]=cross(e[i],basis[k]);
    for(size_t i=0;i<count;i++) {
        BallCollisionVec3 n=axes[i];double norm=sqrt(dot(n,n));if(norm==0)continue;
        double radius=fabs(n.x)*half.x+fabs(n.y)*half.y+fabs(n.z)*half.z;
        double p0=dot(n,v[0]),p1=dot(n,v[1]),p2=dot(n,v[2]);
        double lo=fmin(p0,fmin(p1,p2)),hi=fmax(p0,fmax(p1,p2));
        if(lo>radius+margin*norm||hi < -radius-margin*norm)return false;
    }
    return true;
}
static bool boundary_node(const BallSourceGeometryOracle3D *o,size_t id,BallCollisionAabb3D b,
    BallSourceGeometryBudget3D *budget,bool *hit) {
    if(!spend(budget))return false;
    const BallCollisionStaticMeshBvhNode3D *n=&o->bvh.nodes[id];
    if(!open_overlap(n->bounds,b))return true;
    if(n->leaf) {
        for(size_t k=0;k<n->count;k++) {
            if(!spend(budget))return false;
            CoreMeshAssetRuntimeTriangle t=o->bvh.source->triangles[o->bvh.triangle_indices[n->start+k]];
            BallCollisionVec3 a=vertex(o->bvh.source,t.a),c=vertex(o->bvh.source,t.b),d=vertex(o->bvh.source,t.c);
            BallCollisionAabb3D tb={{fmin(a.x,fmin(c.x,d.x)),fmin(a.y,fmin(c.y,d.y)),fmin(a.z,fmin(c.z,d.z))},
                {fmax(a.x,fmax(c.x,d.x)),fmax(a.y,fmax(c.y,d.y)),fmax(a.z,fmax(c.z,d.z))}};
            if(open_overlap(tb,b)&&triangle_may_enter_box(a,c,d,b,o->numeric_margin_m)){*hit=true;return true;}
        }
        return true;
    }
    return boundary_node(o,n->left,b,budget,hit)&&(*hit||boundary_node(o,n->right,b,budget,hit));
}
bool ball_source_geometry_oracle_3d_boundary_in_open_box(const BallSourceGeometryOracle3D *o,
    BallCollisionAabb3D b,BallSourceGeometryBudget3D *budget,bool *out) {
    if(!o||!out||!ball_collision_aabb_3d_validate(&b))return false;
    *out=false;return boundary_node(o,0,b,budget,out);
}
