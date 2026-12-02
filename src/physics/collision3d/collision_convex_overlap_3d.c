#include "physics/collision3d/collision_representation_limits_3d.h"
#include "physics/collision3d/collision_convex_overlap_3d.h"
#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
enum {OVERLAP_POINTS=8192,OVERLAP_FACES=1024,OVERLAP_CAP=2048};
typedef struct OverlapFace {size_t start,count;} OverlapFace;
typedef struct OverlapPoly {BallCollisionVec3 p[OVERLAP_POINTS];OverlapFace f[OVERLAP_FACES];size_t points,faces;} OverlapPoly;
typedef struct OverlapAngle {BallCollisionVec3 p;double angle;} OverlapAngle;
static BallCollisionVec3 ov_sub(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_sub(a,b);}
static double ov_dot(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_dot(a,b);}
static bool ov_spend(BallConvexOverlap3D *r,uint64_t max,uint64_t n){if(n>max-r->work)return false;r->work+=n;return true;}
static int ov_angle(const void *aa,const void *bb){const OverlapAngle *a=aa,*b=bb;return a->angle<b->angle?-1:a->angle>b->angle;}
static bool ov_push(OverlapPoly *p,BallCollisionVec3 v){if(p->points==OVERLAP_POINTS)return false;p->p[p->points++]=v;return true;}
static bool ov_clip(OverlapPoly *a,OverlapPoly *b,BallCollisionVec3 n,double h,
 double margin,BallConvexOverlap3D *r,uint64_t maximum) {
 OverlapAngle cap[OVERLAP_CAP];size_t nc=0;*b=(OverlapPoly){0};
 for(size_t i=0;i<a->faces;i++) {
  if(b->faces==OVERLAP_FACES)return false;
  size_t start=b->points;OverlapFace f=a->f[i];
  for(size_t j=0;j<f.count;j++) {
   if(!ov_spend(r,maximum,2))return false;
   BallCollisionVec3 p=a->p[f.start+j],q=a->p[f.start+(j+1)%f.count];
   long double dp=(long double)n.x*p.x+(long double)n.y*p.y+(long double)n.z*p.z-h;
   long double dq=(long double)n.x*q.x+(long double)n.y*q.y+(long double)n.z*q.z-h;
   if(dp<=0 && !ov_push(b,p))return false;
   if((dp<0 && dq>0)||(dp>0 && dq<0)) {
    long double t=dp/(dp-dq);BallCollisionVec3 v={p.x+(double)(t*(q.x-p.x)),p.y+(double)(t*(q.y-p.y)),p.z+(double)(t*(q.z-p.z))};
    if(!ov_push(b,v)||nc==OVERLAP_CAP)return false;cap[nc++].p=v;
   }
  }
  size_t count=b->points-start;
  if(count>=3)b->f[b->faces++]=(OverlapFace){start,count};else b->points=start;
 }
 if(nc>=3) {
  size_t unique=0;BallCollisionVec3 center={0};
  for(size_t i=0;i<nc;i++) {
   bool duplicate=false;
   for(size_t j=0;j<unique;j++){
    if(!ov_spend(r,maximum,1))return false;
    BallCollisionVec3 d=ov_sub(cap[i].p,cap[j].p);if(ov_dot(d,d)<=margin*margin){duplicate=true;break;}
   }
   if(!duplicate)cap[unique++]=cap[i];
  }
  nc=unique;
  for(size_t i=0;i<nc;i++){center.x+=cap[i].p.x/nc;center.y+=cap[i].p.y/nc;center.z+=cap[i].p.z/nc;}
  BallCollisionVec3 seed=fabs(n.x)<.7?(BallCollisionVec3){1,0,0}:(BallCollisionVec3){0,1,0};
  BallCollisionVec3 u=ball_collision_geometry_vec3_cross(seed,n);double length=sqrt(ov_dot(u,u));
  if(!(length>0))return false;u=ball_collision_geometry_vec3_scale(u,1/length);
  BallCollisionVec3 v=ball_collision_geometry_vec3_cross(n,u);
  for(size_t i=0;i<nc;i++){BallCollisionVec3 d=ov_sub(cap[i].p,center);cap[i].angle=atan2(ov_dot(d,v),ov_dot(d,u));}
  qsort(cap,nc,sizeof(*cap),ov_angle);
  if(nc>=3){if(b->faces==OVERLAP_FACES)return false;size_t start=b->points;for(size_t i=0;i<nc;i++)if(!ov_push(b,cap[i].p))return false;b->f[b->faces++]=(OverlapFace){start,nc};}
 }
 return true;
}
static BallCollisionAabb3D ov_bounds(const BallCollisionConvexAsset3D *a) {
 BallCollisionAabb3D b={a->local_vertices[0],a->local_vertices[0]};
 for(size_t i=1;i<a->vertex_count;i++){BallCollisionVec3 p=a->local_vertices[i];b.min_m.x=fmin(b.min_m.x,p.x);b.min_m.y=fmin(b.min_m.y,p.y);b.min_m.z=fmin(b.min_m.z,p.z);b.max_m.x=fmax(b.max_m.x,p.x);b.max_m.y=fmax(b.max_m.y,p.y);b.max_m.z=fmax(b.max_m.z,p.z);}return b;
}
bool ball_collision_convex_overlap_3d_measure(const BallCollisionConvexAsset3D *parts,
 size_t count,uint64_t maximum,BallConvexOverlap3D *out) {
 if(!parts||!out||!count||count>BALL_COLLISION_COMPLEX_CHILDREN_3D||!maximum||maximum>UINT64_C(1000000000))return false;
 BallCollisionAabb3D bounds[BALL_COLLISION_COMPLEX_CHILDREN_3D];double scale=1;
 for(size_t i=0;i<count;i++){
  if(!ball_collision_convex_asset_3d_validate(&parts[i])||parts[i].vertex_count>256||parts[i].face_count>512)return false;
  bounds[i]=ov_bounds(&parts[i]);BallCollisionVec3 span=ov_sub(bounds[i].max_m,bounds[i].min_m);scale=fmax(scale,sqrt(ov_dot(span,span)));
  for(size_t k=0;k<parts[i].vertex_count;k++){BallCollisionVec3 p=parts[i].local_vertices[k];scale=fmax(scale,fmax(fabs(p.x),fmax(fabs(p.y),fabs(p.z))));}
 }
 BallConvexOverlap3D result={.numeric_margin_m=scale*1e-10};
 OverlapPoly *a=malloc(sizeof(*a)),*b=malloc(sizeof(*b));if(!a||!b){free(a);free(b);return false;}bool ok=false;
 for(size_t i=0;i<count;i++)for(size_t j=i+1;j<count;j++) {
  if(!ov_spend(&result,maximum,1))goto done;result.tested_pairs++;
  BallCollisionVec3 lo={fmax(bounds[i].min_m.x,bounds[j].min_m.x),fmax(bounds[i].min_m.y,bounds[j].min_m.y),fmax(bounds[i].min_m.z,bounds[j].min_m.z)},
   hi={fmin(bounds[i].max_m.x,bounds[j].max_m.x),fmin(bounds[i].max_m.y,bounds[j].max_m.y),fmin(bounds[i].max_m.z,bounds[j].max_m.z)};
  if(hi.x<=lo.x||hi.y<=lo.y||hi.z<=lo.z)continue;
  result.positive_aabb_pairs++;*a=(OverlapPoly){0};
  double x=hi.x-lo.x,y=hi.y-lo.y,z=hi.z-lo.z,box=x*y*z;
  double slab_upper=box;bool slab_complete=false;
  const size_t faces[6][4]={{0,4,6,2},{1,3,7,5},{0,1,5,4},{2,6,7,3},{0,2,3,1},{4,5,7,6}};BallCollisionVec3 corners[8];
  for(size_t k=0;k<8;k++)corners[k]=(BallCollisionVec3){k&1?hi.x:lo.x,k&2?hi.y:lo.y,k&4?hi.z:lo.z};
  for(size_t k=0;k<6;k++){a->f[a->faces++]=(OverlapFace){a->points,4};for(size_t q=0;q<4;q++)if(!ov_push(a,corners[faces[k][q]]))goto done;}
  BallCollisionVec3 normals[1024];double offsets[1024];size_t plane_count=0;
  for(size_t side=0;side<2 && a->faces && !slab_complete;side++) {
   const BallCollisionConvexAsset3D *part=&parts[side?j:i];
   for(size_t f=0;f<part->face_count && a->faces;f++){
    BallCollisionVec3 n=part->faces[f].outward_normal;double norm=sqrt(ov_dot(n,n));if(!(norm>0))goto done;n=ball_collision_geometry_vec3_scale(n,1/norm);
    double h=-INFINITY;
    for(size_t k=0;k<part->vertex_count;k++){if(!ov_spend(&result,maximum,1))goto done;h=fmax(h,ov_dot(n,part->local_vertices[k]));}
    h+=result.numeric_margin_m;
    /* A intersection B lies between max_A(n.x) and min_B(n.x).
     * Its volume is at most slab width times the projected AABB area.
     * This remains an OUTER bound even when the two supports coincide; no
     * contact/overlap classification or physical tolerance is changed. */
    const BallCollisionConvexAsset3D *other=&parts[side?i:j];
    long double lower=INFINITY;
    for(size_t k=0;k<other->vertex_count;k++){
     if(!ov_spend(&result,maximum,1))goto done;
     BallCollisionVec3 v=other->local_vertices[k];
     long double projection=(long double)n.x*v.x+(long double)n.y*v.y+(long double)n.z*v.z;
     lower=fminl(lower,projection);
    }
    long double width=fmaxl(0,(long double)h-lower+2*result.numeric_margin_m);
    long double n2=(long double)n.x*n.x+(long double)n.y*n.y+(long double)n.z*n.z;
    long double area=fabsl(n.x)*(long double)y*z+fabsl(n.y)*(long double)x*z+fabsl(n.z)*(long double)x*y;
    long double bound=width*area/n2+64*DBL_EPSILON*box;
    if(!isfinite((double)bound)||bound<0)goto done;
    slab_upper=fmin(slab_upper,nextafter((double)bound,INFINITY));
    /* An algorithm-selection threshold only: the resulting conservative
     * volume is still added and checked against the unchanged overlap gate. */
    if(slab_upper<=box*1e-6){slab_complete=true;break;}
    bool duplicate=false;
    for(size_t k=0;k<plane_count;k++){
     if(!ov_spend(&result,maximum,1))goto done;
     if(ov_dot(normals[k],n)>1-1e-12 && fabs(offsets[k]-h)<=4*result.numeric_margin_m){duplicate=true;break;}
    }
    /* Omitting a near-duplicate supporting constraint only enlarges the outer
     * polytope, and avoids manufacturing duplicate coplanar cap faces. */
    if(duplicate)continue;
    if(plane_count==1024)goto done;normals[plane_count]=n;offsets[plane_count++]=h;
    if(!ov_clip(a,b,n,h,result.numeric_margin_m,&result,maximum))goto done;
    OverlapPoly *tmp=a;a=b;b=tmp;
   }
  }
  if(slab_complete){result.pairwise_volume_upper_m3+=slab_upper;continue;}
  if(a->faces){
   BallCollisionVec3 center={(lo.x+hi.x)/2,(lo.y+hi.y)/2,(lo.z+hi.z)/2};long double v6=0;
   for(size_t f=0;f<a->faces;f++){OverlapFace face=a->f[f];BallCollisionVec3 p=ov_sub(a->p[face.start],center);for(size_t k=1;k+1<face.count;k++){if(!ov_spend(&result,maximum,1))goto done;BallCollisionVec3 q=ov_sub(a->p[face.start+k],center),s=ov_sub(a->p[face.start+k+1],center);v6+=(long double)p.x*((long double)q.y*s.z-(long double)q.z*s.y)+(long double)p.y*((long double)q.z*s.x-(long double)q.x*s.z)+(long double)p.z*((long double)q.x*s.y-(long double)q.y*s.x);}}
   double padding=8*result.numeric_margin_m*2*(x*y+x*z+y*z);
   double upper=fmin(slab_upper,(double)(fabsl(v6)/6)+padding);
   if(!isfinite(upper)||upper<0)goto done;result.pairwise_volume_upper_m3+=upper;
  }
 }
 if(!isfinite(result.pairwise_volume_upper_m3))goto done;*out=result;ok=true;
 done:free(a);free(b);return ok;
}
