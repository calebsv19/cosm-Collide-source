#include "physics/rigid3d/rigid_compound_planar_contacts_3d.h"
#include <float.h>
#include <math.h>
#include <stdlib.h>
typedef struct Projected {double x,y;const BallRigidCompoundContactPoint3D *point;} Projected;
static int order(const void *aa,const void *bb){
 const Projected *a=aa,*b=bb;
 if(a->x!=b->x)return a->x<b->x?-1:1;if(a->y!=b->y)return a->y<b->y?-1:1;
 return a->point->feature_key<b->point->feature_key?-1:a->point->feature_key>b->point->feature_key;
}
static long double turn(Projected a,Projected b,Projected c){
 return ((long double)b.x-a.x)*((long double)c.y-a.y)-((long double)b.y-a.y)*((long double)c.x-a.x);
}
bool ball_rigid3d_compound_planar_contacts_3d(const BallRigid3DCompoundBody *a,
 const BallRigid3DCompoundBody *b,const BallRigidCompoundContactPoint3D *raw,size_t count,
 BallRigidCompoundContactSet3D *out){
 if(!a||!b||!a->compound||!b->compound||!raw||!out||!count||out->raw_points<count||count>BALL_RIGID_COMPOUND_3D_MAX_CHILD_PAIRS*BALL_CONVEX_MANIFOLD_3D_MAX_POINTS)return false;
 size_t first=0;while(first<count&&!raw[first].feature_key)first++;if(first==count)return false;
 BallCollisionVec3 n=raw[first].normal_from_a_to_b,origin=raw[first].point_m;
 if(!isfinite(n.x)||!isfinite(n.y)||!isfinite(n.z)||fabs(ball_collision_geometry_vec3_length(n)-1)>1e-10)return false;
 double scale=fmax(1,fmax(fabs(origin.x),fmax(fabs(origin.y),fabs(origin.z))));
 /* Roundoff, not a geometric/physical tolerance. Nonplanar clouds decline. */
 double eps=256*DBL_EPSILON*scale;
 unsigned drop=fabs(n.x)>fabs(n.y)?(fabs(n.x)>fabs(n.z)?0:2):(fabs(n.y)>fabs(n.z)?1:2);
 Projected *points=calloc(count,sizeof(*points));size_t *hull=calloc(2*count,sizeof(*hull));
 if(!points||!hull){free(points);free(hull);return false;}size_t used=0;bool ok=false;
 for(size_t i=0;i<count;i++)if(raw[i].feature_key){
  const BallRigidCompoundContactPoint3D *p=&raw[i];
  if(p->child_a>=a->compound->child_count||p->child_b>=b->compound->child_count||a->compound->children[p->child_a].has_material_override||b->compound->children[p->child_b].has_material_override)goto done;
  BallCollisionVec3 d=ball_collision_geometry_vec3_sub(p->point_m,origin),dn=ball_collision_geometry_vec3_sub(p->normal_from_a_to_b,n);
  if(ball_collision_geometry_vec3_length(dn)>256*DBL_EPSILON||fabs(ball_collision_geometry_vec3_dot(d,n))>eps||fabs(p->penetration_depth_m-raw[first].penetration_depth_m)>eps)goto done;
  double xyz[]={p->point_m.x,p->point_m.y,p->point_m.z};
  if(!isfinite(xyz[0])||!isfinite(xyz[1])||!isfinite(xyz[2])||!isfinite(p->penetration_depth_m)||!isfinite(dn.x)||!isfinite(dn.y)||!isfinite(dn.z))goto done;
  points[used++]=(Projected){xyz[(drop+1)%3],xyz[(drop+2)%3],p};
 }
 if(used<3)goto done;qsort(points,used,sizeof(*points),order);
 size_t h=0;
 for(size_t i=0;i<used;i++){while(h>=2&&turn(points[hull[h-2]],points[hull[h-1]],points[i])<=0)h--;hull[h++]=i;}
 size_t lower=h;
 for(size_t i=used-1;i>0;i--){size_t at=i-1;while(h>lower&&turn(points[hull[h-2]],points[hull[h-1]],points[at])<=0)h--;hull[h++]=at;}
 if(h>1)h--;
 if(h<3||h>BALL_RIGID_COMPOUND_3D_MAX_CONTACTS)goto done;
 /* Every removed point lies in the planar hull. Its normal gap and velocity
  * are affine combinations of retained ones, and its Coulomb contact wrench
  * is the same convex combination. Thus these are redundant constraints. */
 out->contact_count=out->unique_points=h;out->merged_points=out->raw_points-h;
 out->dropped_points=0;out->capacity_pressure=false;
 for(size_t i=0;i<h;i++)out->contacts[i]=*points[hull[i]].point;
 ok=true;
 done:free(points);free(hull);return ok;
}
