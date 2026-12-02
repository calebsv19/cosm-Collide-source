#include "interop/rigid_scene_proxy_partition.h"
#include <float.h>
#include <math.h>
static bool spend(uint64_t *used,uint64_t maximum,uint64_t amount){
 if(amount>maximum-*used)return false;*used+=amount;return true;
}
static void support(const BallCollisionConvexAsset3D *a,const double *n,
 long double *low,long double *high,long double *margin){
 *low=INFINITY;*high=-INFINITY;
 for(size_t i=0;i<a->vertex_count;i++){
  BallCollisionVec3 v=a->local_vertices[i];
  long double x=(long double)n[0]*v.x,y=(long double)n[1]*v.y,z=(long double)n[2]*v.z;
  long double error=32*LDBL_EPSILON*(fabsl(x)+fabsl(y)+fabsl(z)+LDBL_MIN);
  long double value=x+y+z;
  *low=fminl(*low,nextafterl(value-error,-INFINITY));
  *high=fmaxl(*high,nextafterl(value+error,INFINITY));
  *margin=fmaxl(*margin,error);
 }
}
bool ball_rigid_proxy_partition_overlap(const BallCollisionConvexAsset3D *parts,
 const BallRigidProxyDomain *domains,size_t count,uint64_t maximum,
 BallConvexOverlap3D *out){
 if(!parts||!domains||!out||!count||count>64||!maximum||maximum>UINT64_C(100000000))return false;
 BallConvexOverlap3D result={0};long double sum=0;BallCollisionAabb3D bounds[64];
 for(size_t i=0;i<count;i++){
  if(!ball_collision_convex_asset_3d_validate(&parts[i])||domains[i].count>10||
     parts[i].vertex_count>128||parts[i].face_count>256)return false;
  bounds[i]=(BallCollisionAabb3D){parts[i].local_vertices[0],parts[i].local_vertices[0]};
  for(size_t k=0;k<parts[i].vertex_count;k++){
   if(!spend(&result.work,maximum,1))return false;
   BallCollisionVec3 v=parts[i].local_vertices[k];
   bounds[i].min_m.x=fmin(bounds[i].min_m.x,v.x);bounds[i].min_m.y=fmin(bounds[i].min_m.y,v.y);bounds[i].min_m.z=fmin(bounds[i].min_m.z,v.z);
   bounds[i].max_m.x=fmax(bounds[i].max_m.x,v.x);bounds[i].max_m.y=fmax(bounds[i].max_m.y,v.y);bounds[i].max_m.z=fmax(bounds[i].max_m.z,v.z);
  }
  for(size_t k=0;k<domains[i].count;k++)for(size_t c=0;c<4;c++)if(!isfinite(domains[i].planes[k][c]))return false;
 }
 for(size_t i=0;i<count;i++)for(size_t j=i+1;j<count;j++){
  if(!spend(&result.work,maximum,1))return false;result.tested_pairs++;
  BallCollisionAabb3D a=bounds[i],b=bounds[j];
  double lo[3]={fmax(a.min_m.x,b.min_m.x),fmax(a.min_m.y,b.min_m.y),fmax(a.min_m.z,b.min_m.z)};
  double hi[3]={fmin(a.max_m.x,b.max_m.x),fmin(a.max_m.y,b.max_m.y),fmin(a.max_m.z,b.max_m.z)};
  if(hi[0]<=lo[0]||hi[1]<=lo[1]||hi[2]<=lo[2])continue;
  result.positive_aabb_pairs++;long double span[3];
  for(size_t c=0;c<3;c++)span[c]=(long double)hi[c]-lo[c]+8*DBL_EPSILON*(1+fabsl(hi[c])+fabsl(lo[c]));
  long double best=INFINITY;
  for(size_t p=0;p<domains[i].count;p++)for(size_t q=0;q<domains[j].count;q++){
   if(!spend(&result.work,maximum,4))return false;
   bool opposite=true;
   for(size_t c=0;c<4;c++)opposite&=fabs(domains[i].planes[p][c]+domains[j].planes[q][c])<=1e-12;
   if(!opposite)continue;
   const double *n=domains[i].planes[p];long double low_a,high_a,low_b,high_b,margin=0;
   if(!spend(&result.work,maximum,parts[i].vertex_count+parts[j].vertex_count))return false;
   support(&parts[i],n,&low_a,&high_a,&margin);support(&parts[j],n,&low_b,&high_b,&margin);
   long double width=nextafterl(high_a-low_b,INFINITY);
   width=fmaxl(0,width);
   long double n2=(long double)n[0]*n[0]+(long double)n[1]*n[1]+(long double)n[2]*n[2];
   n2*=1-32*LDBL_EPSILON;if(!(n2>0)||!isfinite(n2))return false;
   long double area=fabsl(n[0])*span[1]*span[2]+fabsl(n[1])*span[0]*span[2]+fabsl(n[2])*span[0]*span[1];
   area=nextafterl(area*(1+64*LDBL_EPSILON),INFINITY);
   long double bound=width*area/n2+64*DBL_EPSILON*span[0]*span[1]*span[2];
   if(!isfinite(bound)||bound<0)return false;
   best=fminl(best,nextafterl(bound,INFINITY));
   result.numeric_margin_m=fmax(result.numeric_margin_m,(double)(margin/sqrtl(n2)));
  }
  if(!isfinite(best))return false;
  sum=nextafterl(sum+best,INFINITY);
 }
 result.pairwise_volume_upper_m3=sum>0?nextafter((double)sum,INFINITY):0;
 if(!isfinite(result.pairwise_volume_upper_m3))return false;*out=result;return true;
}
