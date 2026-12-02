/* Independent two-region covering proof. A single plane partitions a box;
 * each half is covered through verified convex-kernel witnesses in one target.
 * This proves the UNION, without assuming a convex union or ignoring a gap. */
static bool union_spend(BallSourceGeometryBudget3D *b) {
 if(!b->remaining){b->failure=1;return false;}--b->remaining;++b->used;return true;
}
static bool union_near_bounds(BallCollisionVec3 p,BallCollisionAabb3D b,double t) {
 return p.x>=b.min_m.x-t&&p.x<=b.max_m.x+t&&p.y>=b.min_m.y-t&&p.y<=b.max_m.y+t&&p.z>=b.min_m.z-t&&p.z<=b.max_m.z+t;
}
typedef struct UnionPlane {BallCollisionVec3 normal;double offset,score;} UnionPlane;
#include "physics/collision3d/collision_geometry_carrier_cloud_3d.inc"
/* Clip a convex V-cloud. All actual edges are among its point pairs; extra
 * intersections lie inside the clipped hull. Exact deduplication changes no
 * geometry. Reject numerically ill-conditioned cuts instead of guessing. */
static bool union_clip_cloud(const BallCollisionVec3 *points,size_t count,
 BallCollisionVec3 n,double h,double numeric_margin,GeometryPointCloud *left,GeometryPointCloud *right,
 BallSourceGeometryBudget3D *budget,bool *available) {
 *available=false;long double side[GEOMETRY_CLOUD_POINTS];double scale=fmax(1,fabs(h));
 for(size_t i=0;i<count;i++)scale=fmax(scale,fmax(fabs(points[i].x),fmax(fabs(points[i].y),fabs(points[i].z))));
 double rounding=64*DBL_EPSILON*scale;
 for(size_t i=0;i<count;i++) {
  if(!union_spend(budget))return false;
  side[i]=(long double)n.x*points[i].x+(long double)n.y*points[i].y+(long double)n.z*points[i].z-h;
  if(fabsl(side[i])<=rounding)return true;
  if(!geometry_cloud_add(side[i]<0?left:right,points[i],budget))return false;
 }
 for(size_t i=0;i<count;i++)for(size_t j=i+1;j<count;j++) {
  if(!union_spend(budget))return false;
  if((side[i]<0&&side[j]>0)||(side[i]>0&&side[j]<0)) {
   double edge=length(sub(points[j],points[i])),denominator=(double)fabsl(side[i]-side[j]);
   if(256*DBL_EPSILON*scale*(1+edge/denominator)>numeric_margin)return true;
   long double t=side[i]/(side[i]-side[j]);
   BallCollisionVec3 p={points[i].x+(double)(t*((long double)points[j].x-points[i].x)),points[i].y+(double)(t*((long double)points[j].y-points[i].y)),points[i].z+(double)(t*((long double)points[j].z-points[i].z))};
   if(!geometry_cloud_add(left,p,budget)||!geometry_cloud_add(right,p,budget))return false;
   if(left->full||right->full)return true;
  }
 }
 *available=left->count>0&&right->count>0&&!left->full&&!right->full;return true;
}
static bool union_cloud_recursive(const BallGeometryOracleSet3D *to,const BallCollisionVec3 *points,size_t count,
 unsigned depth,unsigned level,const BallGeometryCertificateConfig3D *config,
 BallSourceGeometryBudget3D *budget,BallGeometryCertificate3D *result,unsigned *nodes,bool tested,bool *covered) {
 *covered=false;if(!count||count>GEOMETRY_CLOUD_POINTS||*nodes>=64)return true;
 ++*nodes;
 if(!tested) {
  if(!cell(result,config,depth))return false;
  for(size_t i=0;i<to->count;i++) {
   bool pass=false;if(!ball_source_geometry_oracle_3d_convex_covers(&to->children[i],points,count,config->tolerance_m-256*margin(to),budget,&pass))return false;
   if(pass){*covered=true;return true;}
  }
 }
 if(level>=3||depth>=config->max_depth)return true;
 BallCollisionAabb3D bounds={points[0],points[0]};BallCollisionVec3 center={0};
 for(size_t i=0;i<count;i++){bounds.min_m.x=fmin(bounds.min_m.x,points[i].x);bounds.min_m.y=fmin(bounds.min_m.y,points[i].y);bounds.min_m.z=fmin(bounds.min_m.z,points[i].z);bounds.max_m.x=fmax(bounds.max_m.x,points[i].x);bounds.max_m.y=fmax(bounds.max_m.y,points[i].y);bounds.max_m.z=fmax(bounds.max_m.z,points[i].z);center=add(center,mul(points[i],1.0/count));}
 bool possible[GEOMETRY_CLOUD_POINTS]={0};BallCollisionChildMask3D choices[GEOMETRY_CLOUD_POINTS]={0};size_t candidates[3]={SIZE_MAX,SIZE_MAX,SIZE_MAX},scores[3]={0};double tolerance=config->tolerance_m-256*margin(to);
 if(!(tolerance>0))return true;
 for(size_t i=0;i<to->count;i++) {
  if(!union_spend(budget))return false;if(!to->children[i].kernel_hull_valid)continue;
  BallCollisionAabb3D b=to->children[i].bvh.source->local_bounds;
  if(bounds.max_m.x<b.min_m.x-tolerance||bounds.min_m.x>b.max_m.x+tolerance||bounds.max_m.y<b.min_m.y-tolerance||bounds.min_m.y>b.max_m.y+tolerance||bounds.max_m.z<b.min_m.z-tolerance||bounds.min_m.z>b.max_m.z+tolerance)continue;
  size_t score=0;
  for(size_t j=0;j<count;j++){if(!union_spend(budget))return false;if(union_near_bounds(points[j],b,tolerance)){possible[j]=true;ball_child_mask_set(&choices[j],i);score++;}}
  bool inner=false;if(!ball_source_geometry_oracle_3d_contains(&to->children[i],&center,1,budget,&inner))return false;if(inner)score+=count;
  size_t at=0;while(at<3&&scores[at]>=score)at++;if(at==3)continue;
  for(size_t j=2;j>at;j--){scores[j]=scores[j-1];candidates[j]=candidates[j-1];}scores[at]=score;candidates[at]=i;
 }
 for(size_t i=0;i<count;i++) {
  if(!possible[i])return true;
  /* Vertex coverage is only a necessary search condition, NEVER a solid
   * certificate. It rejects impossible convex domains before splitting. */
  bool pass=false;
  for(size_t child=0;child<to->count;child++)if(ball_child_mask_has(choices[i],child)) {
   if(!ball_source_geometry_oracle_3d_convex_covers(&to->children[child],&points[i],1,tolerance,budget,&pass))return false;
   if(pass)break;
  }
  if(!pass)return true;
 }
 for(size_t choice=0;choice<3&&candidates[choice]!=SIZE_MAX;choice++) {
  const BallCollisionMeshSource3D *s=to->children[candidates[choice]].bvh.source;UnionPlane planes[4];size_t plane_count=0;BallCollisionVec3 half=mul(sub(bounds.max_m,bounds.min_m),.5);
  for(size_t f=0;f<s->triangle_count;f++) {
   if(!union_spend(budget))return false;CoreMeshAssetRuntimeTriangle tri=s->triangles[f];CoreObjectVec3 av=s->vertices[tri.a].position,bv=s->vertices[tri.b].position,cv=s->vertices[tri.c].position;
   BallCollisionVec3 x={av.x,av.y,av.z},y={bv.x,bv.y,bv.z},z={cv.x,cv.y,cv.z};BallCollisionVec3 n=ball_collision_geometry_vec3_cross(sub(y,x),sub(z,x));double norm=length(n);if(!(norm>0))return false;n=mul(n,1/norm);
   double h=ball_collision_geometry_vec3_dot(n,x)+tolerance*.5,d=ball_collision_geometry_vec3_dot(n,center)-h,r=fabs(n.x)*half.x+fabs(n.y)*half.y+fabs(n.z)*half.z;
   if(d-r>=-4*margin(to)||d+r<=4*margin(to))continue;
   bool duplicate=false;for(size_t j=0;j<plane_count;j++)if(ball_collision_geometry_vec3_dot(n,planes[j].normal)>1-1e-10&&fabs(h-planes[j].offset)<=256*margin(to)){duplicate=true;break;}if(duplicate)continue;
   UnionPlane plane={n,h,-fabs(d)};size_t at=0;while(at<plane_count&&planes[at].score>plane.score)at++;if(at==4)continue;
   for(size_t j=plane_count<4?plane_count:3;j>at;j--)planes[j]=planes[j-1];planes[at]=plane;if(plane_count<4)plane_count++;
  }
  for(size_t p=0;p<plane_count;p++) {
   GeometryPointCloud left={0},right={0};bool available=false;
   if(!union_clip_cloud(points,count,planes[p].normal,planes[p].offset,margin(to),&left,&right,budget,&available))return false;
   if(!available)continue;
   bool a=false,b=false;
   if(!union_cloud_recursive(to,left.points,left.count,depth+1,level+1,config,budget,result,nodes,false,&a))return false;
   if(!a)continue;
   if(!union_cloud_recursive(to,right.points,right.count,depth+1,level+1,config,budget,result,nodes,false,&b))return false;
   if(b){*covered=true;return true;}
  }
 }
 return true;
}
static bool union_cloud_cover(const BallGeometryOracleSet3D *to,const BallCollisionVec3 *points,size_t count,
 unsigned depth,const BallGeometryCertificateConfig3D *config,BallSourceGeometryBudget3D *budget,
 BallGeometryCertificate3D *result,bool *covered) {
 *covered=false;if(to->count<2||config->tolerance_m<=256*margin(to))return true;
 unsigned nodes=0;return union_cloud_recursive(to,points,count,depth,0,config,budget,result,&nodes,true,covered);
}
static bool union_box_cover(const BallGeometryOracleSet3D *to,const BallCollisionVec3 box[8],
 BallCollisionAabb3D bounds,unsigned depth,const BallGeometryCertificateConfig3D *config,
 BallSourceGeometryBudget3D *budget,BallGeometryCertificate3D *result,bool *covered) {
 (void)bounds;return union_cloud_cover(to,box,8,depth,config,budget,result,covered);
}
