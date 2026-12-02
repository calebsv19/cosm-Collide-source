#include "interop/rigid_scene_support_geometry.h"
#include <math.h>
static BallCollisionVec3 add(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_add(a,b);}
static BallCollisionVec3 mul(BallCollisionVec3 a,double k){return ball_collision_geometry_vec3_scale(a,k);}
static double dot(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_dot(a,b);}
static double len(BallCollisionVec3 a){return sqrt(dot(a,a));}
static BallCollisionVec3 cross(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_cross(a,b);}
static BallCollisionVec3 rotate(BallCollisionQuat3D q,BallCollisionVec3 v){BallCollisionVec3 u={q.x,q.y,q.z},t=mul(cross(u,v),2);return add(v,add(mul(t,q.w),cross(u,t)));}
/* Recognize all eight DISTINCT corners in a supplied orthonormal world frame.
 * Extents alone would silently admit a tetrahedron or a hull with bevels. */
bool ball_rigid_scene_support_box(const BallRigid3DCompoundBody *b,BallCollisionVec3 axes[3],double lo[3],double hi[3]){
 BallGjkShape3D s;if(!b->compound||b->compound->child_count!=1||b->compound->children[0].has_material_override||b->analytic_sphere_radius_m||
 !ball_rigid3d_compound_body_child_shape(b,0,&s)||s.kind!=BALL_GJK_SHAPE_3D_CONVEX_ASSET||s.data.convex_asset->vertex_count!=8)return false;
 BallCollisionVec3 pts[8];for(int j=0;j<3;j++){lo[j]=INFINITY;hi[j]=-INFINITY;}
 for(int i=0;i<8;i++){
  pts[i]=add(s.position_m,rotate(s.orientation,s.data.convex_asset->local_vertices[i]));
  for(int j=0;j<3;j++){double v=dot(pts[i],axes[j]);lo[j]=fmin(lo[j],v);hi[j]=fmax(hi[j],v);}}
 unsigned mask=0;
 for(int i=0;i<8;i++){unsigned corner=0;for(int j=0;j<3;j++){
  double v=dot(pts[i],axes[j]);if(hi[j]-lo[j]<=1e-12)return false;
  if(fabs(v-lo[j])<=1e-12){}else if(fabs(v-hi[j])<=1e-12)corner|=1u<<j;else return false;}
  if(mask&(1u<<corner))return false;mask|=1u<<corner;}
 return mask==255;
}
double ball_rigid_scene_support_inertia(const BallRigidBody3D *b,BallCollisionVec3 axis){
 BallCollisionQuat3D inv={b->orientation.w,-b->orientation.x,-b->orientation.y,-b->orientation.z};
 BallCollisionVec3 v=rotate(inv,axis),iv={v.x*b->inertia_kg_m2.x,v.y*b->inertia_kg_m2.y,v.z*b->inertia_kg_m2.z};
 if(len(cross(v,iv))>1e-12*len(iv))return 0;return dot(v,iv);
}
