/* An embedded oriented polyhedron contains the intersection of its inward
 * face half-spaces (its visibility kernel). Cache only an inner box and ball
 * with every supporting inequality verified, never the convex hull of source.
 * Concave sources with an empty tested kernel keep the ordinary BVH path. */
static void kernel_build_at(BallSourceGeometryOracle3D *o,BallCollisionVec3 center) {
 const BallCollisionMeshSource3D *s=o->bvh.source;
 BallCollisionVec3 half=mul(sub(s->local_bounds.max_m,s->local_bounds.min_m),.5);
 long double radius=INFINITY,factor=1;
 for(size_t t=0;t<s->triangle_count;t++) {
  CoreMeshAssetRuntimeTriangle f=s->triangles[t];BallCollisionVec3 a=vertex(s,f.a);
  BallCollisionVec3 n=cross(sub(vertex(s,f.b),a),sub(vertex(s,f.c),a));
  long double norm=sqrtl((long double)n.x*n.x+(long double)n.y*n.y+(long double)n.z*n.z);
  long double room=(long double)n.x*((long double)a.x-center.x)+(long double)n.y*((long double)a.y-center.y)+(long double)n.z*((long double)a.z-center.z)-8*o->numeric_margin_m*norm;
  long double support=fabsl(n.x)*half.x+fabsl(n.y)*half.y+fabsl(n.z)*half.z;
  if(!(norm>0)||!(room>0)||!(support>0))return;
  radius=fminl(radius,room/norm);factor=fminl(factor,room/support);
 }
 if(!isfinite((double)radius)||!(radius>o->numeric_margin_m)||!(factor>0))return;
 double scale=(double)factor*(1-128*DBL_EPSILON);
 o->kernel_center=center;o->kernel_radius_m=nextafter((double)radius*(1-128*DBL_EPSILON),0);
 BallCollisionVec3 span=mul(half,scale);
 o->kernel_box=(BallCollisionAabb3D){sub(center,span),add(center,span)};
 o->kernel_box_valid=o->kernel_ball_valid=true;
 /* Verify the rounded stored bounds against EVERY source face. */
 for(size_t t=0;t<s->triangle_count;t++) {
  CoreMeshAssetRuntimeTriangle f=s->triangles[t];BallCollisionVec3 a=vertex(s,f.a);
  BallCollisionVec3 n=cross(sub(vertex(s,f.b),a),sub(vertex(s,f.c),a));
  long double norm=sqrtl((long double)n.x*n.x+(long double)n.y*n.y+(long double)n.z*n.z);
  long double room=(long double)n.x*((long double)a.x-center.x)+(long double)n.y*((long double)a.y-center.y)+(long double)n.z*((long double)a.z-center.z)-4*o->numeric_margin_m*norm;
  BallCollisionVec3 extreme={n.x>=0?o->kernel_box.max_m.x:o->kernel_box.min_m.x,n.y>=0?o->kernel_box.max_m.y:o->kernel_box.min_m.y,n.z>=0?o->kernel_box.max_m.z:o->kernel_box.min_m.z};
  long double box=(long double)n.x*((long double)extreme.x-center.x)+(long double)n.y*((long double)extreme.y-center.y)+(long double)n.z*((long double)extreme.z-center.z);
  if(box>room)o->kernel_box_valid=false;
  if((long double)o->kernel_radius_m*norm>room)o->kernel_ball_valid=false;
 }
 /* A homothetic copy of the source vertex hull is another inner kernel.
  * Verify every copied vertex against every source face; bounded small
  * meshes only. It supplies Euclidean covering witnesses near their faces. */
 if(s->vertex_count<=256&&s->triangle_count<=512) {
  long double alpha=1;
  for(size_t t=0;t<s->triangle_count;t++) {
   CoreMeshAssetRuntimeTriangle f=s->triangles[t];BallCollisionVec3 a=vertex(s,f.a);
   BallCollisionVec3 n=cross(sub(vertex(s,f.b),a),sub(vertex(s,f.c),a));long double norm=sqrtl((long double)n.x*n.x+(long double)n.y*n.y+(long double)n.z*n.z);
   long double room=(long double)n.x*((long double)a.x-center.x)+(long double)n.y*((long double)a.y-center.y)+(long double)n.z*((long double)a.z-center.z)-8*o->numeric_margin_m*norm,high=0;
   for(size_t v=0;v<s->vertex_count;v++){BallCollisionVec3 x=vertex(s,v);high=fmaxl(high,(long double)n.x*((long double)x.x-center.x)+(long double)n.y*((long double)x.y-center.y)+(long double)n.z*((long double)x.z-center.z));}
   if(!(high>0))return;alpha=fminl(alpha,room/high);
  }
  o->kernel_scale=(double)alpha*(1-128*DBL_EPSILON);o->kernel_hull_valid=isfinite(o->kernel_scale)&&o->kernel_scale>0;
  for(size_t t=0;t<s->triangle_count&&o->kernel_hull_valid;t++) {
   CoreMeshAssetRuntimeTriangle f=s->triangles[t];BallCollisionVec3 a=vertex(s,f.a),n=cross(sub(vertex(s,f.b),a),sub(vertex(s,f.c),a));long double norm=sqrtl((long double)n.x*n.x+(long double)n.y*n.y+(long double)n.z*n.z);
   for(size_t v=0;v<s->vertex_count;v++){BallCollisionVec3 x=add(center,mul(sub(vertex(s,v),center),o->kernel_scale));long double side=(long double)n.x*((long double)x.x-a.x)+(long double)n.y*((long double)x.y-a.y)+(long double)n.z*((long double)x.z-a.z);if(side > -4*o->numeric_margin_m*norm){o->kernel_hull_valid=false;break;}}
  }
 }

}
static void kernel_build(BallSourceGeometryOracle3D *o) {
 const BallCollisionMeshSource3D *s=o->bvh.source;
 kernel_build_at(o,mul(add(s->local_bounds.min_m,s->local_bounds.max_m),.5));
 /* An AABB midpoint may be outside a tetrahedron, or nearly on a convex
  * face. Compare the verified vertex barycenter instead of trusting either
  * candidate. For small hulls retain the least-contracted kernel witness. */
 BallCollisionVec3 base=vertex(s,0);long double x=0,y=0,z=0;
 for(size_t i=0;i<s->vertex_count;i++){BallCollisionVec3 v=vertex(s,i);x+=(long double)v.x-base.x;y+=(long double)v.y-base.y;z+=(long double)v.z-base.z;}
 BallCollisionVec3 center={base.x+(double)(x/s->vertex_count),base.y+(double)(y/s->vertex_count),base.z+(double)(z/s->vertex_count)};
 BallSourceGeometryOracle3D alternate=*o;alternate.kernel_box_valid=alternate.kernel_ball_valid=alternate.kernel_hull_valid=false;alternate.kernel_radius_m=alternate.kernel_scale=0;
 kernel_build_at(&alternate,center);
 bool better=alternate.kernel_hull_valid&&(!o->kernel_hull_valid||alternate.kernel_scale>o->kernel_scale);
 if(!alternate.kernel_hull_valid&&!o->kernel_hull_valid)better=alternate.kernel_ball_valid&&(!o->kernel_ball_valid||alternate.kernel_radius_m>o->kernel_radius_m);
 if(better){o->kernel_box=alternate.kernel_box;o->kernel_center=alternate.kernel_center;o->kernel_radius_m=alternate.kernel_radius_m;o->kernel_scale=alternate.kernel_scale;o->kernel_box_valid=alternate.kernel_box_valid;o->kernel_ball_valid=alternate.kernel_ball_valid;o->kernel_hull_valid=alternate.kernel_hull_valid;}
}
static bool kernel_contains(const BallSourceGeometryOracle3D *o,
 const BallCollisionVec3 *points,size_t count,BallSourceGeometryBudget3D *budget,bool *out) {
 bool box=o->kernel_box_valid,ball=o->kernel_ball_valid;
 for(size_t i=0;i<count&&(box||ball);i++) {
  if(!spend(budget))return false;
  BallCollisionVec3 p=points[i];
  if(box&&(p.x<o->kernel_box.min_m.x||p.x>o->kernel_box.max_m.x||p.y<o->kernel_box.min_m.y||p.y>o->kernel_box.max_m.y||p.z<o->kernel_box.min_m.z||p.z>o->kernel_box.max_m.z))box=false;
  long double x=(long double)p.x-o->kernel_center.x,y=(long double)p.y-o->kernel_center.y,z=(long double)p.z-o->kernel_center.z;
  long double radius=fmax(0,o->kernel_radius_m-o->numeric_margin_m);
  if(ball&&x*x+y*y+z*z>radius*radius)ball=false;
 }
 *out=box||ball;return true;
}
