/* Vertices of an embedded source/cell intersection occur on clipped original
 * triangles or at cell corners inside the source. Covering their convex hull
 * therefore covers the WHOLE source solid in the cell, including nonconvex
 * source pieces. Capacity/ambiguity only disables this optional proof. */
static double source_cell_coordinate(BallCollisionVec3 p,unsigned axis){return axis==0?p.x:axis==1?p.y:p.z;}
static bool source_cell_triangle(const BallCollisionMeshSource3D *s,size_t id,
 BallCollisionAabb3D bounds,GeometryPointCloud *cloud,BallSourceGeometryBudget3D *budget) {
 CoreMeshAssetRuntimeTriangle face=s->triangles[id];size_t ids[]={face.a,face.b,face.c};BallCollisionVec3 polygon[16],next[16];size_t count=3;
 for(size_t i=0;i<3;i++){CoreObjectVec3 p=s->vertices[ids[i]].position;polygon[i]=(BallCollisionVec3){p.x,p.y,p.z};}
 for(unsigned axis=0;axis<3&&count;axis++)for(unsigned side=0;side<2&&count;side++) {
  double h=source_cell_coordinate(side?bounds.max_m:bounds.min_m,axis);size_t used=0;
  for(size_t i=0;i<count;i++) {
   if(!union_spend(budget)||!union_spend(budget))return false;
   BallCollisionVec3 a=polygon[i],b=polygon[(i+1)%count];
   long double da=side?(long double)source_cell_coordinate(a,axis)-h:(long double)h-source_cell_coordinate(a,axis);
   long double db=side?(long double)source_cell_coordinate(b,axis)-h:(long double)h-source_cell_coordinate(b,axis);
   if(da<=0){if(used==16){cloud->full=true;return true;}next[used++]=a;}
   if((da<0&&db>0)||(da>0&&db<0)) {
    if(used==16){cloud->full=true;return true;}long double t=da/(da-db);
    BallCollisionVec3 p={a.x+(double)(t*((long double)b.x-a.x)),a.y+(double)(t*((long double)b.y-a.y)),a.z+(double)(t*((long double)b.z-a.z))};
    if(axis==0)p.x=h;else if(axis==1)p.y=h;else p.z=h;next[used++]=p;
   }
  }
  count=used;memcpy(polygon,next,count*sizeof(*polygon));
 }
 for(size_t i=0;i<count&&!cloud->full;i++)if(!geometry_cloud_add(cloud,polygon[i],budget))return false;
 return true;
}
static bool source_cell_node(const BallSourceGeometryOracle3D *o,size_t index,
 BallCollisionAabb3D bounds,GeometryPointCloud *cloud,BallSourceGeometryBudget3D *budget) {
 if(cloud->full)return true;if(!union_spend(budget))return false;
 const BallCollisionStaticMeshBvhNode3D *node=&o->bvh.nodes[index];BallCollisionAabb3D b=node->bounds;
 if(b.max_m.x<bounds.min_m.x||b.min_m.x>bounds.max_m.x||b.max_m.y<bounds.min_m.y||b.min_m.y>bounds.max_m.y||b.max_m.z<bounds.min_m.z||b.min_m.z>bounds.max_m.z)return true;
 if(node->leaf) {
  for(size_t i=0;i<node->count&&!cloud->full;i++) {
   if(!union_spend(budget))return false;
   if(!source_cell_triangle(o->bvh.source,o->bvh.triangle_indices[node->start+i],bounds,cloud,budget))return false;
  }
  return true;
 }
 return source_cell_node(o,node->left,bounds,cloud,budget)&&source_cell_node(o,node->right,bounds,cloud,budget);
}
static bool source_cell_cover(const BallGeometryOracleSet3D *from,const BallGeometryOracleSet3D *to,
 const BallCollisionVec3 corners[8],BallCollisionAabb3D bounds,unsigned depth,
 const BallGeometryCertificateConfig3D *config,BallSourceGeometryBudget3D *budget,BallGeometryCertificate3D *result,bool *covered) {
 *covered=false;
 if(from->count!=1||from->children[0].bvh.source->triangle_count<=512||to->count<2||depth<6)return true;
 bool interior=false;
 if(!ball_source_geometry_oracle_3d_contains(&from->children[0],corners,8,budget,&interior))return false;
 if(interior)return true; /* Exact source clipping cannot improve a full box. */
 double error=256*margin(from),tolerance=config->tolerance_m-error;
 if(!(tolerance>0))return true;
 double expand=4*margin(from);BallCollisionAabb3D outer={sub(bounds.min_m,(BallCollisionVec3){expand,expand,expand}),add(bounds.max_m,(BallCollisionVec3){expand,expand,expand})};
 if(!(outer.min_m.x<bounds.min_m.x&&outer.min_m.y<bounds.min_m.y&&outer.min_m.z<bounds.min_m.z&&outer.max_m.x>bounds.max_m.x&&outer.max_m.y>bounds.max_m.y&&outer.max_m.z>bounds.max_m.z))return true;
 GeometryPointCloud cloud={0};
 if(!source_cell_node(&from->children[0],0,outer,&cloud,budget))return false;
 if(cloud.full||!cloud.count)return true;
 for(size_t i=0;i<8&&!cloud.full;i++) {
  BallSourceGeometryPoint3D q;
  if(!ball_source_geometry_oracle_3d_point(&from->children[0],corners[i],budget,&q))return false;
  if(q.signed_distance_m<=8*margin(from)&&!geometry_cloud_add(&cloud,corners[i],budget))return false;
 }
 if(cloud.full)return true;
 for(size_t i=0;i<to->count;i++) {
  bool pass=false;
  if(!ball_source_geometry_oracle_3d_convex_covers(&to->children[i],cloud.points,cloud.count,tolerance,budget,&pass))return false;
  if(pass){*covered=true;return true;}
 }
 BallGeometryCertificateConfig3D local=*config;local.tolerance_m=tolerance;
 return union_cloud_cover(to,cloud.points,cloud.count,depth,&local,budget,result,covered);
}
