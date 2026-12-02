/* Source-region half-spaces are construction metadata. Enumerating their box
 * intersections retains material corners that exterior triangles cannot supply.
 * This path is used only by the explicit feature profile. */
static BallCollisionVec3 feature_interior_probe(BallCollisionVec3 p,BallCollisionVec3 center) {
 double length=sqrt(dot(subtract(center,p),subtract(center,p)));
 return length>1e-14?interpolate(p,center,fmin(1e-8/length,1e-5)):p;
}
static bool feature_region_vertices(Context *c,const SourceRegion *r,BallCollisionVec3 *points,size_t *count,BallCollisionVec3 *center) {
 if(r->plane_count>6){c->failure=BALL_SOURCE_PARTITION_3D_CAPACITY;return false;}
 Plane planes[12];size_t n=6+r->plane_count;*count=0;*center=(BallCollisionVec3){0};
 for(size_t axis=0;axis<3;axis++)for(size_t side=0;side<2;side++){
  Plane p={{0,0,0},side?coordinate(r->high,axis):-coordinate(r->low,axis)};set_coordinate(&p.normal,axis,side?1:-1);planes[2*axis+side]=p;
 }
 for(size_t i=0;i<r->plane_count;i++)planes[6+i]=r->planes[i];
 for(size_t i=0;i<n;i++)for(size_t j=i+1;j<n;j++)for(size_t k=j+1;k<n;k++){
  if(!spend(c,n))return false;
  BallCollisionVec3 cross=ball_collision_geometry_vec3_cross(planes[j].normal,planes[k].normal);double det=dot(planes[i].normal,cross);
  if(fabs(det)<1e-12)continue;
  BallCollisionVec3 q=ball_collision_geometry_vec3_scale(cross,planes[i].offset/det);
  q=ball_collision_geometry_vec3_add(q,ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_cross(planes[k].normal,planes[i].normal),planes[j].offset/det));
  q=ball_collision_geometry_vec3_add(q,ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_cross(planes[i].normal,planes[j].normal),planes[k].offset/det));
  bool inside=true;for(size_t a=0;a<n;a++)inside &= dot(planes[a].normal,q)<=planes[a].offset+1e-12;
  if(!inside)continue;bool duplicate=false;for(size_t a=0;a<*count;a++)duplicate |= dot(subtract(q,points[a]),subtract(q,points[a]))<1e-24;
  if(duplicate)continue;if(*count==64){c->failure=BALL_SOURCE_PARTITION_3D_CAPACITY;return false;}points[(*count)++]=q;
 }
 for(size_t i=0;i<*count;i++)*center=ball_collision_geometry_vec3_add(*center,ball_collision_geometry_vec3_scale(points[i],1. / *count));
 return true;
}
