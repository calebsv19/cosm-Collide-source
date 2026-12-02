#include "interop/rigid_scene_sphere.h"
#include "physics/collision3d/collision_geometry_3d.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
bool ball_rigid_scene_sphere_apply(BallRigidSceneAsset *a,double radius) {
  if(!a || !isfinite(radius) || radius<1e-6 || radius>100)return false;
  /* Source coordinates, not principalized proxy vertices. Closed convexity was
   * independently checked by the ordinary STL compiler. Require all vertices
   * on the sphere and every triangle plane within3% of the analytical surface.
   * The visible approximation is explicit; it never defines collision normals. */
  for(size_t i=0;i<a->visible.vertex_count;i++) {
    CoreObjectVec3 v=a->visible.vertices[i].position;
    if(fabs(sqrt(v.x*v.x+v.y*v.y+v.z*v.z)-radius)>1e-9*radius)return false;
  }
  for(size_t i=0;i<a->visible.triangle_count;i++) {
    CoreMeshAssetRuntimeTriangle t=a->visible.triangles[i];
    CoreObjectVec3 x=a->visible.vertices[t.a].position,y=a->visible.vertices[t.b].position,z=a->visible.vertices[t.c].position;
    BallCollisionVec3 u={y.x-x.x,y.y-x.y,y.z-x.z},v={z.x-x.x,z.y-x.y,z.z-x.z};
    BallCollisionVec3 n=ball_collision_geometry_vec3_cross(u,v);
    double length=ball_collision_geometry_vec3_length(n);
    if(!(length>0) || fabs(n.x*x.x+n.y*x.y+n.z*x.z)/length<.97*radius)return false;
  }
  a->sphere_radius_m=radius;a->metadata.shape=CORE_SCENE_RIGID_ANALYTIC_SPHERE;
  memset(a->metadata.source_center_m,0,sizeof(a->metadata.source_center_m));
  memset(a->metadata.principal_to_source,0,sizeof(a->metadata.principal_to_source));
  for(int i=0;i<3;i++){a->metadata.principal_to_source[3*i+i]=1;a->metadata.inertia_per_kg[i]=.4*radius*radius;}
  return true;
}
bool ball_rigid_scene_sphere_record(const BallRigidSceneAsset *a,char *bytes,size_t size) {
  if(!a || !bytes || a->sphere_radius_m<=0)return false;
  double moment=.4*a->sphere_radius_m*a->sphere_radius_m;
  int n=snprintf(bytes,size,BALL_RIGID_SPHERE_MAGIC "radius_m %a\nasset_id %s\nsource_sha256 %s\nengine_sha256 %s\nframe_moments %a %a %a\n",
      a->sphere_radius_m,a->metadata.id,a->metadata.source_sha256,BALL_RIGID_SCENE_ENGINE_SHA256,moment,moment,moment);
  return n>0 && (size_t)n<size;
}
