#include "physics/rigid3d/rigid_cast_response_normal_3d.h"
#include "physics/collision3d/collision_convex_manifold_3d.h"
#include <math.h>
static BallCollisionVec3 rotate(BallCollisionQuat3D q,BallCollisionVec3 v) {
  BallCollisionVec3 u={q.x,q.y,q.z};
  BallCollisionVec3 uv=ball_collision_geometry_vec3_cross(u,v),uuv=ball_collision_geometry_vec3_cross(u,uv);
  return ball_collision_geometry_vec3_add(v,ball_collision_geometry_vec3_add(ball_collision_geometry_vec3_scale(uv,2*q.w),ball_collision_geometry_vec3_scale(uuv,2)));
}
static bool support_face(const BallGjkShape3D *s,BallCollisionVec3 n) {
  const BallCollisionConvexAsset3D *a=s->data.convex_asset;
  for(size_t i=0;i<a->face_count;i++) {
    BallCollisionVec3 normal;
    if(ball_collision_geometry_vec3_normalize(rotate(s->orientation,a->faces[i].outward_normal),&normal) &&
       ball_collision_geometry_vec3_dot(normal,n)>1-1e-12)return true;
  }
  return false;
}
bool ball_rigid_cast_response_normal_3d(const BallGjkShape3D *a,
    const BallGjkShape3D *b,double margin,BallCollisionVec3 *out,double *gap_out) {
  if(!out||!gap_out||!isfinite(margin)||margin<=0||!ball_gjk_shape_3d_validate(a)||!ball_gjk_shape_3d_validate(b)||
     a->kind!=BALL_GJK_SHAPE_3D_CONVEX_ASSET||b->kind!=BALL_GJK_SHAPE_3D_CONVEX_ASSET)return false;
  if(a->data.convex_asset->vertex_count>256||b->data.convex_asset->vertex_count>256||
     a->data.convex_asset->face_count>512||b->data.convex_asset->face_count>512)return false;
  /* Stored convex face normals are derived in local coordinates. They do not
   * lose direction precision when world witnesses approach within 1e-7m. */
  bool found=false;BallCollisionVec3 selected={0};double selected_gap=0;
  for(int side=0;side<2;side++) {
    const BallGjkShape3D *s=side?b:a;
    for(size_t i=0;i<s->data.convex_asset->face_count;i++) {
      BallCollisionVec3 n;
      if(!ball_collision_geometry_vec3_normalize(rotate(s->orientation,s->data.convex_asset->faces[i].outward_normal),&n))return false;
      if(side)n=ball_collision_geometry_vec3_scale(n,-1);
      BallCollisionVec3 minus=ball_collision_geometry_vec3_scale(n,-1),pa,pb;
      if(!support_face(a,n)||!support_face(b,minus))continue;
      if(!ball_gjk_shape_support_3d(a,n,&pa)||!ball_gjk_shape_support_3d(b,minus,&pb))return false;
      double gap=ball_collision_geometry_vec3_dot(ball_collision_geometry_vec3_sub(pb,pa),n);
      if(!isfinite(gap))return false;
      if(fabs(gap)>margin)continue;
      /* Verify a finite overlapping face patch, not merely parallel planes.
       * Projection is query-local and bounded by the cast contact margin;
       * it never relocates a runtime body or changes the time of impact. */
      BallGjkShape3D projected=*b;
      projected.position_m=ball_collision_geometry_vec3_sub(projected.position_m,ball_collision_geometry_vec3_scale(n,gap));
      BallConvexSupportManifold3D patch;
      if(!ball_convex_face_contact_patch_3d(a,&projected,n,&patch))continue;
      /* Two different near-contact face axes are an edge/corner ambiguity.
       * Do not silently pick a convenient face or an approximate fallback. */
      if(found && ball_collision_geometry_vec3_dot(selected,n)<1-1e-12)return false;
      if(!found||gap>selected_gap){selected=n;selected_gap=gap;}
      found=true;
    }
  }
  if(!found)return false;
  *out=selected;*gap_out=selected_gap;return true;
}
