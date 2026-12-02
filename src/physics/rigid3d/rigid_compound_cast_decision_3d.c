#include "physics/rigid3d/rigid_compound_cast_decision_3d.h"
#include "physics/rigid3d/rigid_cast_response_normal_3d.h"
#include "physics/rigid3d/rigid_compound_body_3d.h"
#include <math.h>
#include "physics/collision3d/collision_convex_broadphase_3d.h"
#include <string.h>
static bool same_rotation(BallCollisionQuat3D a,BallCollisionQuat3D b) {
  double direct=fabs(a.w-b.w)+fabs(a.x-b.x)+fabs(a.y-b.y)+fabs(a.z-b.z);
  double negated=fabs(a.w+b.w)+fabs(a.x+b.x)+fabs(a.y+b.y)+fabs(a.z+b.z);
  return fmin(direct,negated)<=1e-10;
}
static bool shape(const BallRigidCompoundMotion3D *m,size_t child,double t,BallGjkShape3D *out) {
  BallCollisionVec3 p=ball_collision_geometry_vec3_add(m->start_position_m,
      ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_sub(m->end_position_m,m->start_position_m),t));
  BallRigid3DCompoundBody body;
  return ball_rigid3d_compound_body_init_static(&body,1,m->compound,p,m->start_orientation,(BallRigidBodyMaterial3D){1,0}) &&
      ball_rigid3d_compound_body_child_shape(&body,child,out);
}
static bool unit_rotation(BallCollisionQuat3D q) {
  double norm=hypot(hypot(q.w,q.x),hypot(q.y,q.z));
  return isfinite(norm)&&fabs(norm-1)<=1e-10;
}
static bool valid(const BallRigidCompoundMotion3D *m) {
  if(!m||!unit_rotation(m->start_orientation)||!unit_rotation(m->end_orientation)||
     !ball_collision_compound_asset_3d_validate(m->compound)||m->compound->child_count>BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN)return false;
  for(size_t i=0;i<m->compound->child_count;i++) {
    const BallCollisionConvexAsset3D *asset=m->compound->children[i].asset;
    if(asset->vertex_count>256||asset->face_count>512)return false;
  }
  BallRigid3DCompoundBody body;
  return ball_rigid3d_compound_body_init_static(&body,1,m->compound,m->start_position_m,m->start_orientation,(BallRigidBodyMaterial3D){1,0}) && ball_rigid3d_compound_body_validate(&body) &&
      ball_rigid3d_compound_body_init_static(&body,1,m->compound,m->end_position_m,m->end_orientation,(BallRigidBodyMaterial3D){1,0}) && ball_rigid3d_compound_body_validate(&body);
}
bool ball_rigid3d_compound_cast_decision_3d(const BallRigidCompoundMotion3D *a,
    const BallRigidCompoundMotion3D *b,const BallCollisionConvexCastConfig3D *cfg,
    BallRigidCompoundCastDecision3D *out) {
  if(!out||!valid(a)||!valid(b)||!ball_collision_convex_cast_3d_config_validate(cfg))return false;
  BallRigidCompoundCastDecision3D r={0};
  r.child_a=r.child_b=SIZE_MAX;r.toi_fraction=1;
  if(!same_rotation(a->start_orientation,a->end_orientation)||!same_rotation(b->start_orientation,b->end_orientation)) {
    r.failure_kind=BALL_COLLISION_CONVEX_CAST_FAILURE_3D_UNSUPPORTED_ROTATION;*out=r;return false;
  }
  BallRigidCompoundMotion3D local[2]={*a,*b};BallCollisionVec3 origin=a->start_position_m;
  for(int i=0;i<2;i++) {
    local[i].start_position_m=ball_collision_geometry_vec3_sub(local[i].start_position_m,origin);
    local[i].end_position_m=ball_collision_geometry_vec3_sub(local[i].end_position_m,origin);
  }
  /* Initial states are classified before the legacy future-hit selector.
   * Distance-query exhaustion is explicit, including on an initial scan. */
  for(size_t i=0;i<a->compound->child_count;i++)for(size_t j=0;j<b->compound->child_count;j++) {
    BallGjkShape3D sa,sb;BallGjkDistanceResult3D d={0};
    BallCollisionAabb3D aa,ab;
    if(!shape(&local[0],i,0,&sa)||!shape(&local[1],j,0,&sb)||
       !ball_collision_convex_broadphase_3d_shape_aabb(&sa,0,&aa)||
       !ball_collision_convex_broadphase_3d_shape_aabb(&sb,0,&ab)) return false;
    /* Disjoint padded bounds cannot be initially touching/overlapping.
     * Future motion still goes through the independent swept child envelope. */
    double margin=2*cfg->target_tolerance_m;
    if(aa.min_m.x-ab.max_m.x>margin || ab.min_m.x-aa.max_m.x>margin ||
       aa.min_m.y-ab.max_m.y>margin || ab.min_m.y-aa.max_m.y>margin ||
       aa.min_m.z-ab.max_m.z>margin || ab.min_m.z-aa.max_m.z>margin) continue;
    ++r.initial_pairs_tested;
    if(!ball_gjk_distance_3d(&sa,&sb,&cfg->distance_config,&d)||d.kind==BALL_GJK_DISTANCE_3D_ITERATION_LIMIT) {
      r.kind=BALL_COLLISION_CONVEX_CAST_3D_INVALID;
      r.failure_kind=d.kind==BALL_GJK_DISTANCE_3D_ITERATION_LIMIT?BALL_COLLISION_CONVEX_CAST_FAILURE_3D_DISTANCE_ITERATION_LIMIT:BALL_COLLISION_CONVEX_CAST_FAILURE_3D_DISTANCE_QUERY;*out=r;return false;
    }
    BallCollisionConvexCastKind3D kind=d.kind==BALL_GJK_DISTANCE_3D_OVERLAP?BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP:
      (d.kind==BALL_GJK_DISTANCE_3D_TOUCHING||d.distance_m<=cfg->target_tolerance_m)?BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING:BALL_COLLISION_CONVEX_CAST_3D_NO_HIT;
    if(kind==BALL_COLLISION_CONVEX_CAST_3D_NO_HIT)continue;
    if(r.kind!=BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP &&
       (r.kind!=BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING||kind==BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP)) {
      r.kind=kind;r.child_a=i;r.child_b=j;r.toi_fraction=0;
    }
  }
  if(r.kind!=BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP && r.kind!=BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING) {
    r.future_query_performed=true;
    if(!ball_rigid3d_compound_cast_3d(&local[0],&local[1],cfg,&r.future_cast)) {
      r.kind=BALL_COLLISION_CONVEX_CAST_3D_INVALID;
      r.failure_kind=r.future_cast.failure_kind==BALL_COLLISION_CONVEX_CAST_FAILURE_3D_NONE?
          BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_MOTION:r.future_cast.failure_kind;
      *out=r;return false;
    }
    r.kind=r.future_cast.hit?BALL_COLLISION_CONVEX_CAST_3D_HIT:BALL_COLLISION_CONVEX_CAST_3D_NO_HIT;
    r.child_a=r.future_cast.earliest_child_a;r.child_b=r.future_cast.earliest_child_b;r.toi_fraction=r.future_cast.toi_fraction;
  }
  if(r.kind==BALL_COLLISION_CONVEX_CAST_3D_HIT||r.kind==BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING) {
    BallGjkShape3D sa,sb;
    if(!shape(&local[0],r.child_a,r.toi_fraction,&sa)||!shape(&local[1],r.child_b,r.toi_fraction,&sb)) {
      r.kind=BALL_COLLISION_CONVEX_CAST_3D_INVALID;r.failure_kind=BALL_COLLISION_CONVEX_CAST_FAILURE_3D_INVALID_MOTION;*out=r;return false;
    }
    r.response_normal_valid=ball_rigid_cast_response_normal_3d(&sa,&sb,8*cfg->target_tolerance_m,&r.response_normal_from_a_to_b,&r.support_gap_m);
  }
  /* Cast witness points are public world-coordinate data, even though the
   * calculation above uses local coordinates. Failure/initial placeholder
   * witnesses are not presented as validated response data. */
  if(r.kind==BALL_COLLISION_CONVEX_CAST_3D_HIT) {
    r.future_cast.earliest_cast.witness_point_a_m=ball_collision_geometry_vec3_add(r.future_cast.earliest_cast.witness_point_a_m,origin);
    r.future_cast.earliest_cast.witness_point_b_m=ball_collision_geometry_vec3_add(r.future_cast.earliest_cast.witness_point_b_m,origin);
  }
  *out=r;return true;
}
