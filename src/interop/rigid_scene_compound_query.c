#include "interop/rigid_scene_compound_query.h"
#include "physics/collision3d/collision_convex_broadphase_3d.h"
#include "physics/rigid3d/rigid_compound_body_validated_3d.h"
#include "interop/rigid_scene_compound_query_validated.h"
#include "physics/rigid3d/rigid_compound_queries_validated_3d.h"
#include <math.h>
#include <stdlib.h>
#include "physics/rigid3d/rigid_static_surface_pair_3d.h"
bool ball_rigid_scene_body_bounds(const BallRigid3DCompoundBody *b,
                                  double padding, BallCollisionAabb3D *out) {
  if (!b || !b->compound || !out || !b->compound->child_count)
    return false;
  if(b->static_surface)return ball_rigid3d_compound_body_broad_bounds(b,padding,out);
  if (!ball_rigid3d_compound_body_validate(b)) return false;
  BallCollisionAabb3D bounds;
  for (size_t i = 0; i < b->compound->child_count; ++i) {
    BallGjkShape3D shape;
    BallCollisionAabb3D part;
    if (!ball_rigid3d_compound_body_child_shape_after_validation(b, i, &shape) ||
        !ball_collision_convex_broadphase_3d_shape_aabb(&shape, padding, &part))
      return false;
    if (i == 0)
      bounds = part;
    else {
      bounds.min_m.x = fmin(bounds.min_m.x, part.min_m.x);
      bounds.max_m.x = fmax(bounds.max_m.x, part.max_m.x);
      bounds.min_m.y = fmin(bounds.min_m.y, part.min_m.y);
      bounds.max_m.y = fmax(bounds.max_m.y, part.max_m.y);
      bounds.min_m.z = fmin(bounds.min_m.z, part.min_m.z);
      bounds.max_m.z = fmax(bounds.max_m.z, part.max_m.z);
    }
  }
  *out = bounds;
  return true;
}
bool ball_rigid_scene_pair_penetration_after_validation(const BallRigid3DCompoundBody *a,
                                       const BallRigid3DCompoundBody *b,
                                       BallConvexPenetrationResult3D *out) {
  if (!a || !b || !out || !a->compound || !b->compound)
    return false;
  if(a->static_surface||b->static_surface){
    BallRigidCompoundCandidateSet3D c;BallRigidCompoundContactSet3D contacts;
    if(!ball_rigid3d_static_surface_candidates_after_validation(a,b,1e-8,&c)||!ball_rigid3d_static_surface_contacts_after_validation(a,b,&c,&contacts)||contacts.capacity_pressure)return false;
    *out=(BallConvexPenetrationResult3D){.kind=BALL_CONVEX_PENETRATION_3D_SEPARATED};
    for(size_t i=0;i<contacts.contact_count;i++)if(contacts.contacts[i].penetration_depth_m>out->penetration_depth_m){out->kind=BALL_CONVEX_PENETRATION_3D_OVERLAP;out->penetration_depth_m=contacts.contacts[i].penetration_depth_m;}
    return true;
  }
  BallCollisionAabb3D ba,bb;
  if(!ball_rigid3d_compound_body_broad_bounds(a,0,&ba)||!ball_rigid3d_compound_body_broad_bounds(b,0,&bb))return false;
  if(!ball_collision_convex_broadphase_3d_aabb_overlap(&ba,&bb)){
    *out=(BallConvexPenetrationResult3D){.kind=BALL_CONVEX_PENETRATION_3D_SEPARATED};return true;
  }
  size_t na=a->compound->child_count, nb=b->compound->child_count;
  if(!na||!nb||na>BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN||
      nb>BALL_COLLISION_COMPOUND_3D_MAX_CHILDREN)return false;
  typedef struct PosedChild {BallGjkShape3D shape;BallCollisionAabb3D bounds;} PosedChild;
  PosedChild *parts=calloc(na+nb,sizeof(*parts));if(!parts)return false;
  bool ok=false;
  /* This entire batch is read-only. Retain every original shape/AABB check,
   * once per posed child rather than once per occurrence in the pair product.
   * Nothing survives return, so a later source/pose mutation is revalidated. */
  for(size_t side=0;side<2;side++) {
    const BallRigid3DCompoundBody *body=side?b:a;size_t offset=side?na:0;
    for(size_t i=0;i<body->compound->child_count;i++)
      if(!ball_rigid3d_compound_body_child_shape_after_validation(body,i,&parts[offset+i].shape)||
         !ball_collision_convex_broadphase_3d_shape_aabb(&parts[offset+i].shape,0,&parts[offset+i].bounds))goto done;
  }
  BallConvexPenetrationResult3D deepest = {.kind=BALL_CONVEX_PENETRATION_3D_SEPARATED};
  for(size_t i=0;i<na;i++)for(size_t j=0;j<nb;j++) {
    if(!ball_collision_convex_broadphase_3d_aabb_overlap(&parts[i].bounds,&parts[na+j].bounds))continue;
    BallConvexPenetrationResult3D p;
    if(!ball_convex_penetration_3d(&parts[i].shape,&parts[na+j].shape,0,&p)||
       p.kind==BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT)goto done;
    if(p.kind==BALL_CONVEX_PENETRATION_3D_OVERLAP&&
       (deepest.kind!=BALL_CONVEX_PENETRATION_3D_OVERLAP||p.penetration_depth_m>deepest.penetration_depth_m))deepest=p;
  }
  ok=true;
done:
  free(parts);if(!ok)return false;
  *out = deepest;
  return true;
}

bool ball_rigid_scene_candidate_work_admit(
    const BallRigid3DCompoundConstraintWorld *w, double motion_padding_m,
    double contact_padding_m, const char **error) {
    if (!w || w->body_count > BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES) {
        if (error) *error = "native_candidate_state";
        return false;
    }
    double motion[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
    for (size_t i = 0; i < w->body_count; ++i) motion[i] = motion_padding_m;
    BallRigidCompoundCandidateWork3D work;
    bool ok = ball_rigid3d_compound_candidate_work_3d(w->bodies, w->body_count,
        motion, contact_padding_m, BALL_RIGID3D_COMPOUND_WORLD_MAX_PAIRS, &work);
    if (!ok && error) *error = work.capacity_pressure ?
        "native_child_pair_budget" : "native_candidate_state";
    return ok;
}

bool ball_rigid_scene_pair_penetration(const BallRigid3DCompoundBody*a,
 const BallRigid3DCompoundBody*b,BallConvexPenetrationResult3D*out){
 if(!out||!ball_rigid3d_compound_body_validate(a)||!ball_rigid3d_compound_body_validate(b))return false;
 return ball_rigid_scene_pair_penetration_after_validation(a,b,out);
}
