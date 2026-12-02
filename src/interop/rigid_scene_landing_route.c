#include "interop/rigid_scene_landing.h"
#include "interop/rigid_scene_contact_advance.h"
#include "interop/rigid_scene_support_geometry.h"
#include "interop/rigid_scene_sweep_response.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
static double dot(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_dot(a,b);}
static BallCollisionVec3 mul(BallCollisionVec3 a,double x){return ball_collision_geometry_vec3_scale(a,x);}
static double norm(BallCollisionVec3 a){return hypot(hypot(a.x,a.y),a.z);}
static bool decline(bool claimed,bool *handled){*handled=claimed;return !claimed;}
bool ball_rigid_scene_landing_route(const BallRigidSceneRuntime *s,
 BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
 BallRigidSceneGravityContactState *state,bool *handled,const char **error){
 *handled=false;if(w->body_count!=3)return true;
 /* Unrelated triples retain their original route. Once this staged profile
  * owns the motion, failed identity/admission must refuse instead of fallback. */
 bool claimed=state->sliding_edge.active||state->landing.active;
 *handled=claimed;*error="landing_receiver_profile_refused";
 size_t mi=3,st[2],ns=0;
 for(size_t i=0;i<3;i++)if(w->bodies[i]->body.is_static){if(ns==2)return decline(claimed,handled);st[ns++]=i;}else{if(mi!=3)return decline(claimed,handled);mi=i;}
 if(mi==3||ns!=2)return decline(claimed,handled);
 BallRigidBody3D *body=&w->bodies[mi]->body;
 BallCollisionVec3 g={s->contract.gravity_mps2[0],s->contract.gravity_mps2[1],s->contract.gravity_mps2[2]};
 double gn=norm(g);if(gn<=0)return decline(claimed,handled);
 BallCollisionVec3 up=mul(g,-1/gn),u;
 if(state->sliding_edge.active)u=state->sliding_edge.tangent;
 else{u=ball_collision_geometry_vec3_sub(body->velocity_mps,mul(up,dot(body->velocity_mps,up)));double speed=norm(u);if(speed<=0)return decline(claimed,handled);u=mul(u,1/speed);}
 BallCollisionVec3 axis=ball_collision_geometry_vec3_cross(up,u),axes[3]={u,axis,up};
 double lo[2][3],hi[2][3];
 for(size_t j=0;j<2;j++){
  BallRigidBody3D *b=&w->bodies[st[j]]->body;
  if(norm(b->velocity_mps)!=0||norm(b->angular_velocity_radps)!=0||
     !ball_rigid_scene_support_box(w->bodies[st[j]],axes,lo[j],hi[j]))return decline(claimed,handled);
 }
 size_t d=hi[0][2]>hi[1][2]?0:1,r=1-d;
 if(hi[r][2]>=lo[d][2]-1e-12||lo[r][0]<hi[d][0]-1e-12)return decline(claimed,handled);
 BallRigid3DCompoundBody reference=*w->bodies[mi];
 if(state->sliding_edge.active)reference.body.orientation=state->sliding_edge.orientation;
 double blo[3],bhi[3];if(!ball_rigid_scene_support_box(&reference,axes,blo,bhi))return decline(claimed,handled);
 *handled=true;
 if(blo[1]<lo[r][1]+1e-12||bhi[1]>hi[r][1]-1e-12)return false;
 for(size_t i=0;i<s->contract.binding_count;i++)if(s->contract.bindings[i].rolling_resistance_length_m||s->contract.bindings[i].torsional_resistance_length_m)return false;
 BallRigidSceneLandingReceiver receiver={.moving=mi,.donor=st[d],.receiver=st[r],.friction=sqrt(body->material.friction*w->bodies[st[r]]->body.material.friction)};
 memcpy(receiver.low,lo[r],sizeof(receiver.low));memcpy(receiver.high,hi[r],sizeof(receiver.high));
 if(state->sliding_edge.active&&state->sliding_edge.fixed_id!=w->bodies[st[d]]->body.id)return false;
 if(state->sliding_edge.detached)return ball_rigid_scene_landing_advance(s,w,dt,tick,state,&receiver,error);
 /* The excluded receiver must be beyond the ENTIRE existing per-tick point
  * travel budget. Thus the original pair path, including its departure tick,
  * cannot touch it. This is a separation proof, not a nearest-pair heuristic. */
 double gap;if(!ball_rigid_scene_sweep_plane_gap(w->bodies[st[r]],w->bodies[mi],up,&gap)||gap<=s->displacement_limit_m+1e-12){*error="landing_receiver_isolation_refused";return false;}
 BallRigid3DCompoundConstraintWorld *pair=malloc(sizeof(*pair));if(!pair)return false;*pair=*w;pair->body_count=0;
 for(size_t i=0;i<3;i++)if(i!=st[r])pair->bodies[pair->body_count++]=w->bodies[i];
 bool ok=ball_rigid_scene_partitioned_advance(s,pair,dt,tick,state,error);
 if(ok){w->last_result=pair->last_result;memcpy(w->manifold_caches,pair->manifold_caches,sizeof(w->manifold_caches));w->frame_initialized=pair->frame_initialized;w->current_frame=pair->current_frame;}
 free(pair);return ok;
}
