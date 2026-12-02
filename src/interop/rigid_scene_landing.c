#include "interop/rigid_scene_landing.h"
#include "interop/rigid_scene_contact_advance.h"
#include "interop/rigid_scene_edge_departure.h"
#include "interop/rigid_scene_compound_query.h"
#include "interop/rigid_scene_support_geometry.h"
#include <math.h>
#include <string.h>
static BallCollisionVec3 add(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_add(a,b);}
static BallCollisionVec3 sub(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_sub(a,b);}
static BallCollisionVec3 mul(BallCollisionVec3 a,double k){return ball_collision_geometry_vec3_scale(a,k);}
static double dot(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_dot(a,b);}
static double norm(BallCollisionVec3 a){return hypot(hypot(a.x,a.y),a.z);}
static BallCollisionQuat3D orientation(const BallRigidSceneSlidingEdgeState *a,double theta){
 double t=sin(theta/2);BallCollisionQuat3D p={cos(theta/2),a->axis.x*t,a->axis.y*t,a->axis.z*t},q=a->orientation;
 return (BallCollisionQuat3D){p.w*q.w-p.x*q.x-p.y*q.y-p.z*q.z,p.w*q.x+p.x*q.w+p.y*q.z-p.z*q.y,p.w*q.y-p.x*q.z+p.y*q.w+p.z*q.x,p.w*q.z+p.x*q.y-p.y*q.x+p.z*q.w};
}
static double kinetic(const BallRigidSceneSlidingEdgeState *a,BallCollisionVec3 v,double omega){return .5*(a->mass*dot(v,v)+a->inertia*omega*omega);}
/* Gap of the lowest (leading) source edge above the receiver in retained
 * ballistic coordinates. No sampled collision geometry or pose projection. */
static double flight_gap(const BallRigidSceneSlidingEdgeState *a,double floor,double time){
 double cs=cos(a->theta),sn=sin(a->theta),z=(a->height-a->x*sn)/cs;
 double vz=(((-a->x+a->height*sn)/cs)*a->omega-a->vx*sn)/cs;
 double theta=a->theta+a->omega*time;
 return z+vz*time-.5*a->gravity*time*time-a->half_width*sin(theta)-a->height*cos(theta)-floor;
}
static void pose(const BallRigidSceneSlidingEdgeState *a,double floor,const double y[9],BallCollisionVec3 *p,BallCollisionVec3 *v){
 double r=a->half_width*cos(y[2])-a->height*sin(y[2]),l=a->half_width*sin(y[2])+a->height*cos(y[2]);
 *p=add(a->pivot,add(mul(a->tangent,y[0]),mul(a->up,floor+l)));*v=add(mul(a->tangent,y[1]),mul(a->up,r*y[3]));
}
bool ball_rigid_scene_landing_advance(const BallRigidSceneRuntime *s,
 BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
 BallRigidSceneGravityContactState *state,const BallRigidSceneLandingReceiver *receiver,const char **error){
 BallRigidSceneSlidingEdgeState a=state->sliding_edge;BallRigidSceneLandingState landing=state->landing;
 BallRigidBody3D *b=&w->bodies[receiver->moving]->body,before=*b,*fixed=&w->bodies[receiver->receiver]->body;
 *error="landing_state_refused";if(!a.active||!a.detached||b->id!=a.moving_id||fixed->material.restitution!=0||b->material.restitution!=0)return false;
 size_t owner=ball_rigid_scene_owner_index(s,b->id);if(owner==s->body_count)return false;double radius=s->radius_m[owner];
 double floor=receiver->high[2]-dot(a.pivot,a.up),mu=receiver->friction;
 BallCollisionVec3 g=mul(a.up,-a.gravity),p,v;double ignored,theta;
 double y[9]={0};
 if(landing.active){
  if(landing.receiver_id!=fixed->id)return false;y[0]=landing.x;y[1]=landing.vx;y[2]=landing.theta;y[3]=landing.omega;
  pose(&a,floor,y,&p,&v);theta=landing.theta;
 }else{
  if(!ball_rigid_scene_edge_flight(&a,0,radius,&p,&v,&ignored))return false;theta=a.theta+a.omega*a.flight_time;
 }
 BallCollisionQuat3D q=orientation(&a,theta);
 if(norm(sub(before.position_m,p))>1e-12||norm(sub(before.velocity_mps,v))>1e-12||norm(sub(before.angular_velocity_radps,mul(a.axis,landing.active?landing.omega:a.omega)))>1e-12||
 fabs(q.w-before.orientation.w)+fabs(q.x-before.orientation.x)+fabs(q.y-before.orientation.y)+fabs(q.z-before.orientation.z)>1e-12)return false;
 *error="discrete_displacement_budget";if(norm(add(before.velocity_mps,mul(g,dt)))*dt>s->displacement_limit_m)return false;
 BallCollisionAabb3D envelope,after;if(!ball_rigid_scene_body_bounds(w->bodies[receiver->moving],s->displacement_limit_m,&envelope))return false;
 double flight=0,remaining=dt,used=0,loss=0;
 if(!landing.active){
  *error="landing_flight_interval_refused";
  /* The gap is strictly decreasing over [0,.2]: vz<0, omega>=0, and the
   * leading-edge arm r is positive there. Therefore there is one first root. */
  double rmin=a.half_width*cos(.2)-a.height*sin(.2);
  if(rmin<=0||dot(v,a.up)>=0||flight_gap(&a,floor,a.flight_time)<=0)return false;
  double limit=a.omega>0?fmin(dt,(.2-theta)/a.omega):dt;if(limit<0)return false;
  bool hit=flight_gap(&a,floor,a.flight_time+limit)<=0;
  if(!hit){if(limit<dt)return false;flight=dt;remaining=0;}
  else{
   double lo=0,hi=limit;for(int i=0;i<64;i++){double mid=(lo+hi)/2;if(flight_gap(&a,floor,a.flight_time+mid)>0)lo=mid;else hi=mid;}
   flight=(lo+hi)/2;remaining=dt-flight;
  }
  if(!ball_rigid_scene_edge_flight(&a,flight,radius,&p,&v,&used))return false;
  double oldx=dot(sub(before.position_m,a.pivot),a.tangent);y[7]=a.mass*a.gravity*(oldx*flight+.5*a.vx*flight*flight);
  if(hit){
   *error="landing_impact_refused";theta=a.theta+a.omega*a.flight_time;
   double x=dot(sub(p,a.pivot),a.tangent),r=a.half_width*cos(theta)-a.height*sin(theta),l=a.half_width*sin(theta)+a.height*cos(theta);
   if(fabs(flight_gap(&a,floor,a.flight_time))>1e-12||dot(a.pivot,a.tangent)+x-a.half_width-a.height<=receiver->low[0]+1e-12||dot(a.pivot,a.tangent)+x+a.half_width+a.height>=receiver->high[0]-1e-12)return false;
   double vn=dot(v,a.up)-r*a.omega,den=1/a.mass+r*(r-mu*l)/a.inertia;
   if(vn>=0||den<=0)return false;double jn=-vn/den,jt=-mu*jn;
   BallCollisionVec3 afterv=add(v,add(mul(a.tangent,jt/a.mass),mul(a.up,jn/a.mass)));
   double omega=a.omega+jn*(mu*l-r)/a.inertia;
   if(jn<=0||omega>=0||dot(afterv,a.tangent)-l*omega<=0||fabs(dot(afterv,a.up)-r*omega)>1e-12)return false;
   double beforeK=kinetic(&a,v,a.omega),afterK=kinetic(&a,afterv,omega);loss=beforeK-afterK;
   double impulse_work=.5*(jt*(dot(v,a.tangent)-l*a.omega+dot(afterv,a.tangent)-l*omega)+jn*(vn+dot(afterv,a.up)-r*omega));
   if(loss<0||fabs(afterK-beforeK-impulse_work)>1e-8)return false;
   y[0]=x;y[1]=dot(afterv,a.tangent);y[2]=theta;y[3]=omega;y[5]=jt;y[6]=jn;y[8]=jn;y[7]+=floor*jt-(x+r)*jn;
   landing=(BallRigidSceneLandingState){.active=true,.receiver_id=fixed->id,.tick=tick,.time=(tick-1)*dt+flight};
  }
 }
 if(landing.active){
  if(!ball_rigid_scene_receiver_face(&a,receiver,mu,floor,y,remaining,flight,dt,tick,radius,&landing,&used,error))return false;
  pose(&a,floor,y,&p,&v);theta=y[2];landing.x=y[0];landing.vx=y[1];landing.theta=y[2];landing.omega=y[3];
 }else theta=a.theta+a.omega*a.flight_time;
 if(used>s->displacement_limit_m){*error="discrete_displacement_budget";return false;}
 b->position_m=p;b->velocity_mps=v;b->angular_velocity_radps=mul(a.axis,landing.active?y[3]:a.omega);b->orientation=orientation(&a,theta);
 *error="landing_physics_refused";
 double work=state->cumulative_work_J+a.mass*dot(g,sub(p,before.position_m))-loss-y[4];
 double oldx=dot(sub(before.position_m,a.pivot),a.tangent),oldz=dot(sub(before.position_m,a.pivot),a.up),newx=dot(sub(p,a.pivot),a.tangent),newz=dot(sub(p,a.pivot),a.up);
 double oldL=a.mass*(oldz*dot(before.velocity_mps,a.tangent)-oldx*dot(before.velocity_mps,a.up))+a.inertia*dot(before.angular_velocity_radps,a.axis);
 double newL=a.mass*(newz*dot(v,a.tangent)-newx*dot(v,a.up))+a.inertia*dot(b->angular_velocity_radps,a.axis);
 BallCollisionVec3 impulse=add(mul(a.tangent,y[5]),mul(a.up,y[6]-a.mass*a.gravity*dt));
 if(!isfinite(work)||y[4]<0||fabs(kinetic(&a,v,dot(b->angular_velocity_radps,a.axis))-state->initial_energy_J-work)>state->energy_reference_J*.001||norm(sub(mul(sub(v,before.velocity_mps),a.mass),impulse))>1e-8||fabs(newL-oldL-y[7])>1e-8)return false;
 *error="contact_partition_envelope";
 if(!ball_rigid_scene_body_bounds(w->bodies[receiver->moving],0,&after)||after.min_m.x<envelope.min_m.x-1e-12||after.min_m.y<envelope.min_m.y-1e-12||after.min_m.z<envelope.min_m.z-1e-12||after.max_m.x>envelope.max_m.x+1e-12||after.max_m.y>envelope.max_m.y+1e-12||after.max_m.z>envelope.max_m.z+1e-12)return false;
 memset(&w->last_result,0,sizeof(w->last_result));w->last_result.frame=tick;w->last_result.tested_body_pairs=2;
 if(landing.active){
  w->last_result.constraints_solved=1;w->last_result.solved_impulse_kg_mps=y[8];w->last_result.solved_tangent_impulse_kg_mps=mu*y[8];
  BallRigid3DCompoundWorldConstraintResult *c=&w->last_result.constraints[0];c->body_a_id=fixed->id;c->body_b_id=b->id;if(c->body_a_id>c->body_b_id){c->body_a_id=b->id;c->body_b_id=fixed->id;}
  c->normal_load_impulse_kg_mps=y[8];c->solver.solved_impulse_kg_mps=y[8];c->solver.solved_tangent_impulse_kg_mps=mu*y[8];c->manifold.normal_from_a_to_b=mul(a.up,c->body_a_id==fixed->id?1:-1);c->manifold.point_count=1;
  double arm=landing.flat?mu*a.height:a.half_width*cos(theta)-a.height*sin(theta);c->manifold.points[0].point_m=add(a.pivot,add(mul(a.tangent,y[0]+arm),mul(a.up,floor)));
 }
 state->sliding_edge=a;state->landing=landing;state->cumulative_work_J=work;w->current_frame=tick;w->frame_initialized=true;return true;
}
