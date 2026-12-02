#include "interop/rigid_scene_angular_support.h"
#include "interop/rigid_scene_contact_advance.h"
#include "interop/rigid_scene_compound_query.h"
#include "interop/rigid_scene_support_geometry.h"
#include <math.h>
#include <string.h>
static BallCollisionVec3 add(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_add(a,b);}
static BallCollisionVec3 sub(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_sub(a,b);}
static BallCollisionVec3 mul(BallCollisionVec3 a,double k){return ball_collision_geometry_vec3_scale(a,k);}
static double dot(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_dot(a,b);}
static double len(BallCollisionVec3 a){return sqrt(dot(a,a));}
static BallCollisionVec3 cross(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_cross(a,b);}
static BallCollisionQuat3D qm(BallCollisionQuat3D a,BallCollisionQuat3D b){
 return (BallCollisionQuat3D){a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
 a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};}
static BallCollisionVec3 rotate(BallCollisionQuat3D q,BallCollisionVec3 v){
 BallCollisionVec3 u={q.x,q.y,q.z},t=mul(cross(u,v),2);return add(v,add(mul(t,q.w),cross(u,t)));}
static BallCollisionVec3 offset(const BallRigidSceneAngularSupport *a,double angle){
 double x=dot(a->offset,a->tangent),z=dot(a->offset,a->up);
 return add(mul(a->tangent,x*cos(angle)+z*sin(angle)),mul(a->up,z*cos(angle)-x*sin(angle)));}
static void pose(const BallRigidSceneAngularSupport *a,BallRigidBody3D *b){
 BallCollisionQuat3D q={cos(a->theta/2),a->axis.x*sin(a->theta/2),a->axis.y*sin(a->theta/2),a->axis.z*sin(a->theta/2)};
 b->orientation=qm(q,a->orientation);b->angular_velocity_radps=mul(a->axis,a->omega);
 if(a->mode==1){BallCollisionVec3 r=offset(a,a->theta);b->position_m=add(a->pivot,r);b->velocity_mps=mul(cross(a->axis,r),a->omega);}
 else {b->position_m=a->pivot;b->velocity_mps=(BallCollisionVec3){0};}
}
/* Positive tipping branch, with a resisting rolling couple ell*N. N depends
 * on angular acceleration, hence the denominator includes the same couple.
 * This is the continuous limit of the existing length-times-normal-load law. */
static void derivative(const BallRigidSceneAngularSupport *a,const double y[7],double out[7]){
 BallCollisionVec3 r=offset(a,y[0]);double x=dot(r,a->tangent),z=dot(r,a->up);
 double d=dot(a->offset,a->tangent),h=dot(a->offset,a->up);
 double alpha=a->mass*(a->gravity*x-a->resistance*(a->gravity*cos(y[0])-y[1]*y[1]*h))/(a->inertia-a->resistance*a->mass*d);
 double normal=a->mass*(a->gravity*cos(y[0])-alpha*d-y[1]*y[1]*h);
 double vertical=a->mass*(a->gravity-alpha*x-y[1]*y[1]*z);
 out[0]=y[1];out[1]=alpha;out[2]=a->resistance*normal*y[1];
 out[3]=a->mass*(alpha*z-y[1]*y[1]*x);out[4]=vertical;out[6]=normal;out[5]=a->mass*a->gravity*x-a->resistance*normal;
}
static bool enter(const BallRigidSceneRuntime *s,BallRigid3DCompoundConstraintWorld *w,BallRigidSceneAngularSupport *a){
 if(w->body_count!=2||w->bodies[0]->body.is_static==w->bodies[1]->body.is_static)return false;
 size_t mi=w->bodies[0]->body.is_static?1:0,fi=1-mi;
 BallRigidBody3D *b=&w->bodies[mi]->body,*f=&w->bodies[fi]->body;
 BallCollisionVec3 g={s->contract.gravity_mps2[0],s->contract.gravity_mps2[1],s->contract.gravity_mps2[2]};double gravity=len(g);
 if(gravity<=0||len(b->velocity_mps)!=0||len(f->velocity_mps)||len(f->angular_velocity_radps))return false;
 BallCollisionVec3 up=mul(g,-1/gravity),u=sub(sub(b->position_m,f->position_m),mul(up,dot(sub(b->position_m,f->position_m),up)));
 size_t bi=ball_rigid_scene_owner_index(s,b->id),fj=ball_rigid_scene_owner_index(s,f->id);
 if(bi>=s->body_count||fj>=s->body_count)return false;
 const CoreSceneRigidBinding *bm=&s->contract.bindings[s->binding_indices[bi]],*fm=&s->contract.bindings[s->binding_indices[fj]];
 double roll=fmax(bm->rolling_resistance_length_m,fm->rolling_resistance_length_m),torsion=fmax(bm->torsional_resistance_length_m,fm->torsional_resistance_length_m);
 bool yaw=torsion>0&&len(cross(b->angular_velocity_radps,up))==0&&len(b->angular_velocity_radps)>0;
 if(yaw){
  /* Any horizontal principal axis is sufficient for the box recognition. */
  BallCollisionVec3 candidates[3]={{1,0,0},{0,1,0},{0,0,1}};u=(BallCollisionVec3){0};
  for(int i=0;i<3;i++){BallCollisionVec3 v=rotate(b->orientation,candidates[i]);if(fabs(dot(v,up))<1e-12){u=v;break;}}
 }else if(len(b->angular_velocity_radps)!=0||len(u)<=1e-12)return false;
 if(len(u)<=1e-12)return false;u=mul(u,1/len(u));BallCollisionVec3 axis=cross(up,u),axes[3]={u,axis,up};
 double blo[3],bhi[3],flo[3],fhi[3];if(!ball_rigid_scene_support_box(w->bodies[mi],axes,blo,bhi)||!ball_rigid_scene_support_box(w->bodies[fi],axes,flo,fhi))return false;
 if(fabs(blo[2]-fhi[2])>1e-12)return false;
 double h=dot(b->position_m,up)-blo[2];if(h<=0)return false;
 *a=(BallRigidSceneAngularSupport){.moving_id=b->id,.fixed_id=f->id,.up=up,.tangent=u,.axis=axis,.orientation=b->orientation,
 .mass=b->mass_kg,.gravity=gravity,.friction=sqrt(b->material.friction*f->material.friction)};
 if(yaw){
  if(a->friction!=0)return false;
  double rad=hypot((bhi[0]-blo[0])/2,(bhi[1]-blo[1])/2);
  for(int j=0;j<2;j++)if(dot(b->position_m,axes[j])-rad<=flo[j]+1e-12||dot(b->position_m,axes[j])+rad>=fhi[j]-1e-12)return false;
  a->mode=2;a->axis=up;a->omega=dot(b->angular_velocity_radps,up);a->resistance=torsion;a->inertia=ball_rigid_scene_support_inertia(b,up);a->pivot=b->position_m;
 }else{
  double d=dot(b->position_m,u)-fhi[0];
  if(d<=roll+1e-12||d>=(bhi[0]-blo[0])/2-1e-12||blo[1]<flo[1]-1e-12||bhi[1]>fhi[1]+1e-12)return false;
  a->mode=1;a->offset=add(mul(u,d),mul(up,h));a->pivot=sub(b->position_m,a->offset);a->resistance=roll;
  a->inertia=ball_rigid_scene_support_inertia(b,axis);if(a->inertia<=0)return false;a->inertia+=b->mass_kg*(d*d+h*h);
 }
 if(a->inertia<=0){a->mode=0;return false;}
 a->initial_energy=.5*a->inertia*a->omega*a->omega+(a->mode==1?a->mass*gravity*h:0);
 a->reference_energy=fmax(.5*a->inertia*a->omega*a->omega,a->mass*gravity*len(a->offset));return true;
}
bool ball_rigid_scene_angular_support(const BallRigidSceneRuntime *s,BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
 BallRigidSceneGravityContactState *state,bool *handled,const char **error){
 *handled=false;BallRigidSceneAngularSupport a=state->angular;
 if(!a.mode){if(state->active||!enter(s,w,&a))return true;}
 *handled=true;*error="angular_support_state_refused";
 size_t mi=0,fi=0;while(mi<w->body_count&&w->bodies[mi]->body.id!=a.moving_id)mi++;
 while(fi<w->body_count&&w->bodies[fi]->body.id!=a.fixed_id)fi++;
 if(mi>=w->body_count||fi>=w->body_count||mi==fi)return false;
 BallRigidBody3D *b=&w->bodies[mi]->body,before=*b,expected=*b;pose(&a,&expected);
 if(len(sub(b->position_m,expected.position_m))>1e-12||len(sub(b->velocity_mps,expected.velocity_mps))>1e-12||len(sub(b->angular_velocity_radps,expected.angular_velocity_radps))>1e-12||
 fabs(b->orientation.w-expected.orientation.w)+fabs(b->orientation.x-expected.orientation.x)+fabs(b->orientation.y-expected.orientation.y)+fabs(b->orientation.z-expected.orientation.z)>1e-12)return false;
 size_t owner=ball_rigid_scene_owner_index(s,b->id);if(owner>=s->body_count)return false;
 double radius=s->radius_m[owner],speed=len(b->velocity_mps)+len(b->angular_velocity_radps)*radius;
 *error="discrete_displacement_budget";if((speed+a.gravity*dt)*dt>s->displacement_limit_m)return false;
 BallCollisionAabb3D bounds,after;if(!ball_rigid_scene_body_bounds(w->bodies[mi],s->displacement_limit_m,&bounds))return false;
 double normal=a.mass*a.gravity*dt;
 if(a.mode==1){
  /* Whole-interval enclosure: positive angular acceleration bounds omega and
   * angle; |r| is constant. This bounds reaction and the full friction cone,
   * not just endpoint samples. The box's inboard bottom remains above the
   * platform for 0 <= theta < pi/2, with all below-plane points outboard. */
  double r=len(a.offset),den=a.inertia-a.resistance*a.mass*r;
  *error="support_edge_interval_refused";if(den<=0||a.theta<0||a.omega<0)return false;
  double alpha_max=a.mass*(a.gravity*r+a.resistance*(a.gravity+pow(a.omega+1,2)*r))/den;
  /* Explicit certified angular-speed domain; keep the bound independent of
   * the numerical trajectory and refuse before leaving it. */
  double omega_max=a.omega+alpha_max*dt;
  if(omega_max>1||a.theta+a.omega*dt+.5*alpha_max*dt*dt>.2)return false;
  double acceleration=alpha_max*r+omega_max*omega_max*r;
  double normal_min=a.mass*(a.gravity-acceleration);
  double angle_max=a.theta+a.omega*dt+.5*alpha_max*dt*dt;
  double tangent_max=a.mass*acceleration+a.mass*(a.gravity+acceleration)*sin(angle_max);
  double contact_min=normal_min*cos(angle_max)-a.mass*acceleration*sin(angle_max);
  if(contact_min<=0||tangent_max>a.friction*contact_min)return false;
  double lower_x=dot(a.offset,a.tangent)*cos(.2),min_drive=a.gravity*lower_x-a.resistance*(a.gravity+omega_max*omega_max*r);
  if(min_drive<=0)return false;
  if((speed+(alpha_max*(r+radius)+omega_max*omega_max*r)*dt)*dt>s->displacement_limit_m)return false;
  double y[7]={a.theta,a.omega,a.dissipated_energy,0,0,0,0},h=dt/16;
  for(int step=0;step<16;step++){
   double k[4][7],v[7];derivative(&a,y,k[0]);for(int j=0;j<7;j++)v[j]=y[j]+h*k[0][j]/2;
   derivative(&a,v,k[1]);for(int j=0;j<7;j++)v[j]=y[j]+h*k[1][j]/2;
   derivative(&a,v,k[2]);for(int j=0;j<7;j++)v[j]=y[j]+h*k[2][j];derivative(&a,v,k[3]);
   for(int j=0;j<7;j++)y[j]+=h*(k[0][j]+2*k[1][j]+2*k[2][j]+k[3][j])/6;
  }
  if(y[0]<a.theta||y[0]>.2||y[1]<a.omega||y[1]>omega_max||y[2]<a.dissipated_energy)return false;
  a.theta=y[0];a.omega=y[1];a.dissipated_energy=y[2];pose(&a,b);
  normal=y[6];
  BallCollisionVec3 impulse=add(mul(a.tangent,y[3]),mul(a.up,y[4]-a.mass*a.gravity*dt));
  *error="angular_support_momentum_refused";
  if(len(sub(mul(sub(b->velocity_mps,before.velocity_mps),a.mass),impulse))>1e-8||
     fabs(a.inertia*(a.omega-dot(before.angular_velocity_radps,a.axis))-y[5])>1e-8)return false;
 }else{
  double decel=a.resistance*a.mass*a.gravity/a.inertia,stop=fabs(a.omega)/decel,time=fmin(dt,stop),sign=a.omega>=0?1:-1;
  double old=a.omega;a.theta+=old*time-.5*sign*decel*time*time;
  /* Exact event at zero angular speed. No endpoint clamping or minimum time. */
  a.omega=time==stop?0:old-sign*decel*time;a.dissipated_energy+=.5*a.inertia*(old*old-a.omega*a.omega);pose(&a,b);
 }
 double energy=.5*a.inertia*a.omega*a.omega+(a.mode==1?a.mass*a.gravity*dot(offset(&a,a.theta),a.up):0);
 *error="angular_support_energy_refused";
 if(!isfinite(energy)||fabs(energy+a.dissipated_energy-a.initial_energy)>.001*a.reference_energy)return false;
 *error="contact_partition_envelope";
 if(!ball_rigid_scene_body_bounds(w->bodies[mi],0,&after)||after.min_m.x<bounds.min_m.x-1e-12||after.min_m.y<bounds.min_m.y-1e-12||after.min_m.z<bounds.min_m.z-1e-12||after.max_m.x>bounds.max_m.x+1e-12||after.max_m.y>bounds.max_m.y+1e-12||after.max_m.z>bounds.max_m.z+1e-12)return false;
 memset(&w->last_result,0,sizeof(w->last_result));w->last_result.frame=tick;
 w->last_result.tested_body_pairs=1;w->last_result.constraints_solved=1;w->last_result.solved_impulse_kg_mps=normal;
 BallRigid3DCompoundWorldConstraintResult *c=&w->last_result.constraints[0];c->body_a_id=a.fixed_id;c->body_b_id=a.moving_id;
 if(c->body_a_id>c->body_b_id){c->body_a_id=a.moving_id;c->body_b_id=a.fixed_id;}
 c->normal_load_impulse_kg_mps=normal;c->solver.solved_impulse_kg_mps=normal;BallCollisionVec3 contact_normal=a.mode==1?add(mul(a.up,cos(a.theta)),mul(a.tangent,sin(a.theta))):a.up;
 c->manifold.normal_from_a_to_b=mul(contact_normal,c->body_a_id==a.fixed_id?1:-1);c->manifold.point_count=1;c->manifold.points[0].point_m=a.pivot;
 c->solver.solved_tangent_impulse_kg_mps=a.mass*fabs(dot(sub(b->velocity_mps,before.velocity_mps),a.tangent));w->last_result.solved_tangent_impulse_kg_mps=c->solver.solved_tangent_impulse_kg_mps;
 state->angular=a;w->current_frame=tick;w->frame_initialized=true;return true;
}
