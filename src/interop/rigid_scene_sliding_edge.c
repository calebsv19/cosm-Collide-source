#include "interop/rigid_scene_sliding_edge.h"
#include "interop/rigid_scene_edge_departure.h"
#include "interop/rigid_scene_support_geometry.h"
#include "interop/rigid_scene_contact_advance.h"
#include "interop/rigid_scene_compound_query.h"
#include <math.h>
#include <string.h>
static BallCollisionVec3 add(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_add(a,b);}
static BallCollisionVec3 sub(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_sub(a,b);}
static BallCollisionVec3 mul(BallCollisionVec3 a,double k){return ball_collision_geometry_vec3_scale(a,k);}
static double dot(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_dot(a,b);}
static double len(BallCollisionVec3 a){return hypot(hypot(a.x,a.y),a.z);}
static BallCollisionVec3 cross(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_cross(a,b);}
static BallCollisionQuat3D qm(BallCollisionQuat3D a,BallCollisionQuat3D b){return (BallCollisionQuat3D){a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};}
/* All interval arithmetic rounds outwards. The enclosure is for the complete
 * physical subinterval, not the four numerical integration sample points. */
typedef struct Interval {double lo,hi;} Interval;
static Interval iv(double lo,double hi){return (Interval){nextafter(lo,-INFINITY),nextafter(hi,INFINITY)};}
static Interval val(double x){return (Interval){x,x};}
static Interval plus(Interval a,Interval b){return iv(a.lo+b.lo,a.hi+b.hi);}
static Interval neg(Interval a){return (Interval){-a.hi,-a.lo};}
static Interval minus(Interval a,Interval b){return plus(a,neg(b));}
static Interval times(Interval a,Interval b){double v[4]={a.lo*b.lo,a.lo*b.hi,a.hi*b.lo,a.hi*b.hi};return iv(fmin(fmin(v[0],v[1]),fmin(v[2],v[3])),fmax(fmax(v[0],v[1]),fmax(v[2],v[3])));}
static Interval scale(Interval a,double k){return times(a,val(k));}
static Interval divide(Interval a,Interval b){if(b.lo<=0&&b.hi>=0)return (Interval){-INFINITY,INFINITY};return times(a,iv(1/b.hi,1/b.lo));}
static double bound(Interval a){return fmax(fabs(a.lo),fabs(a.hi));}
/* y = x, vx, theta, omega, friction loss, Ju, Jup, external angular impulse,
 *     positive face-normal impulse. The contact material coordinate xi moves.
 * Vnormal = xi*omega and slip = Vtangent - h*omega. */
static void derivative(const BallRigidSceneSlidingEdgeState *a,const double y[9],double f[9]){
 double c=cos(y[2]),s=sin(y[2]),xi=(-y[0]+a->height*s)/c;
 double vz=(xi*y[3]-y[1]*s)/c,slip=y[1]*c-vz*s-a->height*y[3];
 double normal=(a->gravity*c-y[3]*(2*slip+a->height*y[3]))/(1/a->mass+xi*(xi-a->friction*a->height)/a->inertia);
 double fx=normal*(s-a->friction*c),fz=normal*(c+a->friction*s);
 f[0]=y[1];f[1]=fx/a->mass;f[2]=y[3];f[3]=normal*(-xi+a->friction*a->height)/a->inertia;
 f[4]=a->friction*normal*slip;f[5]=fx;f[6]=fz;f[7]=a->mass*a->gravity*y[0];f[8]=normal;
}
static bool certify(const BallRigidSceneSlidingEdgeState *a,const double y[9],double dt,double radius,bool terminal,double *travel){
 double k=a->friction*a->height;
 Interval inverse_mass=divide(val(1),val(a->mass));
 double den=minus(inverse_mass,divide(times(val(k),val(k)),scale(val(a->inertia),4))).lo;
 if(den<=0||y[3]<0||y[2]<0||y[1]<=0)return false;
 double nmax=divide(val(a->gravity),val(den)).hi;
 double amax=divide(times(val(nmax),plus(val(1),val(a->friction))),val(a->mass)).hi;
 double alphamax=divide(times(val(nmax),plus(val(a->half_width),val(k))),val(a->inertia)).hi;
 double vmin=minus(val(y[1]),scale(val(amax),dt)).lo,vmax=plus(val(y[1]),scale(val(amax),dt)).hi;
 double wmax=plus(val(y[3]),scale(val(alphamax),dt)).hi,tmax=plus(val(y[2]),scale(val(wmax),dt)).hi;
 if(vmin<=0||tmax>.2)return false;
 Interval x=iv(y[0],plus(val(y[0]),scale(val(vmax),dt)).hi),v=iv(vmin,vmax),w=iv(y[3],wmax);
 /* Nonnegative theta/omega are invariants: xi' = -slip < 0 and xi starts
  * at mu*h, hence alpha >= 0 while the positive-slip branch is certified. */
 Interval sn=iv(sin(y[2]),sin(tmax)),cs=iv(cos(tmax),cos(y[2]));
 Interval xi=divide(minus(scale(sn,a->height),x),cs);
 xi.hi=fmin(xi.hi,k);
 if((!terminal&&xi.lo<=-a->half_width+1e-12)||xi.hi>=a->half_width-1e-12||xi.lo>xi.hi)return false;
 Interval vz=divide(minus(times(xi,w),times(v,sn)),cs);
 Interval slip=minus(minus(times(v,cs),times(vz,sn)),scale(w,a->height));
 if(slip.lo<=0)return false;
 /* On a terminal interval xi decreases strictly (xi'=-slip). The event
  * root bounds its physical domain; discard only the post-event enclosure. */
 if(terminal)xi.lo=fmax(xi.lo,-a->half_width);
 Interval denominator=plus(inverse_mass,divide(times(xi,minus(xi,val(k))),val(a->inertia)));
 if(denominator.lo<=0)return false;
 Interval normal=divide(minus(scale(cs,a->gravity),times(w,plus(scale(slip,2),scale(w,a->height)))),denominator);
 if(!isfinite(normal.hi)||normal.lo<=0)return false;
 *travel=nextafter(dt*(hypot(bound(v),bound(vz))+wmax*radius),INFINITY);
 return isfinite(*travel);
}
static void integrate(const BallRigidSceneSlidingEdgeState *a,const double y[9],double step,double out[9]){
 double f[4][9],z[9];derivative(a,y,f[0]);for(int j=0;j<9;j++)z[j]=y[j]+step*f[0][j]/2;
 derivative(a,z,f[1]);for(int j=0;j<9;j++)z[j]=y[j]+step*f[1][j]/2;
 derivative(a,z,f[2]);for(int j=0;j<9;j++)z[j]=y[j]+step*f[2][j];derivative(a,z,f[3]);
 for(int j=0;j<9;j++)out[j]=y[j]+step*(f[0][j]+2*f[1][j]+2*f[2][j]+f[3][j])/6;
}
static double material_coordinate(const BallRigidSceneSlidingEdgeState *a,const double y[9]){
 return (-y[0]+a->height*sin(y[2]))/cos(y[2]);
}
static void coordinates(const BallRigidSceneSlidingEdgeState *a,BallCollisionVec3 *position,BallCollisionVec3 *velocity){
 double c=cos(a->theta),s=sin(a->theta),xi=(-a->x+a->height*s)/c;
 double z=(a->height-a->x*s)/c,vz=(xi*a->omega-a->vx*s)/c;
 *position=add(a->pivot,add(mul(a->tangent,a->x),mul(a->up,z)));
 *velocity=add(mul(a->tangent,a->vx),mul(a->up,vz));
}
static double kinetic(const BallRigidSceneSlidingEdgeState *a,const BallRigidBody3D *b){return .5*(a->mass*dot(b->velocity_mps,b->velocity_mps)+a->inertia*dot(b->angular_velocity_radps,b->angular_velocity_radps));}
static bool enter(const BallRigidSceneRuntime *s,BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
 const BallRigidSceneGravityContactState *contact,BallRigidSceneSlidingEdgeState *a,double *flat){
 if(!contact->active||w->body_count!=2||w->bodies[0]->body.is_static==w->bodies[1]->body.is_static)return false;
 size_t mi=w->bodies[0]->body.is_static?1:0,fi=1-mi;BallRigidBody3D *b=&w->bodies[mi]->body,*fixed=&w->bodies[fi]->body;
 if(len(b->angular_velocity_radps)!=0||len(fixed->velocity_mps)!=0||len(fixed->angular_velocity_radps)!=0)return false;
 BallCollisionVec3 g={s->contract.gravity_mps2[0],s->contract.gravity_mps2[1],s->contract.gravity_mps2[2]};double gravity=len(g);
 if(gravity<=0)return false;BallCollisionVec3 up=mul(g,-1/gravity);
 if(fabs(dot(b->velocity_mps,up))>1e-12)return false;
 BallCollisionVec3 vt=sub(b->velocity_mps,mul(up,dot(b->velocity_mps,up)));double speed=len(vt);if(speed<=0)return false;
 BallCollisionVec3 u=mul(vt,1/speed),axis=cross(up,u),axes[3]={u,axis,up};
 for(size_t i=0;i<s->contract.binding_count;i++)if(s->contract.bindings[i].rolling_resistance_length_m||s->contract.bindings[i].torsional_resistance_length_m)return false;
 double blo[3],bhi[3],flo[3],fhi[3];
 if(!ball_rigid_scene_support_box(w->bodies[mi],axes,blo,bhi)||!ball_rigid_scene_support_box(w->bodies[fi],axes,flo,fhi)||
 fabs(blo[2]-fhi[2])>1e-12||blo[1]<flo[1]-1e-12||bhi[1]>fhi[1]+1e-12)return false;
 double height=dot(b->position_m,up)-blo[2],d=dot(b->position_m,u)-fhi[0],mu=sqrt(b->material.friction*fixed->material.friction);
 double inertia=ball_rigid_scene_support_inertia(b,axis),half=(bhi[0]-blo[0])/2,target=-mu*height;
 if(height<=0||inertia<=0||mu*height>=half||d>target+1e-12)return false;
 double decel=mu*gravity,span=target-d,disc=speed*speed-2*decel*span;
 if(disc<0)return false;double time=span<=0?0:2*span/(speed+sqrt(disc));
 if(!isfinite(time)||speed-decel*fmin(time,dt)<=0)return false;
 /* The old excursion bound can refuse just BEFORE the actual event. The
  * rectangular certificate carries that finite pre-edge segment unchanged. */
 if(time>dt&&span>speed*dt+.5*decel*dt*dt+1e-12)return false;
 bool crossed=time<=dt;*flat=fmin(time,dt);*a=(BallRigidSceneSlidingEdgeState){.active=true,.moving_id=b->id,.fixed_id=fixed->id,.up=up,.tangent=u,.axis=axis,
 .pivot=sub(b->position_m,add(mul(u,d),mul(up,height))),.orientation=b->orientation,.half_width=half,.height=height,.mass=b->mass_kg,.inertia=inertia,
 .gravity=gravity,.friction=mu,.x=crossed?target:d+speed*dt-.5*decel*dt*dt,.vx=speed-decel*(*flat),.switch_tick=crossed?tick:0,.switch_time=crossed?(tick-1)*dt+time:0};
 return true;
}
bool ball_rigid_scene_sliding_edge(const BallRigidSceneRuntime *s,BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
 BallRigidSceneGravityContactState *state,bool *handled,const char **error){
 *handled=false;BallRigidSceneSlidingEdgeState a=state->sliding_edge;double flat=0;
 if(!a.active||!a.switch_tick){
  if(!enter(s,w,dt,tick,state,&a,&flat)){
   if(state->sliding_edge.active){*handled=true;*error="sliding_edge_state_refused";return false;}
   return true;
  }
 }
 *handled=true;*error="sliding_edge_state_refused";size_t mi=0;while(mi<w->body_count&&w->bodies[mi]->body.id!=a.moving_id)mi++;if(mi>=w->body_count)return false;
 BallRigidBody3D *b=&w->bodies[mi]->body,before=*b;size_t owner=ball_rigid_scene_owner_index(s,b->id);if(owner>=s->body_count)return false;
 double radius=s->radius_m[owner];BallCollisionVec3 g=mul(a.up,-a.gravity);
 *error="discrete_displacement_budget";if(len(add(before.velocity_mps,mul(g,dt)))*dt>s->displacement_limit_m)return false;
 BallCollisionAabb3D envelope,after;if(!ball_rigid_scene_body_bounds(w->bodies[mi],s->displacement_limit_m,&envelope))return false;
 BallCollisionVec3 p,v;coordinates(&a,&p,&v);
 if(a.detached){double ignored;if(!ball_rigid_scene_edge_flight(&a,0,radius,&p,&v,&ignored))return false;}
 BallCollisionVec3 expected_position=add(before.position_m,add(mul(before.velocity_mps,flat),mul(a.tangent,-.5*a.friction*a.gravity*flat*flat)));
 BallCollisionVec3 expected_velocity=add(before.velocity_mps,mul(a.tangent,-a.friction*a.gravity*flat));
 *error="sliding_edge_state_refused";
 if(len(sub(p,expected_position))>1e-12||len(sub(v,expected_velocity))>1e-12||len(sub(before.angular_velocity_radps,mul(a.axis,a.omega)))>1e-12)return false;
 double pose_theta=a.theta+a.omega*a.flight_time;
 BallCollisionQuat3D q0={cos(pose_theta/2),a.axis.x*sin(pose_theta/2),a.axis.y*sin(pose_theta/2),a.axis.z*sin(pose_theta/2)},expected_q=qm(q0,a.orientation);
 if(fabs(expected_q.w-before.orientation.w)+fabs(expected_q.x-before.orientation.x)+fabs(expected_q.y-before.orientation.y)+fabs(expected_q.z-before.orientation.z)>1e-12)return false;
 double y[9]={a.x,a.vx,a.theta,a.omega,0,-a.mass*a.friction*a.gravity*flat,a.mass*a.gravity*flat,-a.mass*a.friction*a.gravity*a.height*flat,a.mass*a.gravity*flat};
 y[4]=a.mass*a.friction*a.gravity*(dot(before.velocity_mps,a.tangent)*flat-.5*a.friction*a.gravity*flat*flat);
 double used=flat*(len(before.velocity_mps)+.5*a.friction*a.gravity*flat),step=(dt-flat)/16;
 *error="sliding_edge_interval_refused";
 double contact_time=flat,flight=0;
 if(a.detached)flight=dt;
 else for(int k=0;k<16&&step>0;k++){
  double next[9];integrate(&a,y,step,next);
  bool terminal=material_coordinate(&a,next)<=-a.half_width;
  double segment=step;
  if(terminal){
   double lo=0,hi=step;
   for(int i=0;i<64;i++){double mid=(lo+hi)/2,z[9];integrate(&a,y,mid,z);if(material_coordinate(&a,z)>-a.half_width)lo=mid;else hi=mid;}
   segment=(lo+hi)/2;integrate(&a,y,segment,next);
   if(fabs(material_coordinate(&a,next)+a.half_width)>1e-12)return false;
  }
  double travel;
  /* A wider interval enclosure may touch the edge before its actual root.
   * The endpoint and strictly positive slip retain the pre-departure branch. */
  if(!certify(&a,y,segment,radius,terminal||material_coordinate(&a,next)>-a.half_width,&travel))return false;
  used+=travel;if(used>s->displacement_limit_m){*error="discrete_displacement_budget";return false;}
  memcpy(y,next,sizeof(next));contact_time+=segment;
  if(terminal){a.detached=true;a.departure_tick=tick;a.departure_time=(tick-1)*dt+contact_time;flight=dt-contact_time;break;}
 }
 if(!a.flight_time){a.x=y[0];a.vx=y[1];a.theta=y[2];a.omega=y[3];}
 coordinates(&a,&p,&v);
 if(flight>0){
  *error="edge_departure_interval_refused";double travel;
  if(!ball_rigid_scene_edge_flight(&a,flight,radius,&p,&v,&travel))return false;
  used+=travel;if(used>s->displacement_limit_m){*error="discrete_displacement_budget";return false;}
  /* Gravity is the only detached external load about the retained pivot. */
  double t0=a.flight_time-flight;
  y[7]+=a.mass*a.gravity*(a.x*flight+a.vx*(t0*flight+.5*flight*flight));
 }
 if(!isfinite(y[4])||y[4]<0||a.theta<0||a.theta>.2||a.omega<0)return false;
 b->position_m=p;b->velocity_mps=v;b->angular_velocity_radps=mul(a.axis,a.omega);
 double angle=a.theta+a.omega*a.flight_time;
 BallCollisionQuat3D q={cos(angle/2),a.axis.x*sin(angle/2),a.axis.y*sin(angle/2),a.axis.z*sin(angle/2)};b->orientation=qm(q,a.orientation);
 *error="sliding_edge_physics_refused";
 double work=state->cumulative_work_J+a.mass*dot(g,sub(p,before.position_m))-y[4];
 double oldx=dot(sub(before.position_m,a.pivot),a.tangent),oldz=dot(sub(before.position_m,a.pivot),a.up);
 double newz=dot(sub(p,a.pivot),a.up),oldv=dot(before.velocity_mps,a.tangent),oldvz=dot(before.velocity_mps,a.up);
 double angular_before=a.mass*(oldz*oldv-oldx*oldvz)+a.inertia*dot(before.angular_velocity_radps,a.axis);
 double angular_after=a.mass*(newz*dot(v,a.tangent)-dot(sub(p,a.pivot),a.tangent)*dot(v,a.up))+a.inertia*a.omega;
 BallCollisionVec3 impulse=add(mul(a.tangent,y[5]),mul(a.up,y[6]-a.mass*a.gravity*dt));
 if(!isfinite(work)||fabs(kinetic(&a,b)-state->initial_energy_J-work)>state->energy_reference_J*.001||
 len(sub(mul(sub(v,before.velocity_mps),a.mass),impulse))>1e-8||fabs(angular_after-angular_before-y[7])>1e-8)return false;
 *error="contact_partition_envelope";
 if(!ball_rigid_scene_body_bounds(w->bodies[mi],0,&after)||after.min_m.x<envelope.min_m.x-1e-12||after.min_m.y<envelope.min_m.y-1e-12||after.min_m.z<envelope.min_m.z-1e-12||after.max_m.x>envelope.max_m.x+1e-12||after.max_m.y>envelope.max_m.y+1e-12||after.max_m.z>envelope.max_m.z+1e-12)return false;
 memset(&w->last_result,0,sizeof(w->last_result));w->last_result.frame=tick;w->last_result.tested_body_pairs=1;w->last_result.constraints_solved=y[8]>0?1:0;w->last_result.solved_impulse_kg_mps=y[8];w->last_result.solved_tangent_impulse_kg_mps=a.friction*y[8];
 BallRigid3DCompoundWorldConstraintResult *c=&w->last_result.constraints[0];c->body_a_id=a.fixed_id;c->body_b_id=a.moving_id;
 if(c->body_a_id>c->body_b_id){c->body_a_id=a.moving_id;c->body_b_id=a.fixed_id;}
 c->normal_load_impulse_kg_mps=y[8];c->solver.solved_impulse_kg_mps=y[8];c->solver.solved_tangent_impulse_kg_mps=a.friction*y[8];
 c->manifold.normal_from_a_to_b=mul(add(mul(a.up,cos(a.theta)),mul(a.tangent,sin(a.theta))),c->body_a_id==a.fixed_id?1:-1);c->manifold.point_count=1;c->manifold.points[0].point_m=a.switch_tick?a.pivot:add(a.pivot,mul(a.tangent,a.x+a.friction*a.height));
 state->sliding_edge=a;state->cumulative_work_J=work;w->current_frame=tick;w->frame_initialized=true;return true;
}
