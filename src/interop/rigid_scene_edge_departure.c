#include "interop/rigid_scene_edge_departure.h"
#include "physics/collision3d/collision_geometry_3d.h"
#include <math.h>
static BallCollisionVec3 add(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_add(a,b);}
static BallCollisionVec3 mul(BallCollisionVec3 a,double k){return ball_collision_geometry_vec3_scale(a,k);}
bool ball_rigid_scene_edge_flight(BallRigidSceneSlidingEdgeState *a,double dt,
 double radius,BallCollisionVec3 *p,BallCollisionVec3 *v,double *travel){
 if(!a->detached||dt<0||a->flight_time<0||a->omega<0||a->theta<0)return false;
 double end=nextafter(a->flight_time+dt,INFINITY),angle=nextafter(a->theta+a->omega*end,INFINITY);
 /* For theta in [0,.2], min_u=x-a*cos(theta)-h*sin(theta).
  * Its derivative is at least vx-h*omega. Gravity has no u component.
  * Therefore every source corner stays outside the donor's side plane,
  * including the instant of departure, without a positional correction. */
 if(angle>.2||nextafter(a->vx-a->height*a->omega,-INFINITY)<=0||
    fabs(a->x-a->half_width*cos(a->theta)-a->height*sin(a->theta))>1e-12)return false;
 double cs=cos(a->theta),sn=sin(a->theta),xi=(-a->x+a->height*sn)/cs;
 double z=(a->height-a->x*sn)/cs,vz=(xi*a->omega-a->vx*sn)/cs;
 double begin=a->flight_time,t=begin+dt;
 *travel=nextafter(dt*(hypot(a->vx,fmax(fabs(vz-a->gravity*begin),fabs(vz-a->gravity*t)))+a->omega*radius),INFINITY);
 if(!isfinite(*travel))return false;
 *p=add(a->pivot,add(mul(a->tangent,a->x+a->vx*t),mul(a->up,z+vz*t-.5*a->gravity*t*t)));
 *v=add(mul(a->tangent,a->vx),mul(a->up,vz-a->gravity*t));
 a->flight_time=t;return true;
}
