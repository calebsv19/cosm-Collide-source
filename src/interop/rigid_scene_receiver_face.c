#include "interop/rigid_scene_landing.h"
#include <math.h>
#include <string.h>
static double dot(BallCollisionVec3 a,BallCollisionVec3 b){return ball_collision_geometry_vec3_dot(a,b);}
static double upper(double x){return nextafter(x,INFINITY);}
static double lower(double x){return nextafter(x,-INFINITY);}
/* x,vx,theta,omega,loss,Ju,Jup,external moment impulse,normal impulse. */
static void rhs(const BallRigidSceneSlidingEdgeState *a,double mu,double floor,const double y[9],double f[9]){
 double r=a->half_width*cos(y[2])-a->height*sin(y[2]),l=a->half_width*sin(y[2])+a->height*cos(y[2]);
 double n=(a->gravity-l*y[3]*y[3])/(1/a->mass+r*(r-mu*l)/a->inertia),slip=y[1]-l*y[3];
 f[0]=y[1];f[1]=-mu*n/a->mass;f[2]=y[3];f[3]=n*(mu*l-r)/a->inertia;
 f[4]=mu*n*slip;f[5]=-mu*n;f[6]=n;f[7]=a->mass*a->gravity*y[0]-n*(y[0]+r+mu*floor);f[8]=n;
}
static bool certify(const BallRigidSceneSlidingEdgeState *a,const BallRigidSceneLandingReceiver *receiver,double mu,const double y[9],double dt,double radius,bool terminal,double *travel){
 double lmax=upper(upper(a->half_width*sin(.2))+a->height),rmin=lower(lower(a->half_width*cos(.2))-upper(a->height*sin(.2)));
 if(y[2]<=0||y[2]>.2||y[3]>=0||y[1]<=0||lower(rmin-upper(mu*lmax))<=0)return false;
 double alphamax=upper(upper(upper(a->mass*a->gravity)*upper(a->half_width+upper(mu*lmax)))/a->inertia);
 double wmax=upper(fabs(y[3])+upper(alphamax*dt));
 double tmin=lower(y[2]-upper(wmax*dt)),vmin=lower(y[1]-upper(upper(mu*a->gravity)*dt));
 if((!terminal&&tmin<=0)||vmin<=0||lower(a->gravity-upper(lmax*upper(wmax*wmax)))<=0)return false;
 double xmin=y[0],xmax=upper(y[0]+upper(y[1]*dt)),extent=upper(a->half_width+a->height),origin=dot(a->pivot,a->tangent);
 /* Source footprint remains fully on the finite receiver and clear of the
  * original donor. Positive vx and bounded spin prove the complete interval. */
 if(lower(xmin-extent)<=0||lower(origin+lower(xmin-extent))<=receiver->low[0]+1e-12||upper(origin+upper(xmax+extent))>=receiver->high[0]-1e-12)return false;
 *travel=upper(dt*upper(hypot(y[1],upper(a->half_width*wmax))+upper(wmax*radius)));return isfinite(*travel);
}
static void integrate(const BallRigidSceneSlidingEdgeState *a,double mu,double floor,const double y[9],double dt,double out[9]){
 double f[4][9],z[9];rhs(a,mu,floor,y,f[0]);for(int j=0;j<9;j++)z[j]=y[j]+dt*f[0][j]/2;
 rhs(a,mu,floor,z,f[1]);for(int j=0;j<9;j++)z[j]=y[j]+dt*f[1][j]/2;rhs(a,mu,floor,z,f[2]);for(int j=0;j<9;j++)z[j]=y[j]+dt*f[2][j];rhs(a,mu,floor,z,f[3]);
 for(int j=0;j<9;j++)out[j]=y[j]+dt*(f[0][j]+2*f[1][j]+2*f[2][j]+f[3][j])/6;
}
/* Unilateral plastic face impact. The two edge loads reproduce this resultant;
 * both must be nonnegative. No single-edge velocity/spin clamp is used. */
static bool impact(const BallRigidSceneSlidingEdgeState *a,double mu,double floor,double y[9]){
 double v=y[1],w=y[3],vz=a->half_width*w,jn=-a->mass*vz;
 if(jn<=0||fabs(y[2])>1e-12)return false;
 double cop=mu*a->height+a->inertia*w/jn,jt=-mu*jn,after=v+jt/a->mass;
 if(cop<=-a->half_width+1e-12||cop>=a->half_width-1e-12||after<=0||v-a->height*w<=0)return false;
 double impulse_spin=mu*a->height*jn-cop*jn;
 if(fabs(a->inertia*w+impulse_spin)>1e-8)return false;
 double loss=.5*(a->mass*(v*v+vz*vz-after*after)+a->inertia*w*w);
 double work=.5*(jt*(v-a->height*w+after)+jn*(vz-cop*w));
 if(loss<0||fabs(loss+work)>1e-8)return false;
 y[1]=after;y[2]=0;y[3]=0;y[4]+=loss;y[5]+=jt;y[6]+=jn;y[7]+=floor*jt-(y[0]+cop)*jn;y[8]+=jn;
 return true;
}
static bool flat(const BallRigidSceneSlidingEdgeState *a,const BallRigidSceneLandingReceiver *r,double mu,double floor,double y[9],double dt,double *used){
 if(dt<0||!isfinite(dt))return false;
 double decel=mu*a->gravity,v=y[1],after=v-decel*dt;
 if(after<=0||mu*a->height>=a->half_width-1e-12)return false;
 double xmax=upper(y[0]+upper(v*dt)),origin=dot(a->pivot,a->tangent);
 if(lower(y[0]-a->half_width)<=0||lower(origin+lower(y[0]-a->half_width))<=r->low[0]+1e-12||upper(origin+upper(xmax+a->half_width))>=r->high[0]-1e-12)return false;
 double dx=v*dt-.5*decel*dt*dt,load=a->mass*a->gravity*dt;
 *used+=upper(dt*v);y[0]+=dx;y[1]=after;y[4]+=a->mass*decel*dx;y[5]-=mu*load;y[6]+=load;y[7]-=mu*load*(floor+a->height);y[8]+=load;
 return true;
}
bool ball_rigid_scene_receiver_face(const BallRigidSceneSlidingEdgeState *a,
 const BallRigidSceneLandingReceiver *receiver,double mu,double floor,double y[9],
 double duration,double elapsed,double tick_dt,unsigned long tick,double radius,
 BallRigidSceneLandingState *landing,double *used,const char **error){
 if(landing->flat){*error="receiver_flat_interval_refused";return flat(a,receiver,mu,floor,y,duration,used);}
 double step=duration/16,contact_time=0;
 *error="landing_support_interval_refused";
 for(int k=0;k<16&&step>0;k++){
  double next[9];integrate(a,mu,floor,y,step,next);bool terminal=next[2]<=0;double segment=step;
  if(terminal){
   double lo=0,hi=step;for(int j=0;j<64;j++){double mid=(lo+hi)/2,z[9];integrate(a,mu,floor,y,mid,z);if(z[2]>0)lo=mid;else hi=mid;}
   segment=(lo+hi)/2;integrate(a,mu,floor,y,segment,next);
   if(fabs(next[2])>1e-12)return false;
  }
  double travel;
  /* theta decreases strictly while the positive reaction enclosure holds.
   * Its first zero bounds a terminal interval, including a conservative
   * enclosure that reaches zero slightly before the numerical endpoint. */
  if(!certify(a,receiver,mu,y,segment,radius,true,&travel))return false;
  *used+=travel;memcpy(y,next,sizeof(next));contact_time=(double)k*step+segment;
  if(terminal){
   *error="receiver_face_impact_refused";if(!impact(a,mu,floor,y))return false;
   landing->flat=true;landing->face_tick=tick;landing->face_time=(tick-1)*tick_dt+elapsed+contact_time;
   *error="receiver_flat_interval_refused";return flat(a,receiver,mu,floor,y,duration-contact_time,used);
  }
 }
 return true;
}
