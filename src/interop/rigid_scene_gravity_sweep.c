#include "interop/rigid_scene_gravity_sweep.h"
#include <math.h>
static double dot(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_dot(a,b);}
static double norm(BallCollisionVec3 a) {return hypot(hypot(a.x,a.y),a.z);}
static BallCollisionVec3 scale(BallCollisionVec3 a,double x) {return ball_collision_geometry_vec3_scale(a,x);}
static BallCollisionVec3 add(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_add(a,b);}
static double lower_gap(double gap,double speed,double acceleration,double t) {
    double linear=nextafter(speed*t,-INFINITY);
    double quadratic=nextafter(nextafter(.5*acceleration*t,-INFINITY)*t,-INFINITY);
    return nextafter(nextafter(gap+linear,-INFINITY)+quadratic,-INFINITY);
}
bool ball_rigid_scene_gravity_gap_certify(double gap,double recession,
    double surface,double acceleration,double remaining) {
    if(!isfinite(gap)||fabs(gap)>1e-12||!isfinite(recession)||
       !isfinite(surface)||surface<0||!isfinite(acceleration)||
       !isfinite(remaining)||remaining<0)return false;
    double speed=nextafter(recession-surface,-INFINITY);
    double bound=lower_gap(gap,speed,acceleration,remaining);
    if(!isfinite(bound)||bound< -1e-12)return false;
    /* Concave quadratics attain their minimum at an endpoint. For convex
     * motion use an outward-rounded GLOBAL minimum, conservatively including
     * any stationary point beyond this interval. Overflow always refuses. */
    if(acceleration>0 && speed<0) {
        double square=nextafter(speed*speed,INFINITY);
        double denominator=nextafter(2*acceleration,0);
        double deficit=nextafter(square/denominator,INFINITY);
        bound=nextafter(gap-deficit,-INFINITY);
        if(!isfinite(deficit)||!isfinite(bound)||bound< -1e-12)return false;
    }
    return true;
}
bool ball_rigid_scene_gravity_sweep_advance(const BallRigidSceneRuntime *s,
    BallRigid3DCompoundConstraintWorld *w,double dt,unsigned long tick,
    bool *handled,const char **error) {
    *handled=false;
    BallCollisionVec3 g={s->contract.gravity_mps2[0],s->contract.gravity_mps2[1],s->contract.gravity_mps2[2]};
    if(norm(g)==0 || w->body_count!=2 ||
       w->bodies[0]->body.is_static==w->bodies[1]->body.is_static)return true;
    BallRigidBody3D *moving=&w->bodies[w->bodies[0]->body.is_static?1:0]->body;
    BallCollisionVec3 v=moving->velocity_mps,end=add(v,scale(g,dt));
    bool friction=w->bodies[0]->body.material.friction*w->bodies[1]->body.material.friction>0;
    if(norm(moving->angular_velocity_radps)>0 ||
       (!friction && norm(ball_collision_geometry_vec3_cross(v,g))>1e-12*norm(v)*norm(g)) ||
       (norm(v)>0 && dot(v,end)<=0))return true;
    /* Preserve the original full-kick travel admission even though the
     * ballistic line has a shorter displacement under accelerating gravity. */
    *handled=true;
    if(norm(end)*dt>s->displacement_limit_m) {*error="discrete_displacement_budget";return false;}
    BallRigidSceneSweepImpact hit;
    if(!ball_rigid_scene_sweep_find(s,w,dt,scale(g,.5*dt),&hit,error))return false;
    if(!hit.hit) {*handled=false;return true;}
    BallCollisionVec3 n=hit.decision.response_normal_from_a_to_b;
    double sign=w->bodies[hit.body_b]->body.is_static?-1:1;
    double closing=-sign*dot(v,n),acceleration=-sign*dot(g,n);
    double effective=closing+.5*acceleration*dt;
    double distance=effective*dt*hit.decision.toi_fraction+hit.decision.support_gap_m;
    double discriminant=closing*closing+2*acceleration*distance;
    *error="gravity_swept_impact_time_refused";
    if(!isfinite(discriminant)||discriminant<0||distance<=0||effective<=0)return false;
    double divisor=closing+sqrt(discriminant);
    double elapsed=2*distance/divisor;
    if(!isfinite(elapsed)||elapsed<=0||elapsed>dt)return false;
    /* The chord only nominates a plane. With zero rotation, a closing
     * whole-compound support gap is concave under normal gravity and stays
     * positive until this exact root, even with tangential translation.
     * No other child can collide across that globally separating plane. */
    double initial_gap;
    *error="gravity_swept_plane_refused";
    if(closing<0||closing+acceleration*elapsed<0||
       !ball_rigid_scene_sweep_plane_gap(w->bodies[hit.body_a],w->bodies[hit.body_b],n,&initial_gap)||
       initial_gap<=0||fabs(initial_gap-distance)>1e-12)return false;
    return ball_rigid_scene_sweep_response_ballistic(s,w,dt,tick,&hit,elapsed,error);
}
