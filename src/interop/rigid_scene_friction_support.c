#include "interop/rigid_scene_friction_support.h"
#include <math.h>
static BallCollisionVec3 add(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_add(a,b);}
static BallCollisionVec3 sub(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_sub(a,b);}
static BallCollisionVec3 mul(BallCollisionVec3 a,double k) {return ball_collision_geometry_vec3_scale(a,k);}
static double dot(BallCollisionVec3 a,BallCollisionVec3 b) {return ball_collision_geometry_vec3_dot(a,b);}
static double norm(BallCollisionVec3 a) {return hypot(hypot(a.x,a.y),a.z);}
bool ball_rigid_scene_friction_support(const BallConvexSupportManifold3D *patch,
    const BallRigidBody3D *body,BallCollisionVec3 up,BallCollisionVec3 gravity,
    double friction,double remaining,double surface,double *time,
    BallCollisionVec3 *reaction,BallCollisionVec3 *acceleration) {
    double nn=dot(up,up),gn=dot(gravity,up);
    if(!isfinite(friction)||friction<0||!isfinite(remaining)||remaining<=0||
       !isfinite(surface)||surface<0||!isfinite(nn)||fabs(nn-1)>1e-12||gn>=0||
       norm(ball_collision_geometry_vec3_cross(gravity,up))>1e-12*norm(gravity)*sqrt(nn)||
       patch->point_count<3||patch->point_count>4)return false;
    BallCollisionVec3 tangent=sub(body->velocity_mps,mul(up,dot(body->velocity_mps,up)/nn));
    double speed=norm(tangent),deceleration=friction*(-gn)/sqrt(nn);
    *time=remaining;*reaction=mul(up,-gn/nn);
    /* A sub-coordinate residual is retained, never zeroed. Its entire drift
     * remains in the same spatial roundoff band used by normal support. */
    if(speed*remaining>1e-12 && deceleration>0) {
        double stop=speed/deceleration;
        *time=fmin(remaining,stop);
        *reaction=add(*reaction,mul(tangent,-deceleration/speed));
    }
    *acceleration=add(gravity,*reaction);
    double height=dot(sub(body->position_m,patch->points[0].point_m),up);
    double normal=dot(*reaction,up);
    if(!isfinite(height)||height< -1e-12||!isfinite(normal)||normal<=0||
       !isfinite(*time)||*time<=0)return false;
    /* r = -height * reaction / normal => r cross reaction == 0.
     * Thus a nonnegative pressure distribution and co-directed Coulomb
     * traction realize the force without introducing angular acceleration. */
    BallCollisionVec3 pressure=sub(body->position_m,mul(*reaction,height/normal));
    double excursion=*time*(norm(body->velocity_mps)+surface)+.5*norm(*acceleration)*(*time)*(*time);
    return isfinite(excursion)&&ball_rigid_scene_gravity_pressure_certify(patch,pressure,up,excursion);
}

/* Maximum-dissipation flat-face wrench, only for an unrotating body against
 * one stationary body. Uniform slip and nonnegative patch pressure make the
 * co-directed tangential traction locally Coulomb-feasible at every point.
 * The pressure certificate realizes zero COM torque; no velocity is clamped. */
bool ball_rigid_scene_friction_impact(BallRigidBody3D *a,BallRigidBody3D *b,
    const BallConvexSupportManifold3D *patch,
    const BallRigid3DConvexManifoldSolverConfig *cfg,
    BallRigid3DConvexManifoldSolverResult *out) {
    if(a->is_static==b->is_static||!cfg->enable_friction)return false;
    BallRigidBody3D *body=a->is_static?b:a,*fixed=a->is_static?a:b;
    if(norm(body->angular_velocity_radps)!=0||norm(fixed->velocity_mps)!=0||
       norm(fixed->angular_velocity_radps)!=0)return false;
    BallCollisionVec3 up=mul(patch->normal_from_a_to_b,a->is_static?1:-1);
    double nn=dot(up,up),closing=-dot(body->velocity_mps,up);
    if(fabs(nn-1)>1e-12||closing<=0)return false;
    double e=closing>cfg->restitution_velocity_threshold_mps?cfg->restitution:0;
    double normal=body->mass_kg*(1+e)*closing;
    BallCollisionVec3 vt=add(body->velocity_mps,mul(up,closing));
    double speed=norm(vt),limit=cfg->friction_coefficient*normal;
    double tangent=fmin(body->mass_kg*speed,limit);
    BallCollisionVec3 impulse=mul(up,normal);
    if(speed>0)impulse=add(impulse,mul(vt,-tangent/speed));
    double height=dot(sub(body->position_m,patch->points[0].point_m),up);
    BallCollisionVec3 pressure=sub(body->position_m,mul(impulse,height/normal));
    if(!isfinite(normal)||!isfinite(tangent)||!isfinite(height)||height< -1e-12||
       !ball_rigid_scene_gravity_pressure_certify(patch,pressure,up,0))return false;
    body->velocity_mps=add(body->velocity_mps,mul(impulse,body->inverse_mass));
    *out=(BallRigid3DConvexManifoldSolverResult){.response_applied=true,
        .friction_applied=tangent>0,.point_count=patch->point_count,
        .tangent_constraint_points=patch->point_count,
        .sticking_points=tangent<limit?patch->point_count:0,
        .sliding_points=tangent>=limit?patch->point_count:0,
        .solved_impulse_kg_mps=normal,.solved_tangent_impulse_kg_mps=tangent,
        .accumulated_tangent_impulse_kg_mps=tangent,
        .max_closing_speed_before_mps=closing,.max_closing_speed_after_mps=fmax(0,-dot(body->velocity_mps,up)),
        .max_tangent_speed_before_mps=speed,.max_tangent_speed_after_mps=fmax(0,speed-tangent/body->mass_kg),
        .max_friction_limit_kg_mps=limit,.max_friction_cone_utilization=limit>0?tangent/limit:0,
        .contact_anchor_scale=cfg->contact_anchor_scale};
    return ball_rigid_body_validate_3d(body);
}
