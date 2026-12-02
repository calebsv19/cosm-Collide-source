#include "physics/rigid3d/rigid_gyroscopic_rotation_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"
#include <float.h>
#include <math.h>

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a,b);
}
static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_sub(a,b);
}
static BallCollisionVec3 scale(BallCollisionVec3 a, double x) {
    return ball_collision_geometry_vec3_scale(a,x);
}
static BallCollisionVec3 cross(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_cross(a,b);
}
static double length(BallCollisionVec3 a) { return hypot(hypot(a.x,a.y),a.z); }
static BallCollisionVec3 diagonal(BallCollisionVec3 d, BallCollisionVec3 v) {
    return (BallCollisionVec3){d.x*v.x,d.y*v.y,d.z*v.z};
}
static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    BallCollisionVec3 u={q.x,q.y,q.z};
    BallCollisionVec3 t=scale(cross(u,v),2);
    return add(v,add(scale(t,q.w),cross(u,t)));
}
static BallCollisionQuat3D multiply(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z,
        a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x,
        a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}
bool ball_rigid3d_rotation_is_isotropic(const BallRigidBody3D *b) {
    if (!b) return false;
    double maximum=fmax(b->inertia_kg_m2.x,fmax(b->inertia_kg_m2.y,b->inertia_kg_m2.z));
    double minimum=fmin(b->inertia_kg_m2.x,fmin(b->inertia_kg_m2.y,b->inertia_kg_m2.z));
    return maximum-minimum<=8*DBL_EPSILON*maximum;
}
/* Pivoted solve for the three Euler-midpoint Newton corrections. This small
 * Jacobian belongs to the integrator, not an application-wide matrix API. */
static bool correction(double a[3][4], BallCollisionVec3 *out) {
    for (int col=0;col<3;col++) {
        int pivot=col;
        for (int row=col+1;row<3;row++)
            if (fabs(a[row][col])>fabs(a[pivot][col])) pivot=row;
        if (!isfinite(a[pivot][col]) || fabs(a[pivot][col])<DBL_MIN) return false;
        for (int k=col;k<4;k++) {
            double value=a[col][k];a[col][k]=a[pivot][k];a[pivot][k]=value;
        }
        double divisor=a[col][col];
        for (int k=col;k<4;k++) a[col][k]/=divisor;
        for (int row=0;row<3;row++) if (row!=col) {
            double value=a[row][col];
            for (int k=col;k<4;k++) a[row][k]-=value*a[col][k];
        }
    }
    *out=(BallCollisionVec3){a[0][3],a[1][3],a[2][3]};
    return isfinite(out->x)&&isfinite(out->y)&&isfinite(out->z);
}
static bool step(BallRigidBody3D *b, double dt) {
    BallCollisionQuat3D q=b->orientation;
    double qnorm=hypot(hypot(q.w,q.x),hypot(q.y,q.z));
    q=(BallCollisionQuat3D){q.w/qnorm,q.x/qnorm,q.y/qnorm,q.z/qnorm};
    BallCollisionQuat3D conjugate={q.w,-q.x,-q.y,-q.z};
    BallCollisionVec3 local=rotate(conjugate,b->angular_velocity_radps);
    BallCollisionVec3 m0=diagonal(b->inertia_kg_m2,local),m1=m0,mid,omega;
    double tolerance=16*DBL_EPSILON*fmax(length(m0),DBL_MIN);
    bool converged=false;
    for (int iteration=0;iteration<16;iteration++) {
        mid=scale(add(m0,m1),.5);omega=diagonal(b->inverse_inertia,mid);
        BallCollisionVec3 residual=sub(sub(m1,m0),scale(cross(mid,omega),dt));
        if (length(residual)<=tolerance) {converged=true;break;}
        double jac[3][4]={{0}};
        for (int col=0;col<3;col++) {
            BallCollisionVec3 unit={col==0,col==1,col==2};
            BallCollisionVec3 derivative=sub(unit,scale(add(cross(unit,omega),
                cross(mid,diagonal(b->inverse_inertia,unit))),dt*.5));
            jac[0][col]=derivative.x;jac[1][col]=derivative.y;jac[2][col]=derivative.z;
        }
        jac[0][3]=residual.x;jac[1][3]=residual.y;jac[2][3]=residual.z;
        BallCollisionVec3 delta;
        if (!correction(jac,&delta)) return false;
        m1=sub(m1,delta);
    }
    if (!converged) return false;
    mid=scale(add(m0,m1),.5);omega=diagonal(b->inverse_inertia,mid);
    /* m1-m0=-dt*[omega_mid]x*(m0+m1)/2. Its matching attitude
     * increment is Cayley(dt*[omega_mid]x), so R1*m1=R0*m0.
     * The same midpoint equation preserves m·I^-1*m and m·m. */
    BallCollisionVec3 h=scale(omega,dt*.5);
    double n=hypot(1,length(h));
    BallCollisionQuat3D delta={1/n,h.x/n,h.y/n,h.z/n};
    q=multiply(q,delta);qnorm=hypot(hypot(q.w,q.x),hypot(q.y,q.z));
    q=(BallCollisionQuat3D){q.w/qnorm,q.x/qnorm,q.y/qnorm,q.z/qnorm};
    b->orientation=q;
    b->angular_velocity_radps=rotate(q,diagonal(b->inverse_inertia,m1));
    return ball_rigid_body_validate_3d(b);
}
bool ball_rigid3d_integrate_free_rotation(BallRigidBody3D *b, double dt) {
    if (!ball_rigid_body_validate_3d(b)||!isfinite(dt)||dt<0) return false;
    if (b->is_static||dt==0) return true;
    if (ball_rigid3d_rotation_is_isotropic(b))
        return ball_rigid_body_integrate_orientation_3d(b,dt);
    double speed=length(b->angular_velocity_radps);
    if (speed==0) return true;
    double lo=fmin(b->inertia_kg_m2.x,fmin(b->inertia_kg_m2.y,b->inertia_kg_m2.z));
    double hi=fmax(b->inertia_kg_m2.x,fmax(b->inertia_kg_m2.y,b->inertia_kg_m2.z));
    double estimate=ceil(dt*speed*sqrt(hi/lo)/.25);
    if (!isfinite(estimate)||estimate>256) return false;
    unsigned steps=(unsigned)fmax(1,estimate);
    BallRigidBody3D staged=*b;
    for (unsigned i=0;i<steps;i++) if (!step(&staged,dt/steps)) return false;
    *b=staged;
    return true;
}
