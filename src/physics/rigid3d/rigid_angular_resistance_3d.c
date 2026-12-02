#include "physics/rigid3d/rigid_angular_resistance_3d.h"
#include "physics/collision3d/collision_geometry_3d.h"
#include <math.h>
#include <string.h>

static BallCollisionVec3 add(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_add(a, b);
}
static BallCollisionVec3 scale(BallCollisionVec3 a, double s) {
    return ball_collision_geometry_vec3_scale(a, s);
}
static double dot(BallCollisionVec3 a, BallCollisionVec3 b) {
    return ball_collision_geometry_vec3_dot(a, b);
}
static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    double n = sqrt(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z);
    BallCollisionVec3 axis = {q.x/n, q.y/n, q.z/n};
    BallCollisionVec3 t = scale(ball_collision_geometry_vec3_cross(axis, v), 2);
    return add(v, add(scale(t, q.w/n), ball_collision_geometry_vec3_cross(axis, t)));
}
static BallCollisionVec3 tensor(const BallRigidBody3D *body, BallCollisionVec3 v,
                                bool inverse) {
    if (body->is_static) return ball_collision_vec3(0, 0, 0);
    BallCollisionQuat3D q = body->orientation;
    BallCollisionQuat3D conjugate = {q.w, -q.x, -q.y, -q.z};
    BallCollisionVec3 local = rotate(conjugate, v);
    BallCollisionVec3 diagonal = inverse ? body->inverse_inertia : body->inertia_kg_m2;
    local.x *= diagonal.x; local.y *= diagonal.y; local.z *= diagonal.z;
    return rotate(q, local);
}
static BallCollisionVec3 effective(const BallRigidBody3D *a,
                                  const BallRigidBody3D *b, BallCollisionVec3 v) {
    return add(tensor(a, v, true), tensor(b, v, true));
}
static double energy(const BallRigidBody3D *a, const BallRigidBody3D *b) {
    return .5*(dot(a->angular_velocity_radps, tensor(a, a->angular_velocity_radps, false))+
               dot(b->angular_velocity_radps, tensor(b, b->angular_velocity_radps, false)));
}
static bool material_valid(BallRigid3DAngularResistanceMaterial m) {
    return isfinite(m.rolling_length_m) && m.rolling_length_m >= 0 &&
           isfinite(m.torsional_length_m) && m.torsional_length_m >= 0;
}
/* J acts against omega_a-omega_b. Reject a roundoff-only energy increase rather
 * than manufacture an arbitrary small-speed cutoff or snap either body. */
static bool apply(BallRigidBody3D *a, BallRigidBody3D *b, BallCollisionVec3 impulse,
                  double *loss, double *applied) {
    BallRigidBody3D ca = *a, cb = *b;
    double before = energy(a, b);
    if (!ca.is_static)
        ca.angular_velocity_radps = add(ca.angular_velocity_radps, scale(tensor(a, impulse, true), -1));
    if (!cb.is_static)
        cb.angular_velocity_radps = add(cb.angular_velocity_radps, tensor(b, impulse, true));
    double after = energy(&ca, &cb);
    if (!isfinite(before) || !isfinite(after) ||
        !ball_rigid_body_validate_3d(&ca) || !ball_rigid_body_validate_3d(&cb)) return false;
    if (after <= before) {
        if (!a->is_static) a->angular_velocity_radps = ca.angular_velocity_radps;
        if (!b->is_static) b->angular_velocity_radps = cb.angular_velocity_radps;
        *loss += before-after;
        *applied = ball_collision_geometry_vec3_length(impulse);
    }
    return true;
}
bool ball_rigid3d_apply_angular_resistance(
    BallRigidBody3D *a, BallRigidBody3D *b, BallCollisionVec3 normal,
    double normal_impulse, BallRigid3DAngularResistanceMaterial ma,
    BallRigid3DAngularResistanceMaterial mb,
    BallRigid3DAngularResistanceResult *out) {
    if (!a || !b || a == b || !out || !ball_rigid_body_validate_3d(a) ||
        !ball_rigid_body_validate_3d(b) || !material_valid(ma) || !material_valid(mb) ||
        !isfinite(normal_impulse) || normal_impulse < 0 ||
        !ball_collision_geometry_vec3_normalize(normal, &normal)) return false;
    BallRigid3DAngularResistanceResult result = {0};
    double rolling_limit = fmax(ma.rolling_length_m, mb.rolling_length_m)*normal_impulse;
    double torsion_limit = fmax(ma.torsional_length_m, mb.torsional_length_m)*normal_impulse;
    if (!isfinite(rolling_limit) || !isfinite(torsion_limit)) return false;
    if ((!rolling_limit && !torsion_limit) || (a->is_static && b->is_static)) {
        *out = result; return true;
    }
    BallRigidBody3D ca = *a, cb = *b;
    if (rolling_limit > 0) {
        BallCollisionVec3 reference = fabs(normal.x) < .8
            ? ball_collision_vec3(1, 0, 0) : ball_collision_vec3(0, 1, 0);
        BallCollisionVec3 t1;
        if (!ball_collision_geometry_vec3_normalize(
                ball_collision_geometry_vec3_cross(normal, reference), &t1)) return false;
        BallCollisionVec3 t2 = ball_collision_geometry_vec3_cross(normal, t1);
        double k11 = dot(t1, effective(&ca, &cb, t1));
        double k12 = dot(t1, effective(&ca, &cb, t2));
        double k22 = dot(t2, effective(&ca, &cb, t2));
        double determinant = k11*k22-k12*k12;
        if (!(determinant > 0) || !isfinite(determinant)) return false;
        BallCollisionVec3 relative = add(ca.angular_velocity_radps, scale(cb.angular_velocity_radps, -1));
        double w1 = dot(t1, relative), w2 = dot(t2, relative);
        BallCollisionVec3 impulse = add(scale(t1, (k22*w1-k12*w2)/determinant),
                                        scale(t2, (k11*w2-k12*w1)/determinant));
        double length = ball_collision_geometry_vec3_length(impulse);
        if (!isfinite(length)) return false;
        if (length > rolling_limit) impulse = scale(impulse, rolling_limit/length);
        if (!apply(&ca, &cb, impulse, &result.dissipated_energy_j,
                   &result.rolling_impulse_kg_m2ps)) return false;
    }
    if (torsion_limit > 0) {
        double k = dot(normal, effective(&ca, &cb, normal));
        if (!(k > 0) || !isfinite(k)) return false;
        double speed = dot(normal, add(ca.angular_velocity_radps, scale(cb.angular_velocity_radps, -1)));
        double impulse = fmax(-torsion_limit, fmin(torsion_limit, speed/k));
        if (!apply(&ca, &cb, scale(normal, impulse), &result.dissipated_energy_j,
                   &result.torsional_impulse_kg_m2ps)) return false;
    }
    if (!a->is_static) a->angular_velocity_radps = ca.angular_velocity_radps;
    if (!b->is_static) b->angular_velocity_radps = cb.angular_velocity_radps;
    *out = result;
    return true;
}
