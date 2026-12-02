#include "physics/rigid3d/rigid_contact_point_solver_3d.h"

#include "physics/collision3d/collision_geometry_3d.h"

#include <math.h>
#include <string.h>

static BallCollisionQuat3D quat_mul(BallCollisionQuat3D a, BallCollisionQuat3D b) {
    return (BallCollisionQuat3D){
        a.w*b.w-a.x*b.x-a.y*b.y-a.z*b.z, a.w*b.x+a.x*b.w+a.y*b.z-a.z*b.y,
        a.w*b.y-a.x*b.z+a.y*b.w+a.z*b.x, a.w*b.z+a.x*b.y-a.y*b.x+a.z*b.w};
}

static BallCollisionQuat3D quat_normalize(BallCollisionQuat3D q) {
    const double length = sqrt(q.w*q.w + q.x*q.x + q.y*q.y + q.z*q.z);
    return length > 0.0 ? (BallCollisionQuat3D){q.w/length, q.x/length, q.y/length, q.z/length}
                        : ball_collision_quat3d_identity();
}

static BallCollisionVec3 quat_rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionQuat3D n = quat_normalize(q);
    const BallCollisionQuat3D p = {0.0, v.x, v.y, v.z};
    const BallCollisionQuat3D c = {n.w, -n.x, -n.y, -n.z};
    const BallCollisionQuat3D r = quat_mul(quat_mul(n, p), c);
    return ball_collision_vec3(r.x, r.y, r.z);
}

static BallCollisionVec3 world_inverse_inertia_mul(const BallRigidBody3D* body, BallCollisionVec3 world_vector) {
    const BallCollisionQuat3D q = quat_normalize(body->orientation);
    const BallCollisionQuat3D inverse = {q.w, -q.x, -q.y, -q.z};
    const BallCollisionVec3 local = quat_rotate(inverse, world_vector);
    const BallCollisionVec3 local_result = ball_collision_vec3(
        local.x * body->inverse_inertia.x, local.y * body->inverse_inertia.y, local.z * body->inverse_inertia.z);
    return quat_rotate(q, local_result);
}

bool ball_rigid3d_solve_static_contact_point(
    BallRigidBody3D* body,
    const BallRigid3DStaticContact* contact,
    BallRigid3DStaticContactResult* out_result) {
    if (body == NULL || contact == NULL || out_result == NULL || !ball_rigid_body_validate_3d(body)) return false;
    memset(out_result, 0, sizeof(*out_result));
    BallCollisionVec3 normal;
    if (!ball_collision_geometry_vec3_normalize(contact->normal_from_body_to_static, &normal) ||
        !isfinite(contact->penetration_depth_m) || !isfinite(contact->restitution)) return false;

    const BallCollisionVec3 r = ball_collision_geometry_vec3_sub(contact->point_m, body->position_m);
    const BallCollisionVec3 velocity_at_point = ball_collision_geometry_vec3_add(
        body->velocity_mps, ball_collision_geometry_vec3_cross(body->angular_velocity_radps, r));
    const double normal_speed_before = ball_collision_geometry_vec3_dot(velocity_at_point, normal);
    out_result->normal_speed_before_mps = normal_speed_before;
    if (normal_speed_before > 0.0) {
        const BallCollisionVec3 r_cross_n = ball_collision_geometry_vec3_cross(r, normal);
        const BallCollisionVec3 angular_mass = world_inverse_inertia_mul(body, r_cross_n);
        const double denominator = body->inverse_mass + ball_collision_geometry_vec3_dot(
            ball_collision_geometry_vec3_cross(angular_mass, r), normal);
        if (!(denominator > 0.0) || !isfinite(denominator)) return false;
        const double restitution = fmin(1.0, fmax(0.0, contact->restitution));
        const double impulse_magnitude = (1.0 + restitution) * normal_speed_before / denominator;
        /* `normal` points from the body toward the immovable surface, so the
         * body receives the opposite impulse.  Positional correction below
         * follows the same convention. */
        const BallCollisionVec3 impulse = ball_collision_geometry_vec3_scale(normal, -impulse_magnitude);
        body->velocity_mps = ball_collision_geometry_vec3_add(
            body->velocity_mps, ball_collision_geometry_vec3_scale(impulse, body->inverse_mass));
        out_result->angular_velocity_delta_radps = world_inverse_inertia_mul(
            body, ball_collision_geometry_vec3_cross(r, impulse));
        body->angular_velocity_radps = ball_collision_geometry_vec3_add(
            body->angular_velocity_radps, out_result->angular_velocity_delta_radps);
        out_result->normal_impulse_kg_mps = impulse_magnitude;
        out_result->response_applied = true;
    }
    if (contact->penetration_depth_m > 0.00001) {
        body->position_m = ball_collision_geometry_vec3_sub(
            body->position_m, ball_collision_geometry_vec3_scale(normal, contact->penetration_depth_m * 0.92));
        out_result->correction_applied = true;
    }
    const BallCollisionVec3 after = ball_collision_geometry_vec3_add(
        body->velocity_mps, ball_collision_geometry_vec3_cross(body->angular_velocity_radps, r));
    out_result->normal_speed_after_mps = ball_collision_geometry_vec3_dot(after, normal);
    return ball_rigid_body_validate_3d(body);
}

bool ball_rigid3d_solve_dynamic_pair_contact_point(
    BallRigidBody3D* body_a,
    BallRigidBody3D* body_b,
    const BallRigid3DDynamicPairContact* contact,
    BallRigid3DDynamicPairContactResult* out_result) {
    if (body_a == NULL || body_b == NULL || contact == NULL || out_result == NULL ||
        !ball_rigid_body_validate_3d(body_a) || !ball_rigid_body_validate_3d(body_b) || body_a == body_b ||
        !isfinite(contact->penetration_depth_m) || !isfinite(contact->restitution) ||
        !isfinite(contact->position_correction_fraction) || contact->position_correction_fraction < 0.0 ||
        contact->position_correction_fraction > 1.0) return false;
    memset(out_result, 0, sizeof(*out_result));
    BallCollisionVec3 normal;
    if (!ball_collision_geometry_vec3_normalize(contact->normal_from_a_to_b, &normal)) return false;
    const BallCollisionVec3 r_a=ball_collision_geometry_vec3_sub(contact->point_m,body_a->position_m);
    const BallCollisionVec3 r_b=ball_collision_geometry_vec3_sub(contact->point_m,body_b->position_m);
    const BallCollisionVec3 velocity_a=ball_collision_geometry_vec3_add(body_a->velocity_mps,ball_collision_geometry_vec3_cross(body_a->angular_velocity_radps,r_a));
    const BallCollisionVec3 velocity_b=ball_collision_geometry_vec3_add(body_b->velocity_mps,ball_collision_geometry_vec3_cross(body_b->angular_velocity_radps,r_b));
    const double closing_speed=ball_collision_geometry_vec3_dot(ball_collision_geometry_vec3_sub(velocity_a,velocity_b),normal);
    out_result->normal_speed_before_mps=closing_speed;
    if(closing_speed>0.0){
        const BallCollisionVec3 ra_cross_n=ball_collision_geometry_vec3_cross(r_a,normal);
        const BallCollisionVec3 rb_cross_n=ball_collision_geometry_vec3_cross(r_b,normal);
        const double denominator=body_a->inverse_mass+body_b->inverse_mass+
            ball_collision_geometry_vec3_dot(ball_collision_geometry_vec3_cross(world_inverse_inertia_mul(body_a,ra_cross_n),r_a),normal)+
            ball_collision_geometry_vec3_dot(ball_collision_geometry_vec3_cross(world_inverse_inertia_mul(body_b,rb_cross_n),r_b),normal);
        if(!(denominator>0.0)||!isfinite(denominator))return false;
        const double restitution=fmin(1.0,fmax(0.0,contact->restitution));
        out_result->normal_impulse_kg_mps=(1.0+restitution)*closing_speed/denominator;
        const BallCollisionVec3 impulse_a=ball_collision_geometry_vec3_scale(normal,-out_result->normal_impulse_kg_mps);
        const BallCollisionVec3 impulse_b=ball_collision_geometry_vec3_scale(impulse_a,-1.0);
        body_a->velocity_mps=ball_collision_geometry_vec3_add(body_a->velocity_mps,ball_collision_geometry_vec3_scale(impulse_a,body_a->inverse_mass));
        body_b->velocity_mps=ball_collision_geometry_vec3_add(body_b->velocity_mps,ball_collision_geometry_vec3_scale(impulse_b,body_b->inverse_mass));
        out_result->angular_velocity_delta_a_radps=world_inverse_inertia_mul(body_a,ball_collision_geometry_vec3_cross(r_a,impulse_a));
        out_result->angular_velocity_delta_b_radps=world_inverse_inertia_mul(body_b,ball_collision_geometry_vec3_cross(r_b,impulse_b));
        body_a->angular_velocity_radps=ball_collision_geometry_vec3_add(body_a->angular_velocity_radps,out_result->angular_velocity_delta_a_radps);
        body_b->angular_velocity_radps=ball_collision_geometry_vec3_add(body_b->angular_velocity_radps,out_result->angular_velocity_delta_b_radps);
        out_result->response_applied=true;
    }
    const double inverse_mass_sum=body_a->inverse_mass+body_b->inverse_mass;
    if(contact->penetration_depth_m>0.00001 && inverse_mass_sum>0.0){
        const double correction=contact->penetration_depth_m*contact->position_correction_fraction;
        body_a->position_m=ball_collision_geometry_vec3_sub(body_a->position_m,ball_collision_geometry_vec3_scale(normal,correction*body_a->inverse_mass/inverse_mass_sum));
        body_b->position_m=ball_collision_geometry_vec3_add(body_b->position_m,ball_collision_geometry_vec3_scale(normal,correction*body_b->inverse_mass/inverse_mass_sum));
        out_result->correction_applied=true;
    }
    const BallCollisionVec3 after_a=ball_collision_geometry_vec3_add(body_a->velocity_mps,ball_collision_geometry_vec3_cross(body_a->angular_velocity_radps,r_a));
    const BallCollisionVec3 after_b=ball_collision_geometry_vec3_add(body_b->velocity_mps,ball_collision_geometry_vec3_cross(body_b->angular_velocity_radps,r_b));
    out_result->normal_speed_after_mps=ball_collision_geometry_vec3_dot(ball_collision_geometry_vec3_sub(after_a,after_b),normal);
    return ball_rigid_body_validate_3d(body_a)&&ball_rigid_body_validate_3d(body_b);
}
