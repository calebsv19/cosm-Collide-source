#include "interop/rigid_scene_sweep_admission.h"
#include "interop/rigid_scene_compound_query.h"
#include "interop/rigid_scene_contact_advance.h"
#include "physics/rigid3d/rigid_compound_cast_decision_3d.h"
#include <math.h>
#include "interop/rigid_scene_static_sweep.h"
#include "physics/collision3d/collision_convex_broadphase_3d.h"

static double norm(BallCollisionVec3 v) { return hypot(hypot(v.x,v.y),v.z); }
static bool eligible(const BallRigid3DCompoundBody *body) {
    if(body->static_surface)return body->body.is_static&&norm(body->body.angular_velocity_radps)==0;
    if(body->analytic_sphere_radius_m>0 || norm(body->body.angular_velocity_radps)>0 ||
       body->compound->child_count>BALL_RIGID_SCENE_RUNTIME_CHILDREN) return false;
    for(size_t i=0;i<body->compound->child_count;i++) {
        const BallCollisionConvexAsset3D *a=body->compound->children[i].asset;
        if(a->vertex_count>256 || a->face_count>512) return false;
    }
    return true;
}
bool ball_rigid_scene_sweep_find(const BallRigidSceneRuntime *s,
    const BallRigid3DCompoundConstraintWorld *w,double dt,
    BallCollisionVec3 increment,BallRigidSceneSweepImpact *impact,const char **error) {
    *impact=(BallRigidSceneSweepImpact){0};
    BallRigid3DCompoundBody end[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
    /* Preserve the existing motion guard ahead of any geometry query. */
    for(size_t i=0;i<w->body_count;i++) {
        end[i]=*w->bodies[i];
        BallRigidBody3D *b=&end[i].body;
        if(b->is_static) continue;
        b->velocity_mps=ball_collision_geometry_vec3_add(b->velocity_mps,increment);
        size_t at=ball_rigid_scene_owner_index(s,b->id);
        if(at==s->body_count) {*error="swept_owner_refused";return false;}
        if((norm(b->velocity_mps)+norm(b->angular_velocity_radps)*s->radius_m[at])*dt>s->displacement_limit_m) {
            *error="discrete_displacement_budget";return false;
        }
        b->position_m=ball_collision_geometry_vec3_add(b->position_m,
            ball_collision_geometry_vec3_scale(b->velocity_mps,dt));
    }
    /* Includes every admissible point displacement. Re-evaluated for each
     * remaining segment after solved impulses, before endpoint/cast queries. */
    if(!ball_rigid_scene_candidate_work_admit(w,s->displacement_limit_m,
        fmax(s->config.child_aabb_padding_m,1e-6),error))return false;
    BallCollisionAabb3D broad[BALL_RIGID3D_COMPOUND_WORLD_MAX_BODIES];
    for(size_t i=0;i<w->body_count;i++)if(!ball_rigid3d_compound_body_broad_bounds(w->bodies[i],w->bodies[i]->body.is_static?0:s->displacement_limit_m,&broad[i]))return false;
    for(size_t i=0;i<w->body_count;i++) for(size_t j=i+1;j<w->body_count;j++) {
        const BallRigid3DCompoundBody *a=w->bodies[i],*b=w->bodies[j];
        if((a->body.is_static && b->body.is_static) || !ball_collision_convex_broadphase_3d_aabb_overlap(&broad[i],&broad[j]) || !eligible(a) || !eligible(b)) continue;
        BallCollisionVec3 da=ball_collision_geometry_vec3_sub(end[i].body.position_m,a->body.position_m);
        BallCollisionVec3 db=ball_collision_geometry_vec3_sub(end[j].body.position_m,b->body.position_m);
        if(norm(ball_collision_geometry_vec3_sub(da,db))==0) continue;
        BallConvexPenetrationResult3D endpoint;
        if(!ball_rigid_scene_pair_penetration(&end[i],&end[j],&endpoint)) {
            *error="swept_endpoint_query_refused";return false;
        }
        /* Existing endpoint/contact solvers retain their initial/support policy.
         * This slice closes only the endpoint-clear crossing acceptance gap. */
        if(endpoint.kind!=BALL_CONVEX_PENETRATION_3D_SEPARATED) continue;
        BallRigidCompoundMotion3D ma={a->compound,a->body.position_m,end[i].body.position_m,a->body.orientation,a->body.orientation};
        BallRigidCompoundMotion3D mb={b->compound,b->body.position_m,end[j].body.position_m,b->body.orientation,b->body.orientation};
        BallCollisionConvexCastConfig3D config=ball_collision_convex_cast_3d_default_config();
        BallRigidCompoundCastDecision3D decision={0};
        if((a->static_surface||b->static_surface)?!ball_rigid_scene_static_sweep_find(a,b,&end[i],&end[j],&config,&decision):!ball_rigid3d_compound_cast_decision_3d(&ma,&mb,&config,&decision)) {
            *error="swept_query_refused";return false;
        }
        if(decision.kind==BALL_COLLISION_CONVEX_CAST_3D_HIT) {
            /* A cast stops at its distance tolerance, before exact contact.
             * Keep a certified endpoint touch with the endpoint owner; it is
             * not a separated-after-impact crossing. Query failure still closes. */
            BallGjkShape3D sa,sb;
            BallGjkDistanceResult3D distance={0};
            if(!ball_rigid3d_compound_body_child_shape(&end[i],decision.child_a,&sa) ||
               !ball_rigid3d_compound_body_child_shape(&end[j],decision.child_b,&sb) ||
               !ball_gjk_distance_3d(&sa,&sb,&config.distance_config,&distance) ||
               distance.kind==BALL_GJK_DISTANCE_3D_ITERATION_LIMIT) {
                *error="swept_endpoint_query_refused";return false;
            }
            bool endpoint_contact=distance.kind==BALL_GJK_DISTANCE_3D_TOUCHING ||
               distance.kind==BALL_GJK_DISTANCE_3D_OVERLAP ||
               distance.distance_m<=config.target_tolerance_m;
            /* Near the far side of a thin solid is not an endpoint landing.
             * The endpoint must also be near the FIRST impact along the path. */
            double after_impact=norm(ball_collision_geometry_vec3_sub(db,da))*(1-decision.toi_fraction);
            if(endpoint_contact && after_impact<=2*config.target_tolerance_m) continue;
            /* A tolerance cast can precede an exact support-plane landing by
             * roundoff. If exact contact lies beyond this interval, retain the
             * endpoint contact owner; never advance time past the output tick. */
            if(decision.response_normal_valid) {
                double closing=-ball_collision_geometry_vec3_dot(ball_collision_geometry_vec3_sub(b->body.velocity_mps,a->body.velocity_mps),decision.response_normal_from_a_to_b);
                double arrival=dt*decision.toi_fraction+decision.support_gap_m/closing;
                if(closing>0 && isfinite(arrival) && arrival>dt && endpoint_contact)continue;
            }
            if(!decision.response_normal_valid) {
                *error="swept_response_normal_unresolved";return false;
            }
            if(!impact->hit || decision.toi_fraction<impact->decision.toi_fraction)
                *impact=(BallRigidSceneSweepImpact){true,i,j,decision};
            continue;
        }
        if(decision.kind!=BALL_COLLISION_CONVEX_CAST_3D_NO_HIT &&
           decision.kind!=BALL_COLLISION_CONVEX_CAST_3D_INITIAL_TOUCHING &&
           decision.kind!=BALL_COLLISION_CONVEX_CAST_3D_INITIAL_OVERLAP) {
            *error="swept_classification_refused";return false;
        }
    }
    return true;
}
bool ball_rigid_scene_sweep_admit(const BallRigidSceneRuntime *s,
    const BallRigid3DCompoundConstraintWorld *w,double dt,
    BallCollisionVec3 increment,const char **error) {
    BallRigidSceneSweepImpact impact;
    if(!ball_rigid_scene_sweep_find(s,w,dt,increment,&impact,error)) return false;
    if(impact.hit) {*error="swept_response_required";return false;}
    return true;
}
