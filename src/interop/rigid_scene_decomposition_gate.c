#include "interop/rigid_scene_decomposition_gate.h"
#include "physics/collision3d/collision_representation_fixture_3d.h"
#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include "physics/collision3d/collision_convex_broadphase_3d.h"
#include "physics/collision3d/collision_convex_penetration_3d.h"
#include "physics/rigid3d/rigid_compound_body_validated_3d.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static BallCollisionVec3 rotate(BallCollisionQuat3D q,BallCollisionVec3 v) {
    BallCollisionVec3 u={q.x,q.y,q.z};
    BallCollisionVec3 a=ball_collision_geometry_vec3_cross(u,v);
    return ball_collision_geometry_vec3_add(v,ball_collision_geometry_vec3_add(
        ball_collision_geometry_vec3_scale(a,2*q.w),
        ball_collision_geometry_vec3_scale(ball_collision_geometry_vec3_cross(u,a),2)));
}
static double kinetic(const BallRigid3DCompoundConstraintWorld *w) {
    double sum=0;
    for(size_t i=0;i<w->body_count;i++) {
        const BallRigidBody3D *b=&w->bodies[i]->body;
        if(b->is_static)continue;
        BallCollisionQuat3D q=b->orientation;q.x=-q.x;q.y=-q.y;q.z=-q.z;
        BallCollisionVec3 a=rotate(q,b->angular_velocity_radps),v=b->velocity_mps;
        sum+=.5*(b->mass_kg*ball_collision_geometry_vec3_dot(v,v)+
            b->inertia_kg_m2.x*a.x*a.x+b->inertia_kg_m2.y*a.y*a.y+b->inertia_kg_m2.z*a.z*a.z);
    }
    return sum;
}
static bool imported(const BallRigidSceneAsset *a) {
    return a->approximate_collision || a->accepted || (a->exact&&(!strcmp(a->exact->metadata.calibration_id,"native_decomposition_v1")||(!strncmp(a->exact->metadata.calibration_id,"uniform_",8)||!strncmp(a->exact->metadata.calibration_id,"u2",2))));
}
bool ball_rigid_scene_source_regions(BallRigidSceneAsset *a,char *error,size_t n) {
    return ball_rigid_scene_source_regions_scaled(a,1,a->metadata.source_sha256,error,n);
}
bool ball_rigid_scene_source_regions_scaled(BallRigidSceneAsset *a,double scale,const char *parent_digest,char *error,size_t n) {
    const BallCollisionRepresentationFixture3D *ref=NULL;
    const BallCollisionRepresentationFixtureId3D ids[]={
        BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C2_U_CHANNEL,
        BALL_COLLISION_REPRESENTATION_FIXTURE_3D_C5_OPEN_END_WRENCH};
    for(size_t i=0;i<2;i++) {
        const BallCollisionRepresentationFixture3D *f=ball_collision_representation_fixture_3d_get(ids[i]);
        if(!strcmp(parent_digest,f->source_sha256))ref=f;
    }
    if(!ref)return true; /* No universal source-solid certificate is inferred. */
    a->source_regions=calloc(ref->reference_child_count,sizeof(*a->source_regions));
    if(!a->source_regions)goto failed;
    a->source_region_count=ref->reference_child_count;
    for(size_t i=0;i<a->source_region_count;i++) {
        BallCollisionRepresentationPoint2D polygon[20];size_t count=0;
        if(!ball_collision_representation_fixture_3d_reference_polygon(ref,i,polygon,20,&count))goto failed;
        BallCollisionVec3 points[40];
        for(size_t j=0;j<2*count;j++) {
            BallCollisionVec3 p={polygon[j%count].x*scale-a->frame.source_center_m.x,
                polygon[j%count].y*scale-a->frame.source_center_m.y,
                (j<count?-.5:.5)*ref->thickness_m*scale-a->frame.source_center_m.z};
            double v[]={p.x,p.y,p.z},out[3]={0};
            for(int k=0;k<3;k++)for(int l=0;l<3;l++)out[k]+=a->frame.principal_to_source.m[l][k]*v[l];
            points[j]=(BallCollisionVec3){out[0],out[1],out[2]};
        }
        BallCollisionConvexHullBuild3DFailure failure;char id[64];snprintf(id,sizeof(id),"source_region_%zu",i);
        if(!ball_collision_convex_hull_build_3d_from_points(id,points,2*count,&a->source_regions[i],&failure))goto failed;
    }
    return true;
failed:
    if(error&&n)snprintf(error,n,"decomposition_source_certificate_build");
    return false;
}
void ball_rigid_scene_decomposition_energy_init(BallRigidSceneRuntime *s) {
    bool any=false;
    for(size_t i=0;i<s->body_count;i++)for(size_t j=0;j<s->asset_count;j++)
        if(s->bodies[i].compound==&s->assets[j].compound)any|=imported(&s->assets[j]);
    if(!any)return;
    for(int k=0;k<3;k++)if(s->contract.gravity_mps2[k]!=0)return;
    /* An elastic isolated/static-authored system has no frictional or external
     * work. This certificate does not apply that invariant to dissipative lanes. */
    for(size_t i=0;i<s->body_count;i++) {
        const BallRigidBodyMaterial3D *m=&s->bodies[i].body.material;
        const CoreSceneRigidBinding *binding=&s->contract.bindings[s->binding_indices[i]];
        if(m->restitution!=1||m->friction!=0||binding->rolling_resistance_length_m!=0||binding->torsional_resistance_length_m!=0)return;
    }
    s->decomposition_energy_gate=true;
    s->decomposition_initial_energy_J=kinetic(s->world);
}
static const BallRigidSceneAsset *asset_for(const BallRigidSceneRuntime *s,int id) {
    for(size_t i=0;i<s->body_count;i++)if(s->bodies[i].body.id==id) {
        const char *name=s->contract.bindings[s->binding_indices[i]].asset_id;
        for(size_t j=0;j<s->asset_count;j++)if(!strcmp(name,s->assets[j].metadata.id))return &s->assets[j];
    }
    return NULL;
}
static bool shape(const BallRigidSceneAsset *a,const BallRigid3DCompoundBody *b,size_t part,BallGjkShape3D *out) {
    if(!a->source_region_count)return ball_rigid3d_compound_body_child_shape_after_validation(b,part,out);
    *out=ball_gjk_shape_3d_convex_asset(&a->source_regions[part],b->body.position_m,b->body.orientation);
    return ball_gjk_shape_3d_validate(out);
}
bool ball_rigid_scene_decomposition_gate(const BallRigidSceneRuntime *s,
    const BallRigid3DCompoundConstraintWorld *w,const char **error) {
    bool any=s->decomposition_energy_gate;
    for(size_t i=0;i<s->asset_count;i++)any|=s->assets[i].source_region_count>0;
    if(!any)return true;
    /* This witness batch never mutates bodies or source geometry. Establish
     * full validation once before collecting its child-pair comparisons. */
    for(size_t i=0;i<w->body_count;i++)
        if(!ball_rigid3d_compound_body_validate(w->bodies[i])) {
            *error="decomposition_source_state";return false;
        }
    /* Exact source regions are passive witnesses. The original compiler
     * collision children, caches and impulses are never replaced or projected. */
    for(size_t i=0;i<w->body_count;i++)for(size_t j=i+1;j<w->body_count;j++) {
        const BallRigid3DCompoundBody *a=w->bodies[i],*b=w->bodies[j];
        if(a->body.is_static&&b->body.is_static)continue;
        const BallRigidSceneAsset *aa=asset_for(s,a->body.id),*bb=asset_for(s,b->body.id);
        if(!aa||!bb){*error="decomposition_source_owner";return false;}
        if(!aa->source_region_count&&!bb->source_region_count)continue;
        size_t na=aa->source_region_count?aa->source_region_count:a->compound->child_count;
        size_t nb=bb->source_region_count?bb->source_region_count:b->compound->child_count;
        for(size_t x=0;x<na;x++)for(size_t y=0;y<nb;y++) {
            BallGjkShape3D sa,sb;BallCollisionAabb3D ba,bc;BallConvexPenetrationResult3D hit;
            *error="decomposition_source_query_refused";
            if(!shape(aa,a,x,&sa)||!shape(bb,b,y,&sb)||
               !ball_collision_convex_broadphase_3d_shape_aabb(&sa,0,&ba)||
               !ball_collision_convex_broadphase_3d_shape_aabb(&sb,0,&bc))return false;
            if(!ball_collision_convex_broadphase_3d_aabb_overlap(&ba,&bc))continue;
            if(!ball_convex_penetration_3d(&sa,&sb,0,&hit)||hit.kind==BALL_CONVEX_PENETRATION_3D_ITERATION_LIMIT)return false;
            if(hit.kind==BALL_CONVEX_PENETRATION_3D_OVERLAP&&hit.penetration_depth_m>.002) {
                *error="decomposition_source_overlap";return false;
            }
        }
    }
    if(s->decomposition_energy_gate) {
        double current=kinetic(w),reference=s->decomposition_initial_energy_J;
        if(!isfinite(current)||fabs(current-reference)>.001*fmax(reference,1e-12)) {
            *error="decomposition_elastic_energy";return false;
        }
    }
    return true;
}
