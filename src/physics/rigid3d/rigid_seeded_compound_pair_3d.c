#include "physics/rigid3d/rigid_seeded_compound_pair_3d.h"

#include <math.h>
#include <string.h>

#include "physics/collision3d/collision_representation_fixture_3d.h"
#include "physics/collision3d/collision_representation_installed_3d.h"
#include "physics/collision3d/collision_convex_hull_build_3d.h"
#include "physics/rigid3d/rigid_generated_scene_execution_3d.h"
#include "physics/rigid3d/rigid_generated_scene_generator_3d.h"

static double dot(BallCollisionVec3 a, BallCollisionVec3 b) {
    return a.x*b.x+a.y*b.y+a.z*b.z;
}
static double length(BallCollisionVec3 v) { return sqrt(dot(v,v)); }
static BallCollisionVec3 sub(BallCollisionVec3 a, BallCollisionVec3 b) {
    return (BallCollisionVec3){a.x-b.x,a.y-b.y,a.z-b.z};
}
static double energy(const BallRigid3DCompoundBody* b) {
    const BallRigidBody3D* body=&b->body;
    return .5*body->mass_kg*dot(body->velocity_mps,body->velocity_mps)+
        .5*(body->inertia_kg_m2.x*body->angular_velocity_radps.x*body->angular_velocity_radps.x+
            body->inertia_kg_m2.y*body->angular_velocity_radps.y*body->angular_velocity_radps.y+
            body->inertia_kg_m2.z*body->angular_velocity_radps.z*body->angular_velocity_radps.z);
}
static double pair_energy(const BallRigidSeededCompoundPairState3D* s) {
    return energy(&s->bodies[0])+energy(&s->bodies[1]);
}
static uint64_t hash_u64(uint64_t h, uint64_t value) {
    for (unsigned i=0;i<8;++i) { h^=(unsigned char)(value>>(i*8)); h*=UINT64_C(1099511628211); }
    return h;
}
static uint64_t hash_double(uint64_t h, double value) {
    uint64_t bits = 0;
    memcpy(&bits, &value, sizeof(bits));
    return hash_u64(h, bits);
}
static uint64_t candidate_seed(uint64_t seed, unsigned attempt) {
    BallRigidGeneratedScenePrng3D p; ball_rigid_generated_scene_prng_3d_seed(&p,seed);
    for (unsigned i=0;i<=attempt;++i) (void)ball_rigid_generated_scene_prng_3d_next_u64(&p);
    return ball_rigid_generated_scene_prng_3d_next_u64(&p);
}
static bool build_box_asset(const char* id, BallCollisionVec3 half,
    BallCollisionConvexAsset3D* convex, BallCollisionCompoundAsset3D* compound) {
    const BallCollisionVec3 points[8]={{-half.x,-half.y,-half.z},{half.x,-half.y,-half.z},{half.x,half.y,-half.z},{-half.x,half.y,-half.z},{-half.x,-half.y,half.z},{half.x,-half.y,half.z},{half.x,half.y,half.z},{-half.x,half.y,half.z}};
    BallCollisionConvexHullBuild3DFailure hf;
    if(!ball_collision_convex_hull_build_3d_from_points(id,points,8,convex,&hf))return false;
    BallCollisionCompoundChild3D child={.child_id="seeded_pair_room_box",.asset=convex,.local_orientation={1,0,0,0}};
    BallCollisionCompoundAsset3DFailure cf;
    return ball_collision_compound_asset_3d_build(id,&child,1,true,compound,&cf);
}
static bool add_room(BallRigidSeededCompoundPairState3D* s) {
    if(!build_box_asset("seeded_pair_room_floor",(BallCollisionVec3){8,.5,6},&s->room_convex[0],&s->room_compound[0])||
       !build_box_asset("seeded_pair_room_x",(BallCollisionVec3){.5,5,6},&s->room_convex[1],&s->room_compound[1])||
       !build_box_asset("seeded_pair_room_z",(BallCollisionVec3){8,5,.5},&s->room_convex[2],&s->room_compound[2]))return false;
    const BallCollisionVec3 centers[6]={{0,-.5,0},{0,10.5,0},{-8.5,5,0},{8.5,5,0},{0,5,-6.5},{0,5,6.5}};const size_t assets[6]={0,0,1,1,2,2};
    for(size_t i=0;i<6;++i)if(!ball_rigid3d_compound_body_init_static(&s->bodies[i+2],BALL_RIGID_SEEDED_COMPOUND_PAIR_ROOM_WALL_BODY_ID_BASE_3D+(int)i,&s->room_compound[assets[i]],centers[i],ball_collision_quat3d_identity(),ball_rigid_body_material_3d(.42,.36)))return false;
    for(size_t i=0;i<6;++i)if(!ball_rigid3d_compound_constraint_world_add_body(&s->world,&s->bodies[i+2]))return false;
    return true;
}
static bool load_artifacts(BallRigidSeededCompoundPairState3D* s) {
    for (size_t i=0;i<BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D;++i) {
        ball_collision_representation_artifact_3d_init(&s->artifacts[i]);
        s->artifact_pointers[i]=&s->artifacts[i];
        const BallCollisionRepresentationFixture3D* fixture=
            ball_collision_representation_fixture_3d_get((BallCollisionRepresentationFixtureId3D)i);
        BallCollisionRepresentationInstalledFailure3D failure;
        if (!fixture || !ball_collision_representation_installed_3d_load(
                s->asset_root,fixture->calibration_id,"compiler_output",&s->artifacts[i],&failure)) return false;
    }
    return ball_rigid_generated_scene_catalog_3d_build(
        BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT,
        s->artifact_pointers,&s->catalog);
}
static bool build_live_world(BallRigidSeededCompoundPairState3D* s) {
    for (size_t i=0;i<2;++i) {
        const BallRigidGeneratedSceneBodyDescriptor3D* d=&s->descriptor.bodies[i];
        const BallCollisionRepresentationArtifact3D* a=NULL;
        for (size_t j=0;j<BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D;++j)
            if (!strcmp(s->artifacts[j].metadata.calibration_id,d->shape.calibration_id)) a=&s->artifacts[j];
        if (!a || !ball_rigid3d_compound_body_init_dynamic(&s->bodies[i],d->body_id,
                &a->owned.compound,d->position_m,d->linear_velocity_mps,d->mass_kg,
                ball_rigid_body_material_3d(d->restitution,d->friction))) return false;
        s->bodies[i].body.orientation=d->orientation;
        s->bodies[i].body.angular_velocity_radps=d->angular_velocity_radps;
        if (s->room_enabled)
            s->bodies[i].body.position_m.y += 5.0;
    }
    ball_rigid3d_compound_constraint_world_init(&s->world);
    if (!ball_rigid3d_compound_constraint_world_add_body(&s->world,&s->bodies[0]) ||
        !ball_rigid3d_compound_constraint_world_add_body(&s->world,&s->bodies[1])) return false;
    if(s->room_enabled&&!add_room(s))return false;
    s->world_config=ball_rigid3d_compound_world_legacy_y_up_config();
    const double r=fmax(.01,fmin(s->descriptor.bodies[0].shape.bounding_radius_m,
                                  s->descriptor.bodies[1].shape.bounding_radius_m));
    s->world_config.contact_anchor_scale=s->world_config.pair_solver.contact_anchor_scale=r;
    s->world_config.child_aabb_padding_m=fmax(1e-10,r*1e-8);
    s->world_config.pair_solver.position_slop_m=r*.0005;
    s->world_config.pair_solver.max_position_correction_m=r*.05;
    s->world_config.deep_overlap_threshold_m=r*.05;
    s->world_config.split_max_correction_m=r*.025;
    s->world_config.finalize_static_overlap_velocity=false;
    s->fixed_dt_s=s->descriptor.fixed_dt_s;
    s->initial_kinetic_energy_j=pair_energy(s);
    s->maximum_kinetic_energy_j=s->initial_kinetic_energy_j;
    return true;
}
static bool configure(BallRigidSeededCompoundPairState3D* s,uint64_t seed) {
    s->seed=seed;
    BallRigidGeneratedScenePrng3D p; ball_rigid_generated_scene_prng_3d_seed(&p,seed);
    s->next_seed=ball_rigid_generated_scene_prng_3d_next_u64(&p);
    if (!load_artifacts(s)) return false;
    for (unsigned attempt=0;attempt<BALL_RIGID_SEEDED_COMPOUND_PAIR_ADMISSION_ATTEMPTS_3D;++attempt) {
        BallRigidGeneratedSceneGeneratorConfig3D config=
            ball_rigid_generated_scene_generator_default_config_3d(candidate_seed(seed,attempt),
                BALL_COLLISION_REPRESENTATION_ROLE_3D_COMPILER_OUTPUT);
        BallRigidGeneratedSceneFailure3D generation_failure;
        BallRigidGeneratedSceneExecutionResult3D evidence;
        ball_rigid_generated_scene_execution_result_3d_init(&evidence);
        const bool generated=ball_rigid_generated_scene_generate_3d(&config,&s->catalog,
            &s->descriptor,&generation_failure);
        const bool executed=generated && ball_rigid_generated_scene_execute_3d(
            &s->descriptor,s->artifact_pointers,false,&evidence);
        if (executed && evidence.accepted && evidence.evidence.exact_initial_separation &&
            evidence.evidence.response_velocity_change && evidence.evidence.response_angular_change &&
            evidence.evidence.provenance_complete) {
            s->admission_attempts=attempt+1; s->descriptor_digest=s->descriptor.descriptor_digest;
            s->execution_digest=evidence.execution_digest; s->initial_separation_verified=true;
            s->response_verified=true; s->provenance_verified=true;
            ball_rigid_generated_scene_execution_result_3d_free(&evidence);
            return build_live_world(s);
        }
        ball_rigid_generated_scene_execution_result_3d_free(&evidence);
    }
    return false;
}
bool ball_rigid_seeded_compound_pair_3d_profile(const char* p) {
    return p && (!strcmp(p,BALL_RIGID_SEEDED_COMPOUND_PAIR_PROFILE_3D)||!strcmp(p,BALL_RIGID_SEEDED_COMPOUND_PAIR_ROOM_PROFILE_3D));
}
bool ball_rigid_seeded_compound_pair_3d_init(const char* root,uint64_t seed,
    BallRigidSeededCompoundPairState3D* s) {
    return ball_rigid_seeded_compound_pair_3d_init_for_profile(root,BALL_RIGID_SEEDED_COMPOUND_PAIR_PROFILE_3D,seed,s);
}
bool ball_rigid_seeded_compound_pair_3d_init_for_profile(const char* root,const char* profile,uint64_t seed,
    BallRigidSeededCompoundPairState3D* s) {
    if (!root||!root[0]||!s||!ball_rigid_seeded_compound_pair_3d_profile(profile)) return false;
    memset(s,0,sizeof(*s));
    if (strlen(root)>=sizeof(s->asset_root)) return false;
    strcpy(s->asset_root,root);
    s->room_enabled=!strcmp(profile,BALL_RIGID_SEEDED_COMPOUND_PAIR_ROOM_PROFILE_3D);
    if (!configure(s,seed)) { ball_rigid_seeded_compound_pair_3d_free(s); return false; }
    s->finite_state=true; s->room_contained=true; s->initialized=true; return ball_rigid_seeded_compound_pair_3d_validate(s);
}
bool ball_rigid_seeded_compound_pair_3d_reset(BallRigidSeededCompoundPairState3D* s,uint64_t seed) {
    if (!s||!s->asset_root[0]) return false; char root[sizeof(s->asset_root)]; strcpy(root,s->asset_root);
    const bool room=s->room_enabled; ball_rigid_seeded_compound_pair_3d_free(s); return ball_rigid_seeded_compound_pair_3d_init_for_profile(root,room?BALL_RIGID_SEEDED_COMPOUND_PAIR_ROOM_PROFILE_3D:BALL_RIGID_SEEDED_COMPOUND_PAIR_PROFILE_3D,seed,s);
}
bool ball_rigid_seeded_compound_pair_3d_step(BallRigidSeededCompoundPairState3D* s) {
    if (!ball_rigid_seeded_compound_pair_3d_validate(s)) return false;
    BallCollisionVec3 v[2],w[2];
    for(size_t i=0;i<2;++i) { v[i]=s->bodies[i].body.velocity_mps; w[i]=s->bodies[i].body.angular_velocity_radps;
        s->bodies[i].body.position_m=ball_collision_geometry_vec3_add(s->bodies[i].body.position_m,
            ball_collision_geometry_vec3_scale(v[i],s->fixed_dt_s));
        if(!ball_rigid_body_integrate_orientation_3d(&s->bodies[i].body,s->fixed_dt_s)) return false; }
    if(!ball_rigid3d_compound_constraint_world_step(&s->world,s->frame+1,&s->world_config,&s->latest_step)) return false;
    ++s->frame; s->maximum_penetration_m=fmax(s->maximum_penetration_m,s->latest_step.maximum_penetration_m);
    s->maximum_position_correction_m=fmax(s->maximum_position_correction_m,s->latest_step.maximum_split_correction_m);
    s->capacity_pressure|=s->latest_step.capacity_pressure||s->latest_step.dropped_contacts>0;
    if(s->room_enabled){for(size_t i=0;i<2;++i){BallCollisionVec3 p=s->bodies[i].body.position_m;s->room_contained&=p.x>-9.0&&p.x<9.0&&p.y>-1.0&&p.y<11.0&&p.z>-7.0&&p.z<7.0;}}
    if(s->latest_step.constraints_solved) ++s->contact_frames;
    for(size_t c=0;c<s->latest_step.constraints_solved;++c) { const BallRigid3DCompoundWorldConstraintResult* q=&s->latest_step.constraints[c];
        s->maximum_position_correction_m=fmax(s->maximum_position_correction_m,q->solver.position_correction_m);
        for(size_t j=0;j<q->contacts.contact_count;++j) { const BallRigidCompoundContactPoint3D* x=&q->contacts.contacts[j];
            if(x->child_a<64)s->contacted_child_masks[0]|=UINT64_C(1)<<x->child_a;
            if(x->child_b<64)s->contacted_child_masks[1]|=UINT64_C(1)<<x->child_b; }}
    for(size_t i=0;i<2;++i) { const double dv=length(sub(s->bodies[i].body.velocity_mps,v[i])); const double dw=length(sub(s->bodies[i].body.angular_velocity_radps,w[i]));
        s->maximum_linear_response_mps=fmax(s->maximum_linear_response_mps,dv); s->maximum_angular_response_radps=fmax(s->maximum_angular_response_radps,dw); if(dv>1e-8||dw>1e-8)++s->response_frames; }
    s->maximum_kinetic_energy_j=fmax(s->maximum_kinetic_energy_j,pair_energy(s));
    s->finite_state=isfinite(s->maximum_kinetic_energy_j)&&ball_rigid3d_compound_body_validate(&s->bodies[0])&&ball_rigid3d_compound_body_validate(&s->bodies[1]);
    return s->finite_state&&!s->capacity_pressure&&s->room_contained;
}
bool ball_rigid_seeded_compound_pair_3d_validate(const BallRigidSeededCompoundPairState3D* s) {
    return s&&s->initialized&&s->asset_root[0]&&s->fixed_dt_s==1.0/240.0&&s->descriptor_digest&&s->execution_digest&&s->initial_separation_verified&&s->response_verified&&s->provenance_verified&&s->finite_state&&!s->capacity_pressure&&s->room_contained&&ball_rigid3d_compound_constraint_world_validate(&s->world);
}
uint64_t ball_rigid_seeded_compound_pair_3d_state_digest(const BallRigidSeededCompoundPairState3D* s) {
    if(!s)return 0; uint64_t h=UINT64_C(1469598103934665603); h=hash_u64(h,s->seed); h=hash_u64(h,s->descriptor_digest); h=hash_u64(h,s->execution_digest); h=hash_u64(h,s->frame);
    for(size_t i=0;i<2;++i){ const BallRigidBody3D* b=&s->bodies[i].body; h=hash_double(h,b->position_m.x); h=hash_double(h,b->position_m.y); h=hash_double(h,b->position_m.z); h=hash_double(h,b->velocity_mps.x); h=hash_double(h,b->velocity_mps.y); h=hash_double(h,b->velocity_mps.z); }
    return h;
}
void ball_rigid_seeded_compound_pair_3d_free(BallRigidSeededCompoundPairState3D* s) {
    if(!s)return; for(size_t i=0;i<BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D;++i) ball_collision_representation_artifact_3d_free(&s->artifacts[i]); memset(s,0,sizeof(*s));
}
