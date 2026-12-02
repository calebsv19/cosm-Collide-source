#include "session/collision_session_internal.h"
#include "physics/collision3d/collision_geometry_3d.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static BallCollisionVec3 rotate(BallCollisionQuat3D q, BallCollisionVec3 v) {
    const BallCollisionVec3 u = {q.x, q.y, q.z};
    const BallCollisionVec3 uv = ball_collision_geometry_vec3_cross(u, v);
    const BallCollisionVec3 uuv = ball_collision_geometry_vec3_cross(u, uv);
    return ball_collision_geometry_vec3_add(v, ball_collision_geometry_vec3_add(
        ball_collision_geometry_vec3_scale(uv, 2*q.w),
        ball_collision_geometry_vec3_scale(uuv, 2)));
}
static BallCollisionVec3 vertex_world(const BallRigid3DCompoundBody* b,
                                      size_t index, BallCollisionVec3 v) {
    const BallCollisionCompoundChild3D* child = &b->compound->children[index];
    const BallCollisionVec3 offset = ball_collision_geometry_vec3_sub(
        child->local_position_m, b->compound->local_center_of_mass_m);
    return ball_collision_geometry_vec3_add(b->body.position_m,
        rotate(b->body.orientation, ball_collision_geometry_vec3_add(offset,
            rotate(child->local_orientation, v))));
}
static bool same_edge(size_t a, size_t b, size_t c, size_t d) {
    return (a==c && b==d) || (a==d && b==c);
}
static bool feature_edge(const BallCollisionConvexAsset3D* asset, size_t face, int edge) {
    const size_t a = asset->faces[face].vertex_indices[edge];
    const size_t b = asset->faces[face].vertex_indices[(edge+1)%3];
    for (size_t other=0; other<asset->face_count; ++other) {
        if (other==face) continue;
        for (int j=0; j<3; ++j) {
            if (!same_edge(a,b,asset->faces[other].vertex_indices[j],
                    asset->faces[other].vertex_indices[(j+1)%3])) continue;
            if (other<face) return false;
            return ball_collision_geometry_vec3_dot(asset->faces[face].outward_normal,
                       asset->faces[other].outward_normal)<=0.999;
        }
    }
    return true;
}
static bool child_active(const BallRigidSeededCompoundRoomState3D* s, size_t child) {
    for (size_t i=0; i<s->latest_step.constraints_solved; ++i) {
        const BallRigid3DCompoundWorldConstraintResult* c=&s->latest_step.constraints[i];
        for (size_t p=0; p<c->contacts.contact_count; ++p) {
            const BallRigidCompoundContactPoint3D* point=&c->contacts.contacts[p];
            if ((c->body_a_id==s->bodies[0].body.id && point->child_a==child) ||
                (c->body_b_id==s->bodies[0].body.id && point->child_b==child)) return true;
        }
    }
    return false;
}
bool ball_session_snapshot_build(const BallRigidSeededCompoundRoomState3D* s,
                                uint64_t revision, double time_s,
                                const BallSessionSnapshot* previous,
                                BallSessionSnapshot* o) {
    if (!o || !ball_rigid_seeded_compound_room_3d_validate(s) ||
        !isfinite(time_s) || s->world.body_count!=BALL_SESSION_BODIES ||
        s->latest_step.constraints_solved>BALL_RIGID3D_COMPOUND_WORLD_MAX_CONSTRAINTS) return false;
    memset(o,0,sizeof(*o));
    o->revision=revision; o->tick=s->frame; o->seed=s->seed; o->next_seed=s->next_seed;
    o->simulation_time_s=time_s; o->fixed_dt_s=s->fixed_dt_s;
    o->descriptor_digest=s->descriptor_digest;
    o->state_digest=ball_rigid_seeded_compound_room_3d_state_digest(s);
    snprintf(o->profile,sizeof(o->profile),"%s",BALL_COLLISION_SESSION_PROFILE);
    snprintf(o->coordinate_system,sizeof(o->coordinate_system),"%s",s->coordinate_system);
    snprintf(o->calibration_id,sizeof(o->calibration_id),"%s",s->calibration_id);
    o->body_count=s->world.body_count; o->child_count=s->dynamic_compound->child_count;
    for (size_t b=0; b<o->body_count; ++b) o->bodies[b]=s->bodies[b].body;
    const BallRigid3DCompoundWorldStepResult* step=&s->latest_step;
    o->contact_sample_tick=step->frame;
    o->tested_pairs=step->tested_body_pairs; o->tested_child_pairs=step->tested_child_pairs;
    o->raw_contacts=step->raw_contacts; o->retained_contacts=step->retained_contacts;
    o->dropped_contacts=step->dropped_contacts; o->constraints_solved=step->constraints_solved;
    o->manifold_points=step->manifold_points;
    o->constraints_high_water=step->constraints_solved;
    o->contacts_high_water=step->retained_contacts;
    if (previous) {
        if (previous->constraints_high_water>o->constraints_high_water)
            o->constraints_high_water=previous->constraints_high_water;
        if (previous->contacts_high_water>o->contacts_high_water)
            o->contacts_high_water=previous->contacts_high_water;
    }
    o->maximum_penetration_m=s->maximum_penetration_m;
    o->maximum_position_correction_m=s->maximum_position_correction_m;
    o->maximum_kinetic_energy_j=s->maximum_kinetic_energy_j;
    o->contacted_wall_mask=s->contacted_wall_mask; o->contacted_child_mask=s->contacted_child_mask;
    o->contact_ticks=s->contact_frames; o->response_ticks=s->response_frames;
    o->first_floor_contact_tick=s->first_floor_contact_tick;
    o->support_candidate_ticks=s->support_candidate_ticks; o->sleeping_hold_ticks=s->sleeping_hold_ticks;
    o->sleep_entered_tick=s->sleep_entered_tick;
    o->finite_state=s->finite_state; o->room_contained=s->room_contained;
    o->direct_floor_support=s->direct_floor_support; o->floor_contact=s->floor_contact; o->sleeping=s->sleeping;
    for (size_t i=0; i<step->constraints_solved; ++i) {
        const BallRigid3DCompoundWorldConstraintResult* c=&step->constraints[i];
        if (c->contacts.contact_count>BALL_RIGID_COMPOUND_3D_MAX_CONTACTS) return false;
        for (size_t p=0; p<c->contacts.contact_count; ++p) {
            if (o->contact_count>=BALL_SESSION_CONTACTS) return false;
            const BallRigidCompoundContactPoint3D* point=&c->contacts.contacts[p];
            BallSessionContact* contact=&o->contacts[o->contact_count++];
            contact->body_a_id=c->body_a_id; contact->body_b_id=c->body_b_id;
            contact->child_a=point->child_a; contact->child_b=point->child_b;
            contact->feature_key=point->feature_key; contact->point_m=point->point_m;
            contact->normal_from_a_to_b=point->normal_from_a_to_b;
            contact->penetration_m=point->penetration_depth_m;
        }
    }
    const BallRigid3DCompoundBody* body=&s->bodies[0];
    for (size_t child=0; child<body->compound->child_count; ++child) {
        const BallCollisionConvexAsset3D* asset=body->compound->children[child].asset;
        const bool active=child_active(s,child);
        for (size_t face=0; face<asset->face_count; ++face) {
            if (o->triangle_count>=BALL_SESSION_TRIANGLES) return false;
            BallSessionTriangle* t=&o->triangles[o->triangle_count++];
            t->child=(uint32_t)child; t->active=active;
            for (int v=0; v<3; ++v) {
                const size_t index=asset->faces[face].vertex_indices[v];
                if (index>=asset->vertex_count) return false;
                t->vertices[v]=vertex_world(body,child,asset->local_vertices[index]);
                if (feature_edge(asset,face,v)) t->feature_edge_bits|=1u<<v;
            }
        }
    }
    return true;
}
