#ifndef BALL_COLLISION_FAMILY_OWNER_H
#define BALL_COLLISION_FAMILY_OWNER_H
#include "physics/rigid3d/rigid_multi_sphere_runtime_3d.h"
#include "physics/rigid3d/rigid_box_box_dynamic_runtime_3d.h"
#include "core_sim.h"
#include "cJSON.h"
#include <stdint.h>
#define BALL_FAMILY_SCHEMA "ball_collision_family_v1"
#define BALL_FAMILY_LIMIT 2400u
#define BALL_FAMILY_STEP_LIMIT 32u
/* App-owned preset worlds. All calls occur on the owner's single caller thread.
 * Snapshots are caller-owned copies; no mutable native pointers escape. */
typedef enum BallCollisionFamilyKind {
    BALL_FAMILY_MULTI_SPHERE = 1,
    BALL_FAMILY_DYNAMIC_BOX_PAIR = 2
} BallCollisionFamilyKind;
typedef struct BallCollisionFamilyOwner BallCollisionFamilyOwner;
typedef struct BallCollisionFamilyFrame {
    unsigned tick, body_count;
    BallRigidBody3D bodies[4];
    int pair_contacts, wall_contacts, angular_responses, containment_violations;
    double total_pair_impulse_kg_mps;
    bool has_pair_contact;
    int pair_contact_tick, contact_body_a_id, contact_body_b_id;
    BallCollisionVec3 contact_point_m, normal_for_a;
    double penetration_m, normal_impulse_kg_mps;
} BallCollisionFamilyFrame;
BallCollisionFamilyOwner* ball_collision_family_create(const char* profile);
void ball_collision_family_destroy(BallCollisionFamilyOwner*);
bool ball_collision_family_step(BallCollisionFamilyOwner*,unsigned ticks);
bool ball_collision_family_advance(BallCollisionFamilyOwner*,double frame_dt);
bool ball_collision_family_pause(BallCollisionFamilyOwner*,bool paused);
bool ball_collision_family_replay(BallCollisionFamilyOwner*);
bool ball_collision_family_frame(const BallCollisionFamilyOwner*,unsigned tick,BallCollisionFamilyFrame*);
bool ball_collision_family_spheres_copy(const BallCollisionFamilyOwner*,BallRigid3DMultiSphereRuntimeState*);
bool ball_collision_family_boxes_copy(const BallCollisionFamilyOwner*,BallRigid3DBoxBoxDynamicRuntimeState*);
cJSON* ball_collision_family_status(const BallCollisionFamilyOwner*);
cJSON* ball_collision_family_snapshot(const BallCollisionFamilyOwner*,unsigned tick);
unsigned ball_collision_family_tick(const BallCollisionFamilyOwner*);
uint64_t ball_collision_family_revision(const BallCollisionFamilyOwner*);
const char* ball_collision_family_error(const BallCollisionFamilyOwner*);
#ifdef BALL_FAMILY_TESTING
void ball_collision_family_inject_step_fault(BallCollisionFamilyOwner*,unsigned tick);
void ball_collision_family_inject_replay_fault(BallCollisionFamilyOwner*,bool fail);
#endif
#endif
