#ifndef BALL_COLLISION_SCENE_OWNER_H
#define BALL_COLLISION_SCENE_OWNER_H
#include <stdbool.h>
#include <stdint.h>
#include "physics/rigid3d/rigid_compound_scene_pair_room_3d.h"
#include "artifacts/compound_scene_z_up_producer_v2_3d.h"
#include "core_sim.h"
#include "cJSON.h"
#define BALL_SCENE_SCHEMA "ball_collision_scene_v1"
#define BALL_SCENE_CACHE_SCHEMA "ball_collision_pose_contacts_v1"
#define BALL_SCENE_LIMIT 720
#define BALL_SCENE_EVENT_LIMIT 16384
#ifndef BALL_SCENE_ENGINE_SHA256
#error "The scene owner requires a bound engine identity"
#endif
/* App-local finite owner. All operations belong to one caller thread. */
typedef struct BallCollisionSceneOwner BallCollisionSceneOwner;
BallCollisionSceneOwner* ball_collision_scene_owner_create(const char* root,const char* runtime_path);
void ball_collision_scene_owner_destroy(BallCollisionSceneOwner*);
const char* ball_collision_scene_owner_error(void);
bool ball_collision_scene_owner_advance(BallCollisionSceneOwner*,double dt);
bool ball_collision_scene_owner_source_frame(const BallCollisionSceneOwner*,unsigned,BallCollisionPrincipalFrame3D*);
bool ball_collision_scene_owner_step(BallCollisionSceneOwner*,unsigned ticks);
bool ball_collision_scene_owner_reset(BallCollisionSceneOwner*);
bool ball_collision_scene_owner_pause(BallCollisionSceneOwner*,bool paused);
cJSON* ball_collision_scene_owner_snapshot(const BallCollisionSceneOwner*,unsigned tick);
cJSON* ball_collision_scene_owner_status(const BallCollisionSceneOwner*);
cJSON* ball_collision_scene_owner_cache(const BallCollisionSceneOwner*);
bool ball_collision_scene_owner_producer(const BallCollisionSceneOwner*,BallCompoundSceneZUpProducerV2_3D*);
/* Test-only fault injection is absent from ordinary product linkage. */
#ifdef BALL_SCENE_TESTING
void ball_collision_scene_owner_inject_reset_fault(BallCollisionSceneOwner*,bool fail);
void ball_collision_scene_owner_inject_publication_fault(BallCollisionSceneOwner*,unsigned tick);
#endif
unsigned ball_collision_scene_owner_tick(const BallCollisionSceneOwner*);
uint64_t ball_collision_scene_owner_revision(const BallCollisionSceneOwner*);
bool ball_collision_scene_owner_faulted(const BallCollisionSceneOwner*);
cJSON* ball_collision_scene_fixture(const char* root);
cJSON* ball_scene_json_parse(const char* bytes);
char* ball_scene_read_file(const char* path,size_t limit);
void ball_scene_json_u64(cJSON*,const char*,uint64_t);
cJSON* ball_scene_vec_json(BallCollisionVec3);
#endif
