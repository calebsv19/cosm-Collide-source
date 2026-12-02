#ifndef BALL_COLLISION_SCENE_HOST_H
#define BALL_COLLISION_SCENE_HOST_H
#include "interop/collision_scene_owner.h"
typedef struct BallSceneControlHost BallSceneControlHost;
/* App-local domain dispatch; transport and receipts retain one implementation.
 * The caller owns context. Host copies these callbacks and owns no domain state. */
typedef struct BallControlDomain {
    const char* schema;
    const char* description;
    unsigned maximum_ticks;
    cJSON* (*status)(const void*);
    cJSON* (*snapshot)(const void*,unsigned);
    unsigned (*tick)(const void*);
    uint64_t (*revision)(const void*);
    bool (*step)(void*,unsigned);
    bool (*pause)(void*,bool);
    bool (*reset)(void*);
    const char* (*error)(const void*);
    cJSON* (*export_result)(const void*,const char*,uint64_t);
} BallControlDomain;
BallSceneControlHost* ball_scene_host_create_domain(void*,const BallControlDomain*,const char*,bool ui,bool control);
int ball_scene_host_stdio(BallSceneControlHost*);
BallSceneControlHost* ball_family_host_create(void* family,const char* output_root,bool ui,bool control);
/* The caller owns the native scene and invokes everything on that same thread. */
BallSceneControlHost* ball_scene_host_create(BallCollisionSceneOwner*,const char* output_root,bool ui);
/* Stop admission and preserve terminal accounting until destruction. */
void ball_scene_host_shutdown(BallSceneControlHost*);
void ball_scene_host_destroy(BallSceneControlHost*);
cJSON* ball_scene_host_ui_command(BallSceneControlHost*,const char* op,cJSON* args);
bool ball_scene_host_start_endpoint(BallSceneControlHost*);
void ball_scene_host_poll(BallSceneControlHost*);
bool ball_scene_host_job_running(const BallSceneControlHost*);
#endif
