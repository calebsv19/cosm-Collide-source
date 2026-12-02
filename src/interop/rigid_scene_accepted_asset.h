#include "physics/collision3d/collision_source_capacity_3d.h"
#ifndef BALL_RIGID_SCENE_ACCEPTED_ASSET_H
#define BALL_RIGID_SCENE_ACCEPTED_ASSET_H
#include "interop/rigid_scene_assets.h"
/* Opt-in intake of source-bound, physically accepted v4 producer assets.
 * Legacy preparation limits and the runtime's 496-candidate gate are unchanged. */
#define BALL_RIGID_SCENE_ACCEPTED_BYTES BALL_COLLISION_SOURCE_PROFILE_MAX_BYTES
bool ball_rigid_scene_accepted_prepare(const char*,const char*,char*,size_t);
bool ball_rigid_scene_accepted_load(const char*,const char*,BallRigidSceneAsset*,char*,size_t);
#endif
