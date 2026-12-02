#ifndef BALL_RIGID_SCENE_PROXY_ASSET_H
#define BALL_RIGID_SCENE_PROXY_ASSET_H
#include "interop/rigid_scene_assets.h"
bool ball_rigid_scene_proxy_load(const char *root, const char *id,
                                 const char *policy, BallRigidSceneAsset *out,
                                 char *error, size_t size);
cJSON *ball_rigid_scene_proxy_metadata(const BallRigidSceneAsset *asset);
#endif
