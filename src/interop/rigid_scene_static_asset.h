#ifndef BALL_RIGID_SCENE_STATIC_ASSET_H
#define BALL_RIGID_SCENE_STATIC_ASSET_H
#include "interop/rigid_scene_assets.h"
bool ball_rigid_scene_static_prepare(const char *, const char *, char *,
                                     size_t);
bool ball_rigid_scene_static_load(const char *, const char *,
                                  BallRigidSceneAsset *, char *, size_t);
#endif
