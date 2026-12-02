#ifndef BALL_RIGID_SCENE_UNIFORM_ASSET_H
#define BALL_RIGID_SCENE_UNIFORM_ASSET_H
#include "interop/rigid_scene_assets.h"
/* Three curated derived profiles only; nonuniform/arbitrary mesh scaling refuses. */
bool ball_rigid_scene_uniform_prepare(const char *request, const char *out,
                                      char *error, size_t size);
bool ball_rigid_scene_uniform_load(const char *root, const char *id,
                                   BallRigidSceneAsset *out, char *error, size_t size);
#endif
