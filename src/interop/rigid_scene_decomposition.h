#ifndef BALL_RIGID_SCENE_DECOMPOSITION_H
#define BALL_RIGID_SCENE_DECOMPOSITION_H
#include "interop/rigid_scene_assets.h"
/* Explicit existing BCR3D compiler-output intake; no online decomposition. */
bool ball_rigid_scene_decomposition_prepare(const char *request, const char *out,
                                            char *error, size_t capacity);
bool ball_rigid_scene_decomposition_load(const char *root, const char *id,
    BallRigidSceneAsset *out, char *error, size_t capacity);
#endif
