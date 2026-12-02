#ifndef BALL_RIGID_SCENE_SPHERE_H
#define BALL_RIGID_SCENE_SPHERE_H
#include "interop/rigid_scene_assets.h"
/* Explicit analytic collider plus separately verified inscribed visible mesh. */
#define BALL_RIGID_SPHERE_MAGIC "BALL_RIGID_ANALYTIC_SPHERE_V1\n"
bool ball_rigid_scene_sphere_apply(BallRigidSceneAsset *asset,double radius_m);
bool ball_rigid_scene_sphere_record(const BallRigidSceneAsset *asset,char *bytes,size_t size);
#endif
