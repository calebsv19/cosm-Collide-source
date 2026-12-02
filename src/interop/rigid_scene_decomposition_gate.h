#ifndef BALL_RIGID_SCENE_DECOMPOSITION_GATE_H
#define BALL_RIGID_SCENE_DECOMPOSITION_GATE_H
#include "interop/rigid_scene_runtime.h"
bool ball_rigid_scene_source_regions_scaled(BallRigidSceneAsset*,double,const char*,char*,size_t);
bool ball_rigid_scene_source_regions(BallRigidSceneAsset *asset,char *error,size_t n);
void ball_rigid_scene_decomposition_energy_init(BallRigidSceneRuntime *owner);
bool ball_rigid_scene_decomposition_gate(const BallRigidSceneRuntime *owner,
    const BallRigid3DCompoundConstraintWorld *trial,const char **error);
#endif
