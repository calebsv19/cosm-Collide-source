#ifndef BALL_RIGID_SCENE_STATIC_SWEEP_H
#define BALL_RIGID_SCENE_STATIC_SWEEP_H
#include "physics/rigid3d/rigid_compound_body_3d.h"
#include "physics/rigid3d/rigid_compound_cast_decision_3d.h"
bool ball_rigid_scene_static_sweep_find(const BallRigid3DCompoundBody *,
                                        const BallRigid3DCompoundBody *,
                                        const BallRigid3DCompoundBody *,
                                        const BallRigid3DCompoundBody *,
                                        const BallCollisionConvexCastConfig3D *,
                                        BallRigidCompoundCastDecision3D *);
#endif
