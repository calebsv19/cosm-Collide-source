#ifndef BALL_BOUNCE_RIGID_RUNTIME_INTERNAL_2D_H
#define BALL_BOUNCE_RIGID_RUNTIME_INTERNAL_2D_H

#include "physics/rigid2d/rigid_runtime_2d.h"

int ball_rigid_runtime_dynamic_body_id(const BallRigidRuntime2D* runtime);
const char* ball_rigid_runtime_body_label(int body_id);

#endif
