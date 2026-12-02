#ifndef BALL_BOUNCE_RIGID_COLLISION_TIMELINE_ARTIFACTS_H
#define BALL_BOUNCE_RIGID_COLLISION_TIMELINE_ARTIFACTS_H

#include "physics/rigid2d/rigid_collision_timeline_2d.h"

int write_rigid_collision_timeline_artifacts(
    const BallRigidCollisionTimelineSummary2D* summary,
    const char* output_dir);

#endif
