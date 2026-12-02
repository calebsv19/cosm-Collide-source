#ifndef BALL_FAMILY_CONTROLS_H
#define BALL_FAMILY_CONTROLS_H
#include "app/ball_control_strip.h"
#include "interop/collision_family_owner.h"
#include "interop/collision_scene_host.h"
/* Actual app event route. NULL means no command; reply is caller-owned.
 * index is 0..4 only when a command was dispatched. Close/navigation stays in shell. */
cJSON* ball_collision_family_control_event(BallCollisionFamilyOwner*, BallSceneControlHost*,
    BallControlStrip*, const SDL_Event*, int* index);
#endif
