// SPDX-License-Identifier: Apache-2.0
#ifndef BALL_RIGID_RANDOM_SCENE_CONTACT_AUDIT_FRAME_BMP_H
#define BALL_RIGID_RANDOM_SCENE_CONTACT_AUDIT_FRAME_BMP_H

#include "physics/rigid2d/rigid_random_scene_contact_audit_2d.h"

int write_rigid_random_scene_contact_audit_frame_bmp(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame,
    const char* output_path);

#endif
