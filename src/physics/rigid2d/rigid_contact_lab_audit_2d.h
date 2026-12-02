#ifndef BALL_BOUNCE_RIGID_CONTACT_LAB_AUDIT_2D_H
#define BALL_BOUNCE_RIGID_CONTACT_LAB_AUDIT_2D_H

#include <stdbool.h>
#include <stddef.h>

#include "physics/rigid2d/rigid_random_scene_contact_audit_2d.h"

bool ball_rigid_contact_lab_audit_init(
    const char* lab_name,
    BallRigidRandomSceneContactAudit2D* out_audit);

bool ball_rigid_contact_lab_audit_write_summary(
    const BallRigidRandomSceneContactAudit2D* audit,
    char* buffer,
    size_t buffer_size);

#endif
