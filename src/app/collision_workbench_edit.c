#include "app/collision_workbench.h"
#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static const char *const labels[BALL_WORKBENCH_FIELDS] = {
    "Experiment title",  "Position X (m)",    "Position Y (m)",
    "Position Z (m)",    "Quaternion W",      "Quaternion X",
    "Quaternion Y",      "Quaternion Z",      "Velocity X (m/s)",
    "Velocity Y (m/s)",  "Velocity Z (m/s)",  "Angular X (rad/s)",
    "Angular Y (rad/s)", "Angular Z (rad/s)", "Friction (0..2)",
    "Restitution (0..1)"};
const char *ball_workbench_field_label(size_t i) {
    return i < BALL_WORKBENCH_FIELDS ? labels[i] : "";
}
void ball_workbench_edit_begin(BallWorkbench *w) {
    if (ball_collision_session_experiment(w->session, &w->draft))
        return;
    w->draft_revision = w->snapshot->revision;
    w->error_field = -1;
    const BallRigidBody3D *b = &w->draft.bodies[0].initial;
    const double values[] = {b->position_m.x,
                             b->position_m.y,
                             b->position_m.z,
                             b->orientation.w,
                             b->orientation.x,
                             b->orientation.y,
                             b->orientation.z,
                             b->velocity_mps.x,
                             b->velocity_mps.y,
                             b->velocity_mps.z,
                             b->angular_velocity_radps.x,
                             b->angular_velocity_radps.y,
                             b->angular_velocity_radps.z,
                             b->material.friction,
                             b->material.restitution};
    snprintf(w->fields[0], sizeof(w->fields[0]), "%s", w->draft.title);
    for (size_t i = 1; i < BALL_WORKBENCH_FIELDS; i++)
        snprintf(w->fields[i], sizeof(w->fields[i]), "%.17g", values[i - 1]);
}
/* Decimal grammar before strtod excludes NaN/Inf/hex and incomplete input.
 * C programs start in the C numeric locale; no application locale mutation. */
static bool number(const char *s, double *out) {
    while (isspace((unsigned char)*s))
        s++;
    const char *p = s;
    if (*p == '+' || *p == '-')
        p++;
    bool digits = false;
    while (isdigit((unsigned char)*p)) {
        digits = true;
        p++;
    }
    if (*p == '.') {
        p++;
        while (isdigit((unsigned char)*p)) {
            digits = true;
            p++;
        }
    }
    if (!digits)
        return false;
    if (*p == 'e' || *p == 'E') {
        p++;
        if (*p == '+' || *p == '-')
            p++;
        if (!isdigit((unsigned char)*p))
            return false;
        while (isdigit((unsigned char)*p))
            p++;
    }
    while (isspace((unsigned char)*p))
        p++;
    if (*p)
        return false;
    errno = 0;
    char *end;
    double v = strtod(s, &end);
    if (errno == ERANGE || !isfinite(v))
        return false;
    *out = v;
    return true;
}
BallSessionError ball_workbench_edit_apply(BallWorkbench *w) {
    if (w->modal != BALL_WB_EDIT_MODAL)
        return BALL_SESSION_INVALID_ARGUMENT;
    BallCollisionExperiment e = w->draft;
    double v[15];
    w->error_field = -1;
    if (!w->fields[0][0]) {
        w->error_field = 0;
        ball_workbench_message(w, true, "Experiment title cannot be empty");
        return BALL_SESSION_INVALID_ARGUMENT;
    }
    for (size_t i = 1; i < BALL_WORKBENCH_FIELDS; i++)
        if (!number(w->fields[i], &v[i - 1])) {
            char error[256];
            snprintf(error, sizeof(error), "%s: enter a finite decimal value",
                     labels[i]);
            ball_workbench_message(w, true, error);
            w->error_field = (int)i;
            return BALL_SESSION_INVALID_ARGUMENT;
        }
    snprintf(e.title, sizeof(e.title), "%s", w->fields[0]);
    BallRigidBody3D *b = &e.bodies[0].initial;
    b->position_m = (BallCollisionVec3){v[0], v[1], v[2]};
    b->orientation = (BallCollisionQuat3D){v[3], v[4], v[5], v[6]};
    b->velocity_mps = (BallCollisionVec3){v[7], v[8], v[9]};
    b->angular_velocity_radps = (BallCollisionVec3){v[10], v[11], v[12]};
    b->material.friction = v[13];
    b->material.restitution = v[14];
    for (int i = 7; i < 13; i++)
        if (fabs(v[i]) > 10) {
            w->error_field = i + 1;
            ball_workbench_message(w, true,
                                   "Linear/angular velocity components must be "
                                   "between -10 and 10 in the labeled units");
            return BALL_SESSION_INVALID_ARGUMENT;
        }
    if (v[13] < 0 || v[13] > 2 || v[14] < 0 || v[14] > 1) {
        w->error_field = v[13] < 0 || v[13] > 2 ? 14 : 15;
        ball_workbench_message(
            w, true, "Friction must be 0..2; restitution must be 0..1");
        return BALL_SESSION_INVALID_ARGUMENT;
    }
    const double norm = v[3] * v[3] + v[4] * v[4] + v[5] * v[5] + v[6] * v[6];
    if (!isfinite(norm) || fabs(norm - 1) > 1e-12) {
        w->error_field = 4;
        ball_workbench_message(
            w, true,
            "Quaternion must have unit length; values are never "
            "silently normalized");
        return BALL_SESSION_INVALID_ARGUMENT;
    }
    BallSessionError error =
        ball_collision_session_edit(w->session, w->draft_revision, &e);
    if (error) {
        char text[256];
        snprintf(
            text, sizeof(text),
            "Edit rejected: %s. Initial geometry must fit inside the room.",
            ball_collision_session_error_name(error));
        ball_workbench_message(w, true, text);
        return error;
    }
    ball_workbench_message(
        w, false,
        "Initial input applied atomically; execution reset to tick zero");
    return ball_workbench_refresh(w);
}
