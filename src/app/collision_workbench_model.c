#include "app/collision_workbench.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
void ball_workbench_message(BallWorkbench *w, bool error, const char *text) {
    w->message_error = error;
    snprintf(w->message, sizeof(w->message), "%s", text ? text : "");
}
BallSessionError ball_workbench_refresh(BallWorkbench *w) {
    if (!w || !w->session || !w->snapshot)
        return BALL_SESSION_INVALID_ARGUMENT;
    char stl_message[256];
    bool stl_error;
    if (ball_stl_inspection_poll(&w->stl,stl_message,sizeof(stl_message),&stl_error)) {
        w->captured = 0;
        ball_workbench_message(w,stl_error,stl_message);
    }
    BallSessionError e =
        ball_collision_session_readback(w->session, w->snapshot);
    if (!e)
        e = ball_collision_session_status(w->session, &w->status);
    if (!e) {
        uint64_t run = ball_collision_session_run_revision(w->session);
        if (w->run_revision != run) {
            w->captured = 0;
            w->run_revision = run;
        }
    }
    return e;
}
bool ball_workbench_init(BallWorkbench *w, BallCollisionSession *s,
                         const char *path) {
    if (!w || !s)
        return false;
    memset(w, 0, sizeof(*w));
    w->session = s;
    w->error_field = -1;
    w->snapshot = calloc(1, sizeof(*w->snapshot));
    if (!w->snapshot)
        return false;
    if (path && ball_collision_document_loaded_authored(s)) {
        if (strlen(path) >= sizeof(w->authored_path)) {
            ball_workbench_destroy(w);
            return false;
        }
        strcpy(w->authored_path, path);
    }
    if (ball_workbench_refresh(w)) {
        ball_workbench_destroy(w);
        return false;
    }
    ball_workbench_message(w, false,
                           "Space: play/pause | Right: exact step | Tab: focus "
                           "| Esc: back/cancel");
    return true;
}
void ball_workbench_destroy(BallWorkbench *w) {
    if (w) {
        ball_stl_inspection_close(&w->stl);
        free(w->snapshot);
        w->snapshot = NULL;
    }
}
char *ball_workbench_field(BallWorkbench *w, uint64_t key, size_t *cap) {
    if (!w || !cap)
        return NULL;
    if (w->modal == BALL_WB_EDIT_MODAL && key >= 100 &&
        key < 100 + BALL_WORKBENCH_FIELDS) {
        *cap = sizeof(w->fields[0]);
        return w->fields[key - 100];
    }
    if (w->modal == BALL_WB_STL_OPEN_MODAL) {
        if (key == BALL_WB_STL_PATH) {
            *cap = sizeof(w->stl_path);
            return w->stl_path;
        }
        if (key == BALL_WB_STL_REVISION) {
            *cap = sizeof(w->stl_revision);
            return w->stl_revision;
        }
    }
    if (w->stl.open && w->modal == BALL_WB_NO_MODAL) {
        *cap = sizeof(w->stl.depth);
        if (key == BALL_WB_STL_DEPTH)
            return w->stl.depth;
        if (key == BALL_WB_STL_RADIUS)
            return w->stl.radius;
        if (key == BALL_WB_STL_CLEARANCE)
            return w->stl.clearance;
    }
    if (key == 200) {
        if (w->modal == BALL_WB_SEED_MODAL) {
            *cap = sizeof(w->seed_text);
            return w->seed_text;
        }
        if (w->modal == BALL_WB_OPEN_MODAL || w->modal == BALL_WB_SAVE_MODAL ||
            w->modal == BALL_WB_CHECKPOINT_MODAL) {
            *cap = sizeof(w->path);
            return w->path;
        }
    }
    return NULL;
}
const char *ball_workbench_disabled_reason(const BallWorkbench *w,
                                           BallWorkbenchCommand c) {
    if (!w || !w->snapshot)
        return "No active session";
    if (w->stl.open || w->stl.pending || c >= BALL_WB_STL_OPEN) {
        if (c == BALL_WB_BACK || c == BALL_WB_QUIT || c == BALL_WB_CANCEL ||
            c == BALL_WB_APPLY || c == BALL_WB_DISCARD || c == BALL_WB_SAVE_LEAVE)
            return NULL;
        if (w->stl.pending)
            return "STL verification is in progress";
        if (w->modal != BALL_WB_NO_MODAL)
            return "Finish or cancel the current dialog";
        if (c == BALL_WB_STL_OPEN)
            return w->automation_active ? "Cancel the simulation job before opening an STL bundle" : NULL;
        if (!w->stl.open || c < BALL_WB_STL_OPEN)
            return "Return to the room to use simulation controls";
        if (c == BALL_WB_STL_CHECK && w->stl.count<2)
            return "Pick at least two path points";
        if ((c == BALL_WB_STL_UNDO || c == BALL_WB_STL_CLEAR) && !w->stl.count)
            return "There are no path points";
        return NULL;
    }
    if (c == BALL_WB_WIRE || c == BALL_WB_PREV_BODY || c == BALL_WB_NEXT_BODY)
        return NULL;
    if (c == BALL_WB_CANCEL_JOB)
        return w->automation_active ? NULL : "No active simulation job";
    if (w->automation_active && c != BALL_WB_BACK && c != BALL_WB_QUIT && c != BALL_WB_DISCARD && c != BALL_WB_CANCEL)
        return "Simulation job active; cancel it before editing or stepping";
    if (c == BALL_WB_CANCEL || c == BALL_WB_REVERT || c == BALL_WB_APPLY ||
        c == BALL_WB_DISCARD || c == BALL_WB_SAVE_LEAVE)
        return NULL;
    if (w->modal != BALL_WB_NO_MODAL && c != BALL_WB_BACK && c != BALL_WB_QUIT)
        return "Finish or cancel the current dialog";
    if (c == BALL_WB_PLAY || c == BALL_WB_STEP) {
        if (w->status.faulted)
            return "Faulted: Replay or Open to recover";
    }
    if (c == BALL_WB_EDIT || c == BALL_WB_SEED) {
        if (w->status.faulted)
            return "Faulted: Replay or Open to recover";
        if (!w->status.paused)
            return "Pause before editing initial input";
        if (c == BALL_WB_EDIT && w->selected_body)
            return "Walls are fixed; select body.4201 to edit";
    }
    if (c == BALL_WB_SAVE || c == BALL_WB_CHECKPOINT || c == BALL_WB_OPEN) {
        if (!w->status.paused && !w->status.faulted)
            return "Pause before opening or saving a document";
        if (c == BALL_WB_CHECKPOINT && w->status.faulted)
            return "Faulted state cannot create an exact checkpoint";
        if (c == BALL_WB_CHECKPOINT &&
            w->snapshot->tick > BALL_CHECKPOINT_MAX_TICKS)
            return "Checkpoint limit is 14400 completed ticks";
    }
    return NULL;
}
