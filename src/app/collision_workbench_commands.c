#include "app/collision_workbench.h"
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static void modal(BallWorkbench *w, BallWorkbenchModal m) {
    w->modal = m;
    w->focus.active = 0;
    w->captured = 0;
    memset(&w->text, 0, sizeof(w->text));
}
static void default_path(BallWorkbench *w, bool checkpoint) {
    int n;
    if (w->authored_path[0])
        n = snprintf(w->path, sizeof(w->path), "%s%s", w->authored_path,
                     checkpoint ? ".checkpoint.json" : "");
    else {
        const char *home = getenv("HOME");
        n = snprintf(w->path, sizeof(w->path),
                     "%s/Documents/ball-bounce-%s.json", home ? home : ".",
                     checkpoint ? "checkpoint" : "experiment");
    }
    if (n < 0 || n >= (int)sizeof(w->path)) {
        w->path[0] = 0;
        ball_workbench_message(
            w, true,
            "Suggested path is too long; enter a complete destination path");
    }
}
static bool seed_value(const char *p, uint64_t *value) {
    if (!p || !*p)
        return false;
    uint64_t n = 0;
    for (; *p; p++) {
        if (*p < '0' || *p > '9' ||
            n > (UINT64_MAX - (unsigned)(*p - '0')) / 10)
            return false;
        n = n * 10 + (unsigned)(*p - '0');
    }
    *value = n;
    return true;
}
static void completed_leave(BallWorkbench *w) {
    w->leave_requested = true;
    w->return_to_picker = w->pending_leave == BALL_WB_BACK;
}
static BallSessionError open_path(BallWorkbench *w, const char *path) {
    BallSessionError e = ball_collision_document_replace(
        w->session, w->snapshot->revision, path);
    if (!e) {
        w->authored_path[0] = 0;
        if (ball_collision_document_loaded_authored(w->session))
            snprintf(w->authored_path, sizeof(w->authored_path), "%s", path);
        modal(w, BALL_WB_NO_MODAL);
        w->pending_leave = 0;
        ball_workbench_message(
            w, false, "Document opened; input and dependencies verified");
    }
    return e;
}
BallSessionError ball_workbench_command(BallWorkbench *w,
                                        BallWorkbenchCommand command) {
    if (!w)
        return BALL_SESSION_INVALID_ARGUMENT;
    BallSessionError e = ball_workbench_refresh(w);
    if (e)
        return e;
    const char *reason = ball_workbench_disabled_reason(w, command);
    if (reason) {
        ball_workbench_message(w, true, reason);
        return BALL_SESSION_INVALID_ARGUMENT;
    }
    if (command == BALL_WB_APPLY && w->modal == BALL_WB_STL_OPEN_MODAL) {
        char message[256];
        if (!ball_stl_inspection_open(&w->stl,w->stl_path,w->stl_revision,message,sizeof(message))) {
            ball_workbench_message(w,true,message);
            return BALL_SESSION_INVALID_ARGUMENT;
        }
        modal(w,BALL_WB_NO_MODAL);
        ball_workbench_message(w,false,"Verifying STL bundle and native collider");
        return BALL_SESSION_OK;
    }
    if (command == BALL_WB_STL_OPEN) {
        if (!w->status.paused && !w->status.faulted) {
            e = ball_collision_session_set_paused(w->session,true);
            if (e)
                return e;
        }
        modal(w,BALL_WB_STL_OPEN_MODAL);
        ball_workbench_message(w,false,"Open a prepared STL bundle");
        return ball_workbench_refresh(w);
    }
    if (command == BALL_WB_STL_LAYER) {
        w->stl.layer = (w->stl.layer+1)%3;
        return BALL_SESSION_OK;
    }
    if (command == BALL_WB_STL_PLANE) {
        ball_stl_inspection_next_plane(&w->stl);
        return BALL_SESSION_OK;
    }
    if (command == BALL_WB_STL_UNDO || command == BALL_WB_STL_CLEAR) {
        w->stl.count = command==BALL_WB_STL_CLEAR ? 0 : w->stl.count-1;
        ball_stl_inspection_clear_result(&w->stl);
        ball_workbench_message(w,false,"Pick points or check the edited path");
        return BALL_SESSION_OK;
    }
    if (command == BALL_WB_STL_CHECK) {
        char message[256];
        if (!ball_stl_inspection_check(&w->stl,message,sizeof(message))) {
            ball_workbench_message(w,true,message);
            return BALL_SESSION_INVALID_ARGUMENT;
        }
        ball_workbench_message(w,false,"Checking the continuous probe path");
        return BALL_SESSION_OK;
    }
    if ((command == BALL_WB_BACK || command == BALL_WB_QUIT) &&
        w->modal == BALL_WB_NO_MODAL && (w->stl.open || w->stl.pending)) {
        ball_stl_inspection_close(&w->stl);
        modal(w,BALL_WB_NO_MODAL);
        ball_workbench_message(w,false,"Returned to the paused room");
        if (command == BALL_WB_BACK)
            return BALL_SESSION_OK;
    }
    if (command == BALL_WB_CANCEL_JOB) {
        if (!w->cancel_job || !w->cancel_job(w->job_context))
            return BALL_SESSION_INVALID_ARGUMENT;
        ball_workbench_message(w, false, "Cancellation requested; retaining the last completed tick and partial outputs");
        return ball_workbench_refresh(w);
    }
    if (command == BALL_WB_CANCEL) {
        if (w->modal == BALL_WB_CONFIRM_MODAL &&
            w->pending_leave == BALL_WB_OPEN)
            modal(w, BALL_WB_OPEN_MODAL);
        else
            modal(w, BALL_WB_NO_MODAL);
        if (w->resume_after_cancel) {
            if (w->snapshot->revision == w->resume_revision)
                ball_collision_session_set_paused(w->session, false);
            w->resume_after_cancel = false;
        }
        w->pending_leave = 0;
        ball_workbench_message(w, false, "Canceled; active input unchanged");
        return ball_workbench_refresh(w);
    }
    if (command == BALL_WB_BACK || command == BALL_WB_QUIT) {
        if (w->modal != BALL_WB_NO_MODAL) {
            if (command == BALL_WB_BACK)
                return ball_workbench_command(w, BALL_WB_CANCEL);
            ball_workbench_message(
                w, true,
                "Apply or cancel this dialog before closing the workbench");
            return BALL_SESSION_INVALID_ARGUMENT;
        }
        w->pending_leave = command;
        if (w->snapshot->document_dirty) {
            w->resume_after_cancel = !w->status.paused && !w->status.faulted;
            w->resume_revision = w->snapshot->revision;
            ball_collision_session_set_paused(w->session, true);
            modal(w, BALL_WB_CONFIRM_MODAL);
            ball_workbench_message(
                w, false,
                "Unsaved authored input: save, discard, or keep working");
        } else
            completed_leave(w);
        return ball_workbench_refresh(w);
    }
    if (command == BALL_WB_DISCARD) {
        if (w->modal != BALL_WB_CONFIRM_MODAL)
            return BALL_SESSION_INVALID_ARGUMENT;
        if (w->pending_leave == BALL_WB_OPEN)
            e = open_path(w, w->pending_open_path);
        else
            completed_leave(w);
    } else if (command == BALL_WB_SAVE_LEAVE) {
        if (w->modal != BALL_WB_CONFIRM_MODAL)
            return BALL_SESSION_INVALID_ARGUMENT;
        default_path(w, false);
        modal(w, BALL_WB_SAVE_MODAL);
    } else if (command == BALL_WB_REVERT) {
        if (w->modal != BALL_WB_EDIT_MODAL)
            return BALL_SESSION_INVALID_ARGUMENT;
        ball_workbench_edit_begin(w);
        ball_workbench_message(w, false,
                               "Draft reverted to current authored input");
    } else if (command == BALL_WB_APPLY) {
        switch (w->modal) {
        case BALL_WB_EDIT_MODAL:
            e = ball_workbench_edit_apply(w);
            if (!e)
                modal(w, BALL_WB_NO_MODAL);
            break;
        case BALL_WB_SEED_MODAL: {
            uint64_t seed;
            if (!seed_value(w->seed_text, &seed)) {
                ball_workbench_message(
                    w, true,
                    "Seed must be an unsigned decimal integer from "
                    "0 to 18446744073709551615");
                return BALL_SESSION_INVALID_ARGUMENT;
            }
            if (w->draft_revision != w->snapshot->revision)
                e = BALL_SESSION_STALE_REVISION;
            else
                e = ball_collision_session_reset(w->session, seed);
            if (!e) {
                modal(w, BALL_WB_NO_MODAL);
                ball_workbench_message(
                    w, false,
                    "Seed resolved; paused at tick zero with fresh "
                    "defaults when changed");
            }
            break;
        }
        case BALL_WB_OPEN_MODAL:
            if (!w->path[0]) {
                ball_workbench_message(w, true,
                                       "Enter the path of an authored "
                                       "experiment or checkpoint JSON file");
                return BALL_SESSION_INVALID_ARGUMENT;
            }
            if (w->snapshot->document_dirty) {
                snprintf(w->pending_open_path, sizeof(w->pending_open_path),
                         "%s", w->path);
                w->pending_leave = BALL_WB_OPEN;
                modal(w, BALL_WB_CONFIRM_MODAL);
                ball_workbench_message(
                    w, false,
                    "Unsaved input: save it or discard before "
                    "opening the selected document");
            } else
                e = open_path(w, w->path);
            break;
        case BALL_WB_SAVE_MODAL:
            e = ball_collision_session_save_experiment(w->session, w->path);
            if (!e) {
                snprintf(w->authored_path, sizeof(w->authored_path), "%s",
                         w->path);
                if (w->pending_leave == BALL_WB_OPEN) {
                    e = open_path(w, w->pending_open_path);
                    if (e) {
                        snprintf(w->path, sizeof(w->path), "%s", w->pending_open_path);
                        w->pending_leave = 0;
                        modal(w, BALL_WB_OPEN_MODAL);
                        char message[256];
                        snprintf(message, sizeof(message),
                                 "Authored input saved. Open failed (%s); select a document or cancel.",
                                 ball_collision_session_error_name(e));
                        ball_workbench_message(w, true, message);
                        ball_workbench_refresh(w);
                        return e;
                    }
                } else {
                    modal(w, BALL_WB_NO_MODAL);
                    ball_workbench_message(w, false,
                                           "Authored input saved atomically");
                    if (w->pending_leave)
                        completed_leave(w);
                }
            }
            break;
        case BALL_WB_CHECKPOINT_MODAL:
            e = ball_collision_session_save_checkpoint(w->session, w->path);
            if (!e) {
                modal(w, BALL_WB_NO_MODAL);
                ball_workbench_message(
                    w, false,
                    "Exact checkpoint saved; authored dirty state retained");
            }
            break;
        default:
            return BALL_SESSION_INVALID_ARGUMENT;
        }
    } else
        switch (command) {
        case BALL_WB_PLAY:
            e = ball_collision_session_set_paused(w->session,
                                                  !w->status.paused);
            break;
        case BALL_WB_STEP:
            e = ball_collision_session_step(w->session);
            break;
        case BALL_WB_REPLAY:
            e = ball_collision_session_reset(w->session, w->snapshot->seed);
            if (!e)
                ball_workbench_message(
                    w, false, "Replayed authored input; paused at tick zero");
            break;
        case BALL_WB_NEXT_SEED:
            e = ball_collision_session_reset(w->session,
                                             w->snapshot->next_seed);
            if (!e)
                ball_workbench_message(
                    w, false, "Next seed resolved; paused at tick zero");
            break;
        case BALL_WB_EDIT:
            ball_workbench_edit_begin(w);
            modal(w, BALL_WB_EDIT_MODAL);
            ball_workbench_message(
                w, false,
                "Edit initial input only. Apply is atomic; Cancel "
                "keeps the active experiment.");
            break;
        case BALL_WB_SEED:
            snprintf(w->seed_text, sizeof(w->seed_text), "%" PRIu64,
                     w->snapshot->seed);
            w->draft_revision = w->snapshot->revision;
            modal(w, BALL_WB_SEED_MODAL);
            ball_workbench_message(w, false,
                                   "Changing seed regenerates resolved "
                                   "defaults and resets execution");
            break;
        case BALL_WB_SAVE:
        case BALL_WB_CHECKPOINT:
            default_path(w, command == BALL_WB_CHECKPOINT);
            modal(w, command == BALL_WB_SAVE ? BALL_WB_SAVE_MODAL
                                             : BALL_WB_CHECKPOINT_MODAL);
            break;
        case BALL_WB_OPEN:
            snprintf(w->path, sizeof(w->path), "%s", w->authored_path);
            modal(w, BALL_WB_OPEN_MODAL);
            break;
        case BALL_WB_WIRE:
            w->wireframe = !w->wireframe;
            break;
        case BALL_WB_PREV_BODY:
            w->selected_body = (w->selected_body + BALL_SESSION_BODIES - 1) %
                               BALL_SESSION_BODIES;
            break;
        case BALL_WB_NEXT_BODY:
            w->selected_body = (w->selected_body + 1) % BALL_SESSION_BODIES;
            break;
        default:
            return BALL_SESSION_INVALID_ARGUMENT;
        }
    if (e && !(command == BALL_WB_APPLY && w->modal == BALL_WB_EDIT_MODAL)) {
        char message[256];
        snprintf(message, sizeof(message),
                 "%s; active input retained on failed edit/open, destination "
                 "retained on failed write",
                 ball_collision_session_error_name(e));
        ball_workbench_message(w, true, message);
    }
    ball_workbench_refresh(w);
    return e;
}
