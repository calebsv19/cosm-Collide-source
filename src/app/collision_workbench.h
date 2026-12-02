#ifndef BALL_COLLISION_WORKBENCH_H
#define BALL_COLLISION_WORKBENCH_H
#include "app/collision_workbench_stl.h"
#include "kit_ui_focus_order.h"
#include "kit_ui_text_edit.h"
#include "session/collision_experiment.h"
enum { BALL_WORKBENCH_FIELDS = 16, BALL_WORKBENCH_PATH_CAP = 1024 };
typedef enum BallWorkbenchCommand {
    BALL_WB_PLAY = 1,
    BALL_WB_STEP,
    BALL_WB_REPLAY,
    BALL_WB_NEXT_SEED,
    BALL_WB_EDIT,
    BALL_WB_SEED,
    BALL_WB_SAVE,
    BALL_WB_CHECKPOINT,
    BALL_WB_OPEN,
    BALL_WB_BACK,
    BALL_WB_WIRE,
    BALL_WB_PREV_BODY,
    BALL_WB_NEXT_BODY,
    BALL_WB_APPLY,
    BALL_WB_REVERT,
    BALL_WB_CANCEL,
    BALL_WB_DISCARD,
    BALL_WB_SAVE_LEAVE,
    BALL_WB_QUIT,
    BALL_WB_CANCEL_JOB,
    BALL_WB_STL_OPEN,
    BALL_WB_STL_LAYER,
    BALL_WB_STL_PLANE,
    BALL_WB_STL_UNDO,
    BALL_WB_STL_CLEAR,
    BALL_WB_STL_CHECK
} BallWorkbenchCommand;
typedef enum BallWorkbenchModal {
    BALL_WB_NO_MODAL,
    BALL_WB_EDIT_MODAL,
    BALL_WB_SEED_MODAL,
    BALL_WB_OPEN_MODAL,
    BALL_WB_SAVE_MODAL,
    BALL_WB_CHECKPOINT_MODAL,
    BALL_WB_CONFIRM_MODAL,
    BALL_WB_STL_OPEN_MODAL
} BallWorkbenchModal;
typedef struct BallWorkbench {
    BallCollisionSession *session; /* borrowed: desktop shell owns lifetime */
    BallSessionSnapshot *snapshot;
    BallSessionStatus status;
    BallCollisionExperiment draft;
    BallStlInspection stl;
    char stl_path[BALL_STL_PATH_CAP], stl_revision[65];
    uint64_t run_revision;
    uint64_t draft_revision;
    uint64_t resume_revision; /* Cancel may resume only the run it paused. */
    char fields[BALL_WORKBENCH_FIELDS][128];
    char path[BALL_WORKBENCH_PATH_CAP], authored_path[BALL_WORKBENCH_PATH_CAP];
    char seed_text[32], message[256],
        pending_open_path[BALL_WORKBENCH_PATH_CAP];
    bool automation_active;
    bool (*cancel_job)(void *);
    void *job_context;
    char job_message[256];
    bool message_error, wireframe, leave_requested, return_to_picker,
        resume_after_cancel;
    size_t selected_body;
    BallWorkbenchModal modal;
    BallWorkbenchCommand pending_leave;
    KitUiFocusOrder focus;
    KitUiTextEdit text;
    uint32_t captured;
    int error_field;
} BallWorkbench;
bool ball_workbench_init(BallWorkbench *, BallCollisionSession *,
                         const char *authored_path);
void ball_workbench_destroy(BallWorkbench *);
BallSessionError ball_workbench_refresh(BallWorkbench *);
const char *ball_workbench_disabled_reason(const BallWorkbench *,
                                           BallWorkbenchCommand);
BallSessionError ball_workbench_command(BallWorkbench *, BallWorkbenchCommand);
const char *ball_workbench_field_label(size_t);
void ball_workbench_edit_begin(BallWorkbench *);
BallSessionError ball_workbench_edit_apply(BallWorkbench *);
/* Existing edit fields are 100..115; existing file/seed field is 200. */
enum { BALL_WB_STL_PATH=300, BALL_WB_STL_REVISION, BALL_WB_STL_DEPTH,
       BALL_WB_STL_RADIUS, BALL_WB_STL_CLEARANCE, BALL_WB_STL_PICK_CAPTURE };
char *ball_workbench_field(BallWorkbench *, uint64_t key, size_t *capacity);
void ball_workbench_message(BallWorkbench *, bool error, const char *text);
#endif
