#include "app/collision_workbench_ui.h"
#include <string.h>
static void control(BallWorkbenchLayout *l, const BallWorkbench *w,
                    uint64_t key, SDL_Rect r, const char *label, bool field) {
    if (l->count >= BALL_WB_CONTROL_MAX)
        return;
    bool enabled = field ? !w->stl.pending :
        !ball_workbench_disabled_reason(w, (BallWorkbenchCommand)key);
    l->controls[l->count++] =
        (BallWorkbenchControl){key, r, label, field, enabled};
}
void ball_workbench_layout(const BallWorkbench *w, int width, int height,
                           BallWorkbenchLayout *l) {
    memset(l, 0, sizeof(*l));
    l->width = width;
    l->height = height;
    l->scene = (SDL_Rect){12, 146, width - 372, height - 208};
    l->panel = (SDL_Rect){width - 350, 146, 338, height - 208};
    if (w->stl.open && w->modal == BALL_WB_NO_MODAL) {
        const BallWorkbenchCommand actions[] = {BALL_WB_BACK,BALL_WB_STL_OPEN,BALL_WB_STL_LAYER,
            BALL_WB_STL_PLANE,BALL_WB_STL_UNDO,BALL_WB_STL_CLEAR};
        const char *const modes[] = {"Overlay","Source only","Collider only"};
        const char *const planes[] = {"View XY","View XZ","View YZ"};
        const char *const depths[] = {"Slice Z (m)","Slice Y (m)","Slice X (m)"};
        const char *const labels[] = {"Back to room [Esc]","Open STL bundle",modes[w->stl.layer],
            planes[w->stl.plane],"Undo point","Clear path"};
        const int button = (width-34)/6;
        for (size_t i=0; i<6; i++)
            control(l,w,actions[i],(SDL_Rect){12+(int)i*(button+2),48,button,30},labels[i],false);
        const int cell = (width-42)/4;
        control(l,w,BALL_WB_STL_DEPTH,(SDL_Rect){12,108,cell,30},depths[w->stl.plane],true);
        control(l,w,BALL_WB_STL_RADIUS,(SDL_Rect){18+cell,108,cell,30},"Probe radius (m)",true);
        control(l,w,BALL_WB_STL_CLEARANCE,(SDL_Rect){24+2*cell,108,cell,30},"Extra clearance (m)",true);
        control(l,w,BALL_WB_STL_CHECK,(SDL_Rect){30+3*cell,108,cell,30},"Check path",false);
        return;
    }
    if (w->modal == BALL_WB_STL_OPEN_MODAL) {
        const int width_box = width-240>960?960:width-240;
        l->dialog = (SDL_Rect){(width-width_box)/2,(height-340)/2,width_box,340};
        const SDL_Rect box = l->dialog;
        control(l,w,BALL_WB_STL_PATH,(SDL_Rect){box.x+24,box.y+88,box.w-48,38},"Bundle directory",true);
        control(l,w,BALL_WB_STL_REVISION,(SDL_Rect){box.x+24,box.y+154,box.w-48,38},"Preparation revision (SHA-256)",true);
        control(l,w,BALL_WB_CANCEL,(SDL_Rect){box.x+box.w-314,box.y+286,140,34},"Cancel [Esc]",false);
        control(l,w,BALL_WB_APPLY,(SDL_Rect){box.x+box.w-164,box.y+286,140,34},"Open bundle",false);
        return;
    }
    if (w->modal == BALL_WB_NO_MODAL) {
        const BallWorkbenchCommand row1[] = {BALL_WB_PLAY,   BALL_WB_STEP,
                                             BALL_WB_REPLAY, BALL_WB_NEXT_SEED,
                                             w->automation_active ? BALL_WB_CANCEL_JOB : BALL_WB_SEED, BALL_WB_BACK};
        const char *const labels1[] = {w->status.paused ? "Play [Space]"
                                                        : "Pause [Space]",
                                       "Step [Right]",
                                       "Replay [R]",
                                       "Next seed [N]",
                                       w->automation_active ? "Cancel job [C]" : "Seed...",
                                       "Back [Esc]"};
        const BallWorkbenchCommand row2[] = {BALL_WB_EDIT, BALL_WB_SAVE,
                                             BALL_WB_CHECKPOINT, BALL_WB_OPEN,
                                             BALL_WB_WIRE, BALL_WB_STL_OPEN};
        const char *const labels2[] = {"Edit initial [E]", "Save input [Cmd+S]",
                                       "Save checkpoint", "Open [Cmd+O]",
                                       w->wireframe ? "Display: wire [F]"
                                                    : "Display: solid [F]", "Open STL bundle"};
        const int b = (width - 34) / 6;
        for (size_t i = 0; i < 6; i++)
            control(l, w, row1[i], (SDL_Rect){12 + (int)i * (b + 2), 54, b, 36},
                    labels1[i], false);
        const int b2 = (width - 34) / 6;
        for (size_t i = 0; i < 6; i++)
            control(l, w, row2[i],
                    (SDL_Rect){12 + (int)i * (b2 + 2), 98, b2, 36}, labels2[i],
                    false);
        control(l, w, BALL_WB_PREV_BODY,
                (SDL_Rect){l->panel.x + 10, 202, 64, 30}, "Prev", false);
        control(l, w, BALL_WB_NEXT_BODY,
                (SDL_Rect){l->panel.x + 264, 202, 64, 30}, "Next", false);
        return;
    }
    int dw = w->modal == BALL_WB_EDIT_MODAL ? width - 80 : width - 240;
    if (dw > 960)
        dw = 960;
    int dh = w->modal == BALL_WB_EDIT_MODAL      ? 616
             : w->modal == BALL_WB_CONFIRM_MODAL ? 290
                                                 : 300;
    l->dialog = (SDL_Rect){(width - dw) / 2, (height - dh) / 2, dw, dh};
    int x = l->dialog.x + 24, y = l->dialog.y + 62, usable = dw - 48;
    if (w->modal == BALL_WB_EDIT_MODAL) {
        y += 16;
        control(l, w, 100, (SDL_Rect){x, y, usable, 34},
                ball_workbench_field_label(0), true);
        y += 72;
        const int counts[] = {3, 4, 3, 3, 2};
        int field = 1;
        for (size_t row = 0; row < 5; row++) {
            int n = counts[row], cell = (usable - (n - 1) * 12) / n;
            for (int col = 0; col < n; col++, field++)
                control(l, w, 100 + (uint64_t)field,
                        (SDL_Rect){x + col * (cell + 12), y, cell, 34},
                        ball_workbench_field_label((size_t)field), true);
            y += 72;
        }
        control(l, w, BALL_WB_REVERT,
                (SDL_Rect){x, l->dialog.y + dh - 54, 140, 34}, "Revert draft",
                false);
    } else if (w->modal != BALL_WB_CONFIRM_MODAL) {
        control(l, w, 200, (SDL_Rect){x, y + 26, usable, 38},
                w->modal == BALL_WB_SEED_MODAL
                    ? "Seed (unsigned decimal)"
                    : "File path (.json); replaces destination on save",
                true);
    }
    if (w->modal == BALL_WB_CONFIRM_MODAL) {
        control(l, w, BALL_WB_SAVE_LEAVE,
                (SDL_Rect){x, l->dialog.y + dh - 64, usable / 3 - 8, 36},
                "Save input...", false);
        control(l, w, BALL_WB_DISCARD,
                (SDL_Rect){x + usable / 3, l->dialog.y + dh - 64,
                           usable / 3 - 8, 36},
                w->pending_leave == BALL_WB_OPEN ? "Discard and open"
                                                 : "Discard and leave",
                false);
        control(l, w, BALL_WB_CANCEL,
                (SDL_Rect){x + 2 * usable / 3, l->dialog.y + dh - 64,
                           usable / 3, 36},
                "Keep working", false);
    } else {
        control(l, w, BALL_WB_CANCEL,
                (SDL_Rect){x + usable - 290, l->dialog.y + dh - 54, 140, 34},
                "Cancel [Esc]", false);
        control(l, w, BALL_WB_APPLY,
                (SDL_Rect){x + usable - 140, l->dialog.y + dh - 54, 140, 34},
                w->modal == BALL_WB_OPEN_MODAL         ? "Open"
                : w->modal == BALL_WB_SAVE_MODAL       ? "Save input"
                : w->modal == BALL_WB_CHECKPOINT_MODAL ? "Save checkpoint"
                                                       : "Apply",
                false);
    }
}
