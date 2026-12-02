#include "app/collision_workbench_ui.h"
#include "app/ball_shared_ui.h"
#include "render/ball_ui_painter.h"
#include "kit_ui_native_text_sdl.h"
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
static SDL_Color color(const BallWorkbenchUi *u, SimulationMenuColorRole role) {
    SimulationMenuColor c = simulation_menu_style_color(&u->style, role);
    return (SDL_Color){c.r, c.g, c.b, c.a};
}
static void fill(SDL_Renderer *r,SDL_Rect b,SDL_Color c) {ball_ui_painter_rect(r,b,c,0);}
static bool text(BallWorkbenchUi *u,SDL_Renderer *r,TTF_Font *f,int x,int y,int width,SDL_Color c,const char *value) {
    return ball_ui_painter_text(r,f,u->scale,x,y,width,c,value);
}
static TTF_Font *font(const SimulationMenuStyle *style,
                      SimulationMenuFontUsage usage, float scale, int points) {
    SimulationMenuFontSpec spec;
    if (!simulation_menu_style_font(style, usage, &spec))
        return NULL;
    const char *root = getenv("BALL_BOUNCE_SIM_RESOURCE_ROOT");
    char path[1200];
    TTF_Font *result = NULL;
    const char *loaded = NULL;
    const int raster_points=(int)lround(points*scale);
    const char *name=spec.role.weight>=CORE_FONT_WEIGHT_BOLD ? "Lato-Bold.ttf":"Lato-Regular.ttf";
    if(root && snprintf(path,sizeof(path),"%s/fonts/%s",root,name)<(int)sizeof(path)) {
        result=TTF_OpenFont(path,raster_points);if(result)loaded=path;
    }
    if(!result){result=TTF_OpenFont(spec.role.fallback_path,raster_points);if(result)loaded=spec.role.fallback_path;}
    if(!result){result=TTF_OpenFont(spec.role.primary_path,raster_points);if(result)loaded=spec.role.primary_path;}
    const char *const fallback[]={"/System/Library/Fonts/SFNS.ttf","/System/Library/Fonts/Supplemental/Arial.ttf","/Library/Fonts/Arial.ttf"};
    for(size_t i=0;!result && i<sizeof(fallback)/sizeof(fallback[0]);i++) {
        result=TTF_OpenFont(fallback[i],raster_points);if(result)loaded=fallback[i];
    }
    if(result)ball_ui_font_register(result,loaded,points,raster_points);
    return result;
}
bool ball_workbench_ui_init(BallWorkbenchUi *u, float scale) {
    memset(u, 0, sizeof(*u));
    if (!isfinite(scale) || scale < 1 || !simulation_menu_style_init(&u->style))
        return false;
    u->scale = scale;
    u->body = font(&u->style, SIMULATION_MENU_FONT_BODY, scale, 16);
    u->small = font(&u->style, SIMULATION_MENU_FONT_SMALL, scale, 14);
    u->heading = font(&u->style, SIMULATION_MENU_FONT_HEADING, scale, 22);
    if (!u->body || !u->small || !u->heading) {
        ball_workbench_ui_destroy(u);
        return false;
    }
    return true;
}
void ball_workbench_ui_destroy(BallWorkbenchUi *u) {
    if (u->body)
        ball_ui_font_close(u->body);
    if (u->small)
        ball_ui_font_close(u->small);
    if (u->heading)
        ball_ui_font_close(u->heading);
    u->body = u->small = u->heading = NULL;
}
CoreResult ball_workbench_ui_measure(void *data, const char *s, float *width) {
    BallWorkbenchUi *u = data;
    int x, y;
    if (TTF_SizeUTF8(u->body, s, &x, &y))
        return (CoreResult){CORE_ERR_IO, "font measurement failed"};
    *width = x / u->scale;
    return core_result_ok();
}
static bool field_view(BallWorkbenchUi *u, BallWorkbench *w,
                       const BallWorkbenchControl *c, KitUiTextEdit *edit,
                       bool active) {
    size_t capacity;
    char *value = ball_workbench_field(w, c->key, &capacity);
    if (!value)
        return false;
    if (kit_ui_text_bind(edit, value, capacity, KIT_UI_TEXT_SINGLE_LINE).code !=
        CORE_OK)
        return false;
    KitUiTextPresentationOptions options = {
        {c->rect.x + 8, c->rect.y + 6, c->rect.w - 16, c->rect.h - 10},
        22,
        1,
        0,
        0,
        active,
        active};
    return kit_ui_text_presentation_build(&u->text_view, edit, &options,
                                          ball_workbench_ui_measure, u)
               .code == CORE_OK;
}
void ball_workbench_ui_focus_field(BallWorkbenchUi *u, BallWorkbench *w,
                                   const BallWorkbenchControl *c, int x, int y,
                                   bool extend) {
    size_t cap;
    char *s = ball_workbench_field(w, c->key, &cap);
    if (!s)
        return;
    w->focus = (KitUiFocusOrder){
        {1, c->key}, KIT_UI_FOCUS_FIELD, (uint32_t)w->modal + 1, 1};
    if (!field_view(u, w, c, &w->text, true))
        return;
    size_t at;
    if (kit_ui_text_presentation_hit(&u->text_view, (float)x, (float)y,
                                     ball_workbench_ui_measure, u, &at)
            .code == CORE_OK)
        kit_ui_text_position(&w->text, at, extend ? w->text.anchor : at);
}
typedef struct TextPainter {
    BallWorkbenchUi *ui;
    SDL_Renderer *renderer;
    SDL_Color color;
} TextPainter;
static CoreResult paint_text(void *data, KitRenderVec2 at, const char *value) {
    TextPainter *p = data;
    return text(p->ui, p->renderer, p->ui->body, (int)at.x, (int)at.y, 4096,
                p->color, value)
               ? core_result_ok()
               : (CoreResult){CORE_ERR_IO, "text paint failed"};
}
static bool draw_fields(BallWorkbenchUi *u, BallWorkbench *w, SDL_Renderer *r,
                        SDL_Window *window, const BallWorkbenchLayout *l) {
    for (uint32_t i = 0; i < l->count; i++) {
        const BallWorkbenchControl *c = &l->controls[i];
        if (!c->field)
            continue;
        bool active = w->focus.active && w->focus.kind == KIT_UI_FOCUS_FIELD &&
                      w->focus.key.value == c->key;
        SDL_Color edge=color(u,(w->error_field>=0 && c->key==100+(uint64_t)w->error_field)?
            SIMULATION_MENU_COLOR_ERROR:active?SIMULATION_MENU_COLOR_ACCENT:SIMULATION_MENU_COLOR_BORDER);
        float radius = kit_ui_corner_radius_clamp(u->style.theme.scale.radius_sm, c->rect.w, c->rect.h);
        ball_ui_painter_rect(r,c->rect,edge,radius);
        SDL_Rect inner={c->rect.x+1,c->rect.y+1,c->rect.w-2,c->rect.h-2};
        ball_ui_painter_rect(r,inner,color(u,SIMULATION_MENU_COLOR_BACKGROUND),kit_ui_corner_radius_for_inset(radius,1));
        if (!text(u, r, u->small, c->rect.x, c->rect.y - 22, c->rect.w,
                  color(u, SIMULATION_MENU_COLOR_TEXT_MUTED), c->label))
            return false;
        KitUiTextEdit local = {0};
        KitUiTextEdit *edit = active ? &w->text : &local;
        if (!field_view(u, w, c, edit, active))
            return false;
        KitUiTextPresentationColors colors = ball_ui_text_colors(&u->style.theme);
        TextPainter painter = {u, r,
                               color(u, SIMULATION_MENU_COLOR_TEXT_PRIMARY)};
        if (!ball_ui_draw_text_view(r,&u->text_view,&colors,paint_text,&painter))
            return false;
        if (active)
            kit_ui_native_text_rect_sdl(window, &u->text_view, (float)l->width,
                                        (float)l->height, NULL);
    }
    return true;
}
static bool buttons(BallWorkbenchUi *u, BallWorkbench *w, SDL_Renderer *r,
                    const BallWorkbenchLayout *l) {
    for (uint32_t i = 0; i < l->count; i++) {
        const BallWorkbenchControl *c = &l->controls[i];
        if (c->field)
            continue;
        bool focused = w->focus.active &&
                       w->focus.kind == KIT_UI_FOCUS_BUTTON &&
                       w->focus.key.value == c->key;
        KitUiButtonState state = {u->hovered == c->key, 0,
            w->captured == c->key && u->hovered == c->key, !c->enabled, focused};
        if (!ball_ui_draw_button(r, c->rect, u->small, u->scale, &u->style.theme,
            state, c->label, 0, 0)) return false;
    }
    return true;
}
static bool diagnostics(BallWorkbenchUi *u, BallWorkbench *w, SDL_Renderer *r,
                        const BallWorkbenchLayout *l) {
    const BallSessionSnapshot *p = w->snapshot;
    const BallRigidBody3D *b = &p->bodies[w->selected_body];
    int x = l->panel.x + 12, y = l->panel.y + 12, width = l->panel.w - 24;
    char line[256];
    fill(r, l->panel, color(u, SIMULATION_MENU_COLOR_PANEL));
#define LINE(...)                                                              \
    do {                                                                       \
        snprintf(line, sizeof(line), __VA_ARGS__);                             \
        if (!text(u, r, u->small, x, y, width,                                 \
                  color(u, SIMULATION_MENU_COLOR_TEXT_PRIMARY), line))         \
            return false;                                                      \
        y += 24;                                                               \
    } while (0)
    LINE("%s | %s",
         w->status.faulted  ? "FAULTED"
         : w->status.paused ? "PAUSED"
                            : "RUNNING",
         p->sleeping ? "sleeping" : "awake");
    LINE("Tick %" PRIu64 " | time %.6f s", p->tick, p->simulation_time_s);
    y = 242;
    LINE("Selected body.%d %s", b->id,
         b->is_static ? "(fixed wall)" : "(dynamic)");
    LINE("Position: %.3f, %.3f, %.3f m", b->position_m.x, b->position_m.y,
         b->position_m.z);
    LINE("Velocity: %.3f, %.3f, %.3f m/s", b->velocity_mps.x, b->velocity_mps.y,
         b->velocity_mps.z);
    LINE("Angular: %.3f, %.3f, %.3f rad/s", b->angular_velocity_radps.x,
         b->angular_velocity_radps.y, b->angular_velocity_radps.z);
    LINE("Friction %.3f | restitution %.3f", b->material.friction,
         b->material.restitution);
    LINE("Input %s | revision %" PRIu64,
         p->document_dirty ? "UNSAVED" : "saved", p->revision);
    LINE("Seed %" PRIu64, p->seed);
    LINE("Contacts %zu | sample tick %" PRIu64, p->contact_count,
         p->contact_sample_tick);
    LINE("Sample age: %" PRIu64 " completed ticks",
         p->tick - p->contact_sample_tick);
    LINE("Max penetration %.6f m", p->maximum_penetration_m);
    LINE("Max correction %.6f m", p->maximum_position_correction_m);
    LINE("Direct support: %s | sleep: %s",
         p->direct_floor_support ? "yes" : "no", p->sleeping ? "yes" : "no");
    LINE("High-water contacts %zu / constraints %zu", p->contacts_high_water,
         p->constraints_high_water);
    LINE("Frame clamps %" PRIu64 " | tick clamps %" PRIu64,
         w->status.input_clamp_count, w->status.tick_clamp_count);
    if (w->status.faulted) {
        LINE("Fault: %s", ball_collision_session_error_name(w->status.fault));
        LINE("Pass %u | attempted tick %" PRIu64, w->status.failed_pass_id,
             w->status.attempted_tick);
    }
#undef LINE
    return true;
}
static const char *verdict(const char *status) {
    if (!strcmp(status,"passed")) return "Clears";
    if (!strcmp(status,"blocked")) return "Blocked";
    if (!strcmp(status,"unqualified")) return "Unqualified";
    if (!strcmp(status,"not_checked")) return "Not checked";
    return "—";
}

static bool stl_details(BallWorkbenchUi *u, SDL_Renderer *r, const BallWorkbenchLayout *l,
                        const BallStlInspection *s) {
    const BallStlResult *result = &s->result;
    const int x = l->panel.x+12, width = l->panel.w-24;
    const SDL_Color primary = color(u,SIMULATION_MENU_COLOR_TEXT_PRIMARY);
    const SDL_Color muted = color(u,SIMULATION_MENU_COLOR_TEXT_MUTED);
    int y = l->panel.y+14;
    char row[192];
    fill(r,l->panel,color(u,SIMULATION_MENU_COLOR_PANEL));
#define STL_LINE(ink, ...) do { \
        snprintf(row,sizeof(row),__VA_ARGS__); \
        if (!text(u,r,u->small,x,y,width,ink,row)) return false; \
        y += 25; \
    } while (0)
    STL_LINE(primary,"%s",s->fixed?"Fixed triangle surface":"Fitted convex compound");
    STL_LINE(muted,"Revision %.12s",s->revision);
    y += 12;
    STL_LINE(ball_stl_source_color,"Source wire");
    STL_LINE(ball_stl_collider_color,"%s",s->fixed?"Collider uses the source triangles":"Collider wire");
    if (s->sampled) { STL_LINE(muted,"Display samples dense mesh faces"); }
    y += 10;
    STL_LINE(primary,"%zu of 33 probe points",s->count);
    if (s->count) {
        const double *p = s->path[s->count-1];
        STL_LINE(muted,"Last point %.5g, %.5g, %.5g m",p[0],p[1],p[2]);
    }
    y += 10;
    STL_LINE(primary,"%s",s->pending?"Checking…":"Continuous clearance");
    STL_LINE(primary,"Source   %s",verdict(result->source));
    STL_LINE(primary,"Collider  %s",verdict(result->collider));
    if (!strcmp(result->status,"passed")) {
        STL_LINE(primary,"Minimum certified %.6g m",result->distance_m);
        STL_LINE(muted,"Required %.6g m",result->required_m);
    } else if (result->has_witness) {
        if (result->cell>=0) {
            STL_LINE(ball_stl_witness_color,"Cell %d · face %d",result->cell+1,result->triangle+1);
        } else {
            STL_LINE(ball_stl_witness_color,"Source triangle %d",result->triangle+1);
        }
        STL_LINE(primary,"Path segment %d",result->segment+1);
        STL_LINE(primary,"Witness distance %.6g m",result->distance_m);
        STL_LINE(muted,"Required %.6g m",result->required_m);
    } else if (result->reason[0]) {
        if (!strcmp(result->reason,"path_must_start_outside_expanded_bounds")) {
            STL_LINE(muted,"Start outside the expanded source bounds.");
        } else if (!strcmp(result->reason,"clearance_at_resolution_limit")) {
            STL_LINE(muted,"Clearance reached the resolution limit.");
        } else if (!strcmp(result->reason,"zero_or_unresolved_path_segment")) {
            STL_LINE(muted,"Two path points are too close together.");
        } else {
            STL_LINE(muted,"%s",result->reason);
        }
    }
#undef STL_LINE
    return true;
}

bool ball_workbench_ui_draw(BallWorkbenchUi *u, BallWorkbench *w,
                            SDL_Renderer *r, SDL_Window *window,
                            const BallWorkbenchLayout *l) {
    ball_ui_painter_compose(r,l->width,l->height);
    ball_ui_painter_clip(r,NULL);
    char title[256];
    BallCollisionExperiment input;
    if (ball_collision_session_experiment(w->session, &input))
        return false;
    snprintf(title,sizeof(title),w->stl.open?"STL inspection | %s":"Ball Bounce | %s",
             w->stl.open?w->stl.name:input.title);
    if (w->stl.open) {
        ball_ui_painter_clear(r,color(u,SIMULATION_MENU_COLOR_BACKGROUND));
        ball_stl_view_draw(r,l->scene,&w->stl);
    }
    fill(r, (SDL_Rect){0, 0, l->width, 142},
         color(u, SIMULATION_MENU_COLOR_BACKGROUND));
    if (!text(u, r, u->heading, 12, 14, l->width - 24,
              color(u, SIMULATION_MENU_COLOR_TEXT_PRIMARY), title) ||
        !(w->stl.open?stl_details(u,r,l,&w->stl):diagnostics(u,w,r,l)))
        return false;
    fill(r, (SDL_Rect){0, l->height - 52, l->width, 52},
         color(u, SIMULATION_MENU_COLOR_BACKGROUND));
    if (!text(u, r, u->small, 12, l->height - 45, l->width - 24,
              color(u, w->message_error ? SIMULATION_MENU_COLOR_ERROR
                                        : SIMULATION_MENU_COLOR_TEXT_PRIMARY),
              w->job_message[0] && !w->message_error ? w->job_message : w->message))
        return false;
    const char *reason = u->hovered && u->hovered < 100
                             ? ball_workbench_disabled_reason(
                                   w, (BallWorkbenchCommand)u->hovered)
                             : NULL;
    if (!text(u, r, u->small, 12, l->height - 23, l->width - 24,
              color(u, SIMULATION_MENU_COLOR_TEXT_MUTED),
              reason
                  ? reason
                  : w->stl.open
                    ? "Click to add path points. Start outside the bounds. Change slice to pick in 3D."
                    : "Initial edits require pause. Walls/geometry/mass/gravity "
                      "are fixed. Display changes do not change input."))
        return false;
    if (w->stl.open && w->modal==BALL_WB_NO_MODAL && !draw_fields(u,w,r,window,l))
        return false;
    if (w->modal != BALL_WB_NO_MODAL) {
        SDL_SetRenderDrawBlendMode(r, SDL_BLENDMODE_BLEND);
        fill(r, (SDL_Rect){0, 0, l->width, l->height},
             (SDL_Color){0, 0, 0, 165});
        SDL_SetRenderDrawBlendMode(r, SDL_BLENDMODE_NONE);
        float radius = kit_ui_corner_radius_clamp(u->style.theme.scale.radius_md, l->dialog.w, l->dialog.h);
        ball_ui_painter_rect(r,l->dialog,color(u,SIMULATION_MENU_COLOR_ACCENT),radius);
        SDL_Rect inside={l->dialog.x+1,l->dialog.y+1,l->dialog.w-2,l->dialog.h-2};
        ball_ui_painter_rect(r,inside,color(u,SIMULATION_MENU_COLOR_PANEL_RAISED),kit_ui_corner_radius_for_inset(radius,1));
        const char *heading =
            w->modal == BALL_WB_EDIT_MODAL   ? "Edit initial body"
            : w->modal == BALL_WB_SEED_MODAL ? "Resolve seed defaults"
            : w->modal == BALL_WB_OPEN_MODAL
                ? "Open experiment or exact checkpoint"
            : w->modal == BALL_WB_STL_OPEN_MODAL ? "Open prepared STL bundle"
            : w->modal == BALL_WB_SAVE_MODAL       ? "Save authored experiment"
            : w->modal == BALL_WB_CHECKPOINT_MODAL ? "Save exact checkpoint"
                                                   : "Unsaved authored input";
        if (!text(u, r, u->heading, l->dialog.x + 24, l->dialog.y + 16,
                  l->dialog.w - 48,
                  color(u, SIMULATION_MENU_COLOR_TEXT_PRIMARY), heading))
            return false;
        if (w->modal == BALL_WB_CONFIRM_MODAL) {
            if (!text(u, r, u->body, l->dialog.x + 24, l->dialog.y + 90,
                      l->dialog.w - 48,
                      color(u, SIMULATION_MENU_COLOR_TEXT_PRIMARY),
                      "Save initial input before leaving, discard it, or keep "
                      "working."))
                return false;
            if (!text(
                    u, r, u->small, l->dialog.x + 24, l->dialog.y + 120,
                    l->dialog.w - 48,
                    color(u, SIMULATION_MENU_COLOR_TEXT_MUTED),
                    "A checkpoint preserves execution; saving input preserves "
                    "initial authored values."))
                return false;
        }
        if (!draw_fields(u, w, r, window, l))
            return false;
        if (w->modal != BALL_WB_EDIT_MODAL &&
            w->modal != BALL_WB_CONFIRM_MODAL &&
            !text(u,r,u->small,l->dialog.x+24,l->dialog.y+(w->modal==BALL_WB_STL_OPEN_MODAL?216:168),
                  l->dialog.w - 48, color(u, SIMULATION_MENU_COLOR_TEXT_MUTED),
                  w->modal == BALL_WB_SEED_MODAL
                      ? "A changed seed regenerates native defaults; same seed "
                        "replays authored input."
                      : w->modal == BALL_WB_STL_OPEN_MODAL
                        ? "Paste the bundle directory and the revision returned by prepare-stl."
                        : "Use an absolute path. Cmd/Ctrl+V pastes. Tab selects "
                          "actions. Enter submits."))
            return false;
        /* Keep validation visible above the dialog actions, even with the scene
         * dimmed. */
        if (w->message_error &&
            !text(u, r, u->small, l->dialog.x + 24,
                  l->dialog.y + l->dialog.h - 82, l->dialog.w - 48,
                  color(u, SIMULATION_MENU_COLOR_ERROR), w->message))
            return false;
    }
    return buttons(u, w, r, l);
}
