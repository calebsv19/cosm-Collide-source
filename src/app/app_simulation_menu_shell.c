#include "app/app_simulation_menu_shell.h"
#include "app/ball_shared_ui.h"
#include "app/ball_picker_text.h"
#include "render/ball_ui_painter.h"
#include "app/app_simulation_menu_layout.h"
#include "app/app_simulation_menu_presentation.h"
#include "app/app_simulation_menu_search.h"
#include "app/app_simulation_menu_style.h"

#include <SDL2/SDL.h>
#include <SDL2/SDL_ttf.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef BALL_APP_DISPLAY_NAME
#define BALL_APP_DISPLAY_NAME "Collide"
#endif

#ifdef BALL_PICKER_NATIVE_TEST
void ball_picker_native_before(SimulationMenuState *,const SimulationMenuLayout *);
void ball_picker_native_after(SimulationMenuState *,SimulationMenuPresentation *);
#endif

enum {
    GROUP_H = 28,
    ROW_H = 48,
    ROW_GAP = 2,
    WHEEL_STEP = 54
};

typedef struct MenuFonts {
    TTF_Font* heading;
    TTF_Font* body;
    TTF_Font* small;
    float backing_scale;
} MenuFonts;

static int point_in_rect(int x, int y, SDL_Rect rect) {
    return x >= rect.x && x < rect.x + rect.w && y >= rect.y && y < rect.y + rect.h;
}

static int menu_env_enabled(const char* name) {
    const char* value = getenv(name);
    return value && (strcmp(value, "1") == 0 || strcmp(value, "true") == 0 ||
                     strcmp(value, "yes") == 0);
}

static void logical_point(SDL_Window* window, const SimulationMenuLayout* layout,
                          int window_x, int window_y, int* out_x, int* out_y) {
    int window_width = 0;
    int window_height = 0;
    double scale_x = 1.0;
    double scale_y = 1.0;
    if (window) SDL_GetWindowSize(window, &window_width, &window_height);
    if (layout && window_width > 0 && window_height > 0) {
        scale_x = (double)layout->width / (double)window_width;
        scale_y = (double)layout->height / (double)window_height;
    }
    if (out_x) *out_x = (int)lround((double)window_x * scale_x);
    if (out_y) *out_y = (int)lround((double)window_y * scale_y);
}

static void set_search_focus(BallMenuControls *controls, SimulationMenuState* state, int focused) {
    const int was_focused = simulation_menu_search_focused(state);
    simulation_menu_search_set_focused(state, focused);
    if(focused) for(uint32_t i=0;i<controls->surface.count;i++)
        if(controls->surface.keys[i].domain==1 && controls->surface.keys[i].value==6)
            controls->surface.interaction.focused_id=controls->surface.controls[i].id;
    if (!was_focused && focused) SDL_StartTextInput();
    if (was_focused && !focused) SDL_StopTextInput();
}

static TTF_Font* open_menu_font(const SimulationMenuFontSpec* spec, float backing_scale) {
    const char* resource_root = getenv("BALL_BOUNCE_SIM_RESOURCE_ROOT");
    char bundled_path[1024];
    const char* bundled_name;
    TTF_Font* font;
    static const char* paths[] = {
        "/System/Library/Fonts/SFNS.ttf",
        "/System/Library/Fonts/Supplemental/Arial.ttf",
        "/Library/Fonts/Arial.ttf"
    };
    size_t i;
    const int points = spec ? (int)(spec->point_size * backing_scale) : 0;
    if (!spec || points <= 0) return NULL;
    bundled_name = spec->role.weight >= CORE_FONT_WEIGHT_BOLD ? "Lato-Bold.ttf" : "Lato-Regular.ttf";
    if (resource_root && resource_root[0]) {
        snprintf(bundled_path, sizeof(bundled_path), "%s/fonts/%s", resource_root, bundled_name);
        font = TTF_OpenFont(bundled_path, points);
        if (font) {ball_ui_font_register(font,bundled_path,spec->point_size,points);return font;}
    }
    font = TTF_OpenFont(spec->role.fallback_path, points);
    if (font) {ball_ui_font_register(font,spec->role.fallback_path,spec->point_size,points);return font;}
    font = TTF_OpenFont(spec->role.primary_path, points);
    if (font) {ball_ui_font_register(font,spec->role.primary_path,spec->point_size,points);return font;}
    for (i = 0; i < sizeof(paths) / sizeof(paths[0]); ++i) {
        font = TTF_OpenFont(paths[i], points);
        if (font) {ball_ui_font_register(font,paths[i],spec->point_size,points);return font;}
    }
    return NULL;
}

static SDL_Color color(const SimulationMenuStyle* style, SimulationMenuColorRole role) {
    const SimulationMenuColor value = simulation_menu_style_color(style, role);
    return (SDL_Color){value.r, value.g, value.b, value.a};
}

static void fill(SDL_Renderer *r,SDL_Rect b,SDL_Color c) {ball_ui_painter_rect(r,b,c,0);}
static void outline(SDL_Renderer *r,SDL_Rect b,SDL_Color c) {ball_ui_painter_border(r,b,c);}
static void text(SDL_Renderer *r,TTF_Font *f,float scale,int x,int y,SDL_Color c,const char *value) {
    ball_ui_painter_text(r,f,scale,x,y,4096,c,value);
}

static const char* group_name(const SimulationMenuItem* item) {
    if (!item || !item->category) return "Other";
    if (strncmp(item->category, "Curated", 7) == 0) return "Curated";
    if (strcmp(item->category, "Collision Proof") == 0) return "Collision proofs";
    if (strcmp(item->category, "Diagnostic") == 0) return "Diagnostics";
    return item->category;
}

static int group_starts_at(const SimulationMenuState* state, size_t index) {
    SimulationMenuItem current;
    SimulationMenuItem previous;
    const int has_current = simulation_menu_visible_item_at(state, index, &current);
    const int has_previous = index && simulation_menu_visible_item_at(state, index - 1, &previous);
    return index == 0 || !has_current || !has_previous || strcmp(group_name(&current), group_name(&previous)) != 0;
}

static int row_top(const SimulationMenuState* state, size_t target) {
    size_t i;
    int y = 0;
    const size_t count = simulation_menu_visible_count(state);
    for (i = 0; i < count; ++i) {
        if (group_starts_at(state, i)) y += GROUP_H;
        if (i == target) return y;
        y += ROW_H + ROW_GAP;
    }
    return y;
}

static int content_height(const SimulationMenuState* state) {
    size_t i;
    int height = 0;
    const size_t count = simulation_menu_visible_count(state);
    for (i = 0; i < count; ++i) {
        if (group_starts_at(state, i)) height += GROUP_H;
        height += ROW_H + ROW_GAP;
    }
    return height > 0 ? height - ROW_GAP + 10 : 0;
}

static int max_scroll(const SimulationMenuState* state, const SimulationMenuLayout* layout) {
    const int maximum = content_height(state) - layout->list.h;
    return maximum > 0 ? maximum : 0;
}

static void clamp_scroll(SimulationMenuState* state, const SimulationMenuLayout* layout) {
    int offset = simulation_menu_scroll_offset(state);
    const int maximum = max_scroll(state, layout);
    if (offset > maximum) offset = maximum;
    if (offset < 0) offset = 0;
    simulation_menu_set_scroll_offset(state, offset);
}

static void ensure_selected_visible(SimulationMenuState* state, const SimulationMenuLayout* layout) {
    const size_t count = simulation_menu_visible_count(state);
    const size_t selected = simulation_menu_selected(state);
    int offset = simulation_menu_scroll_offset(state);
    int top;
    int bottom;
    if (!count || selected >= count) return;
    top = row_top(state, selected);
    bottom = top + ROW_H;
    if (top < offset) offset = top;
    else if (bottom > offset + layout->list.h) offset = bottom - layout->list.h;
    simulation_menu_set_scroll_offset(state, offset);
    clamp_scroll(state, layout);
}

static int picker_sync(BallMenuControls *u,const SimulationMenuLayout *l,const SimulationMenuState *s) {
    kit_ui_surface_begin(&u->surface,1+(uint32_t)s->section);
    for(uint64_t key=1;key<=3;key++) {
        SDL_Rect r=key<=3?l->mode[key-1]:key==4?l->secondary:l->run;
        if(kit_ui_surface_register(&u->surface,(KitUiSurfaceKey){1,key},
            (KitRenderRect){r.x,r.y,r.w,r.h},NULL,key<=3 || simulation_menu_visible_count(s)!=0,NULL).code!=CORE_OK)return 0;
    }
    kit_ui_surface_register(&u->surface,(KitUiSurfaceKey){1,6},
        (KitRenderRect){l->search.x,l->search.y,l->search.w,l->search.h},NULL,1,NULL);
    u->row_count=0;
    KitRenderRect clip={l->list.x,l->list.y,l->list.w,l->list.h};
    for(size_t i=0;i<simulation_menu_visible_count(s);i++) {
        SimulationMenuItem item;if(!simulation_menu_visible_item_at(s,i,&item))continue;
        int y=l->list.y+row_top(s,i)-simulation_menu_scroll_offset(s);
        if(y+ROW_H<=l->list.y || y>=l->list.y+l->list.h)continue;
        uint64_t key=1469598103934665603ULL;
        for(const unsigned char *p=(const unsigned char *)item.id;*p;p++){key^=*p;key*=1099511628211ULL;}
        if(u->row_count>=KIT_UI_INTERACTION_CONTROL_MAX-6)return 0;
        u->row_keys[u->row_count]=key;u->row_indices[u->row_count++]=i;
        if(kit_ui_surface_register(&u->surface,(KitUiSurfaceKey){2,key},
            (KitRenderRect){l->list.x+1,y,l->list.w-12,ROW_H},&clip,1,NULL).code!=CORE_OK)return 0;
    }
    for(uint64_t key=4;key<=5;key++) {
        SDL_Rect r=key==4?l->secondary:l->run;
        if(kit_ui_surface_register(&u->surface,(KitUiSurfaceKey){1,key},
            (KitRenderRect){r.x,r.y,r.w,r.h},NULL,simulation_menu_visible_count(s)!=0,NULL).code!=CORE_OK)return 0;
    }
    return kit_ui_surface_end(&u->surface).code==CORE_OK;
}

static void draw_modes(SDL_Renderer* renderer, const MenuFonts* fonts,
                       const SimulationMenuStyle* style, const SimulationMenuState* state,
                       const SimulationMenuLayout* layout, const BallMenuControls* controls) {
    static const char* labels[] = {"2D", "3D", "Scenes"};
    size_t i;
    for (i = 0; i < SIMULATION_MENU_SECTION_COUNT; ++i) {
        const SDL_Rect rect = layout->mode[i];
        const int selected = state->section == (SimulationMenuSection)i;
        KitUiButtonState button = ball_ui_menu_state(controls, i + 1);
        button.selected = selected;
        ball_ui_draw_button(renderer, rect, fonts->body, fonts->backing_scale,
            &style->theme, button, labels[i], 0, 1);
    }
}

static void draw_scrollbar(SDL_Renderer* renderer, const SimulationMenuStyle* style,
                           const SimulationMenuState* state, const SimulationMenuLayout* layout) {
    KitUiSdlScrollbarLayout scrollbar;
    kit_ui_sdl_scrollbar_layout(&layout->list,content_height(state),simulation_menu_scroll_offset(state),&scrollbar);
    if(!scrollbar.scrollable)return;
    ball_ui_painter_rect(renderer,scrollbar.track,color(style,SIMULATION_MENU_COLOR_BORDER),2);
    ball_ui_painter_rect(renderer,scrollbar.thumb,color(style,SIMULATION_MENU_COLOR_TEXT_MUTED),2);
}

static void draw_list(SDL_Window* window, SDL_Renderer* renderer, const MenuFonts* fonts,
                      const SimulationMenuStyle* style, const SimulationMenuState* state,
                      const SimulationMenuLayout* layout, const BallMenuControls *controls) {
    const SDL_Rect list = layout->list;
    const size_t count = simulation_menu_visible_count(state);
    const size_t selected = simulation_menu_selected(state);
    const int offset = simulation_menu_scroll_offset(state);
    int mouse_x = 0;
    int mouse_y = 0;
    size_t i;
    fill(renderer, list, color(style, SIMULATION_MENU_COLOR_PANEL));
    outline(renderer, list, color(style, SIMULATION_MENU_COLOR_BORDER));
    SDL_GetMouseState(&mouse_x, &mouse_y);
    logical_point(window, layout, mouse_x, mouse_y, &mouse_x, &mouse_y);
    ball_ui_painter_clip(renderer, &list);
    for (i = 0; i < count; ++i) {
        SimulationMenuItem item;
        const int top = row_top(state, i);
        SDL_Rect row = {list.x + 1, list.y + top - offset, list.w - 12, ROW_H};
        const int hovered = point_in_rect(mouse_x, mouse_y, row) && point_in_rect(mouse_x, mouse_y, list);
        if (!simulation_menu_visible_item_at(state, i, &item)) continue;
        if(row.y+ROW_H<=list.y || row.y-GROUP_H>=list.y+list.h)continue;
        if (group_starts_at(state, i)) {
            text(renderer, fonts->small, fonts->backing_scale,
                 list.x + 14, row.y - GROUP_H + 7,
                 color(style, SIMULATION_MENU_COLOR_TEXT_MUTED), group_name(&item));
        }
        if (i == selected || hovered) {
            fill(renderer, row, color(style, SIMULATION_MENU_COLOR_PANEL_RAISED));
        }
        if (i == selected) {
            fill(renderer, (SDL_Rect){row.x, row.y, 3, row.h}, color(style, SIMULATION_MENU_COLOR_ACCENT));
        }
        KitUiSurfaceKey focus={0};
        if(kit_ui_surface_key(&controls->surface,controls->surface.interaction.focused_id,&focus) && focus.domain==2) {
            for(size_t j=0;j<controls->row_count;j++)if(controls->row_keys[j]==focus.value && controls->row_indices[j]==i)
                outline(renderer,row,color(style,SIMULATION_MENU_COLOR_ACCENT));
        }
        text(renderer, fonts->body, fonts->backing_scale, row.x + 14, row.y + 13,
             color(style, SIMULATION_MENU_COLOR_TEXT_PRIMARY), item.title);
        if (item.kind == SIMULATION_MENU_ITEM_SCENE && item.favorite && i != selected) {
            text(renderer, fonts->small, fonts->backing_scale, row.x + row.w - 74, row.y + 15,
                 color(style, SIMULATION_MENU_COLOR_ACCENT), "Favorite");
        }
        if (i == selected) {
            text(renderer, fonts->small, fonts->backing_scale, row.x + row.w - 46, row.y + 15,
                 color(style, SIMULATION_MENU_COLOR_ACCENT), "Run");
        }
    }
    if (!count) {
        text(renderer, fonts->body, fonts->backing_scale, list.x + 14, list.y + 18,
             color(style, SIMULATION_MENU_COLOR_TEXT_MUTED),
             state->section == SIMULATION_MENU_SCENES
                 ? "Save a 2D or 3D preset to create a scene."
                 : "No matching presets");
    }
    ball_ui_painter_clip(renderer, NULL);
    draw_scrollbar(renderer, style, state, layout);
}

static void draw_footer(SDL_Renderer* renderer, const MenuFonts* fonts,
                        const SimulationMenuStyle* style, const SimulationMenuState* state,
                        const SimulationMenuLayout* layout, const BallMenuControls* controls) {
    const size_t count = simulation_menu_visible_count(state);
    SimulationMenuItem selected;
    const int has_selected = count && simulation_menu_visible_item_at(state, simulation_menu_selected(state), &selected);
    const SDL_Rect secondary = layout->secondary;
    const SDL_Rect run = layout->run;
    if (has_selected) {
        const SDL_Rect description_clip = {
            layout->margin,
            layout->footer_text_y,
            secondary.x - layout->margin - 12,
            run.h,
        };
        ball_ui_painter_clip(renderer, &description_clip);
        text(renderer, fonts->small, fonts->backing_scale, layout->margin, layout->footer_text_y,
             color(style, SIMULATION_MENU_COLOR_TEXT_MUTED), selected.description);
        ball_ui_painter_clip(renderer, NULL);
        ball_ui_draw_button(renderer, secondary, fonts->small, fonts->backing_scale,
            &style->theme, ball_ui_menu_state(controls, 4),
            selected.kind == SIMULATION_MENU_ITEM_SCENE
                ? (selected.favorite ? "Unfavorite" : "Favorite") : "Save Scene", 0, 0);
        ball_ui_draw_button(renderer, run, fonts->body, fonts->backing_scale,
            &style->theme, ball_ui_menu_state(controls, 5), "Run", 1, 0);
    }
}

static void draw_menu(SDL_Window* window, SDL_Renderer* renderer, const MenuFonts* fonts,
                      const SimulationMenuStyle* style, SimulationMenuState* state,
                      const SimulationMenuLayout* layout, BallMenuControls* controls) {
    const SDL_Color background = color(style, SIMULATION_MENU_COLOR_BACKGROUND);
    ball_ui_painter_begin(renderer,layout->width,layout->height);
    ball_ui_painter_clip(renderer,NULL);
    ball_ui_painter_clear(renderer,background);
    text(renderer, fonts->heading, fonts->backing_scale, layout->title_x, layout->title_y,
         color(style, SIMULATION_MENU_COLOR_TEXT_PRIMARY), BALL_APP_DISPLAY_NAME);
    draw_modes(renderer, fonts, style, state, layout, controls);
    ball_picker_text_draw(controls,state,window,renderer,fonts->body,fonts->backing_scale,style,layout->search);
    draw_list(window, renderer, fonts, style, state, layout, controls);
    draw_footer(renderer, fonts, style, state, layout, controls);
}

static SimulationMenuSection section_at_point(const SimulationMenuLayout* layout, int x, int y) {
    size_t i;
    for (i = 0; i < SIMULATION_MENU_SECTION_COUNT; ++i) {
        if (point_in_rect(x, y, layout->mode[i])) return (SimulationMenuSection)i;
    }
    return SIMULATION_MENU_SECTION_COUNT;
}

static void activate_secondary(SimulationMenuState* state) {
    SimulationMenuItem selected;
    const size_t count = simulation_menu_visible_count(state);
    char created_id[BALL_SCENE_ID_CAP];
    size_t i;
    if (!state || !state->scene_library || !count ||
        !simulation_menu_visible_item_at(state, simulation_menu_selected(state), &selected)) return;
    if (selected.kind == SIMULATION_MENU_ITEM_SCENE) {
        snprintf(created_id, sizeof(created_id), "%s", selected.id);
        if (!ball_scene_library_set_favorite(state->scene_library, created_id, !selected.favorite)) return;
    } else {
        BallSceneProject created;
        if (!ball_scene_library_create(state->scene_library, selected.preset, NULL, &created)) return;
        snprintf(created_id, sizeof(created_id), "%s", created.id);
        simulation_menu_set_section(state, SIMULATION_MENU_SCENES);
    }
    simulation_menu_set_selected(state, 0);
    simulation_menu_set_scroll_offset(state, 0);
    for (i = 0; i < simulation_menu_visible_count(state); ++i) {
        SimulationMenuItem item;
        if (simulation_menu_visible_item_at(state, i, &item) && strcmp(item.id, created_id) == 0) {
            simulation_menu_set_selected(state, i);
            break;
        }
    }
}

static int run_simulation_menu_internal(
    SimulationMenuState* state,
    int proof_mode,
    SimulationMenuResult* out_result) {
    SDL_Window* window = NULL;
    SDL_Renderer* renderer = NULL;
    SimulationMenuPresentation presentation = {0};
    MenuFonts fonts = {0};
    SimulationMenuStyle style;
    SimulationMenuFontSpec heading_spec;
    SimulationMenuFontSpec body_spec;
    SimulationMenuFontSpec small_spec;
    SimulationMenuResult result = {SIMULATION_MENU_ACTION_QUIT, NULL};
    int running = 1;
    int launch_requested = 0;
    int window_width = SIMULATION_MENU_DEFAULT_WIDTH;
    int window_height = SIMULATION_MENU_DEFAULT_HEIGHT;
    int lifecycle_ok = 0;
    SimulationMenuLayout layout;
    BallMenuControls controls = {0};
    if (!state || !simulation_menu_style_init(&style)) return 0;
    if (SDL_Init(SDL_INIT_VIDEO) != 0 || TTF_Init() != 0) return 0;
    window = SDL_CreateWindow(BALL_APP_DISPLAY_NAME, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                              SIMULATION_MENU_DEFAULT_WIDTH, SIMULATION_MENU_DEFAULT_HEIGHT,
                              simulation_menu_presentation_window_flags() |
                                  (proof_mode ? SDL_WINDOW_HIDDEN : SDL_WINDOW_SHOWN));
    if (window && simulation_menu_presentation_init(&presentation, window)) {
        renderer = simulation_menu_presentation_canvas(&presentation);
    } else if (!menu_env_enabled("BALL_BOUNCE_SIM_REQUIRE_VULKAN")) {
        simulation_menu_presentation_destroy(&presentation);
        if (window) SDL_DestroyWindow(window);
        window = SDL_CreateWindow(
            BALL_APP_DISPLAY_NAME, SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
            SIMULATION_MENU_DEFAULT_WIDTH, SIMULATION_MENU_DEFAULT_HEIGHT,
            simulation_menu_presentation_sdl_fallback_window_flags() |
                (proof_mode ? SDL_WINDOW_HIDDEN : SDL_WINDOW_SHOWN));
        if (window &&
            simulation_menu_presentation_init_sdl_fallback(&presentation, window))
            renderer = simulation_menu_presentation_canvas(&presentation);
    }
    if (!window || !renderer) goto cleanup;
    SDL_SetWindowMinimumSize(window, SIMULATION_MENU_MIN_WIDTH, SIMULATION_MENU_MIN_HEIGHT);
    SDL_GetWindowSize(window, &window_width, &window_height);
    fonts.backing_scale = simulation_menu_presentation_backing_scale(&presentation);
    if (fonts.backing_scale < 1.0f) fonts.backing_scale = 1.0f;
    if (!simulation_menu_style_font(&style, SIMULATION_MENU_FONT_HEADING, &heading_spec) ||
        !simulation_menu_style_font(&style, SIMULATION_MENU_FONT_BODY, &body_spec) ||
        !simulation_menu_style_font(&style, SIMULATION_MENU_FONT_SMALL, &small_spec)) goto cleanup;
    fonts.heading = open_menu_font(&heading_spec, fonts.backing_scale);
    fonts.body = open_menu_font(&body_spec, fonts.backing_scale);
    fonts.small = open_menu_font(&small_spec, fonts.backing_scale);
    if (!fonts.heading || !fonts.body || !fonts.small) goto cleanup;
    simulation_menu_layout_compute(window_width, window_height, &layout);
    SDL_RenderSetLogicalSize(renderer, window_width, window_height);
    if (proof_mode == 2) {
        if (simulation_menu_presentation_backend_kind(&presentation) !=
            BALL_BOUNCE_SIM_RENDERER_BACKEND_SDL)
            goto cleanup;
        picker_sync(&controls,&layout,state);
        draw_menu(window, renderer, &fonts, &style, state, &layout, &controls);
        if (!simulation_menu_presentation_present(&presentation)) goto cleanup;
        printf("BALL_BOUNCE_SIM_MENU_SDL_FALLBACK schema=1 status=pass "
               "window=recreated backend=sdl canvas=direct lifecycle=menu\n");
        lifecycle_ok = 1;
        goto cleanup;
    }
    if (proof_mode == 1) {
        const char* initial_capture = getenv("BALL_BOUNCE_SIM_MENU_INITIAL_CAPTURE");
        const char* resized_capture = getenv("BALL_BOUNCE_SIM_MENU_RESIZED_CAPTURE");
        const float initial_scale = fonts.backing_scale;
        int initial_drawable_width = presentation.drawable_width;
        int initial_drawable_height = presentation.drawable_height;
        int input_x = 0;
        int input_y = 0;
        if (!initial_capture || !initial_capture[0]) initial_capture = "ball-bounce-menu-initial.bmp";
        if (!resized_capture || !resized_capture[0]) resized_capture = "ball-bounce-menu-resized.bmp";
        logical_point(window, &layout,
                      layout.mode[SIMULATION_MENU_3D].x +
                          layout.mode[SIMULATION_MENU_3D].w / 2,
                      layout.mode[SIMULATION_MENU_3D].y +
                          layout.mode[SIMULATION_MENU_3D].h / 2,
                      &input_x, &input_y);
        if (!simulation_menu_presentation_verify_vulkan(&presentation, "menu_initial") ||
            section_at_point(&layout, input_x, input_y) != SIMULATION_MENU_3D ||
            !simulation_menu_presentation_request_capture(&presentation, initial_capture))
            goto cleanup;
        picker_sync(&controls,&layout,state);
        draw_menu(window, renderer, &fonts, &style, state, &layout, &controls);
        if (!simulation_menu_presentation_present(&presentation)) goto cleanup;
        SDL_SetWindowSize(window, 1000, 650);
        SDL_Delay(250u);
        SDL_PumpEvents();
        if (!simulation_menu_presentation_sync(&presentation)) goto cleanup;
        renderer = simulation_menu_presentation_canvas(&presentation);
        SDL_GetWindowSize(window, &window_width, &window_height);
        simulation_menu_layout_compute(window_width, window_height, &layout);
        if (!renderer ||
            fabs((double)simulation_menu_presentation_backing_scale(&presentation) -
                 (double)initial_scale) > 0.05 ||
            !simulation_menu_presentation_request_capture(&presentation, resized_capture))
            goto cleanup;
        picker_sync(&controls,&layout,state);
        draw_menu(window, renderer, &fonts, &style, state, &layout, &controls);
        if (!simulation_menu_presentation_present(&presentation) ||
            !simulation_menu_presentation_verify_vulkan(&presentation, "menu_resized"))
            goto cleanup;
        printf("BALL_BOUNCE_SIM_MENU_VULKAN schema=1 status=pass "
               "backend=vulkan input=logical-window input_probe=pass text=retina canvas=drawable "
               "resize=recreated lifecycle=menu initial=%dx%d resized=%dx%d "
               "initial_scale=%.3f resized_scale=%.3f initial_capture=%s "
               "resized_capture=%s\n",
               initial_drawable_width, initial_drawable_height,
               presentation.drawable_width, presentation.drawable_height,
               initial_scale, presentation.backing_scale,
               initial_capture, resized_capture);
        lifecycle_ok = 1;
        goto cleanup;
    }
    while (running) {
        SDL_Event event;
        size_t count = simulation_menu_visible_count(state);
        if (count && simulation_menu_selected(state) >= count) simulation_menu_set_selected(state, count - 1);
        clamp_scroll(state, &layout);
#ifdef BALL_PICKER_NATIVE_TEST
        ball_picker_native_before(state,&layout);
#endif
        while (SDL_PollEvent(&event)) {
            count = simulation_menu_visible_count(state);
            SDL_Event mapped = event;
            if (!picker_sync(&controls,&layout,state)) {
                running = 0; break;
            }
            if (event.type == SDL_MOUSEMOTION)
                logical_point(window, &layout, event.motion.x, event.motion.y, &mapped.motion.x, &mapped.motion.y);
            else if (event.type == SDL_MOUSEBUTTONDOWN || event.type == SDL_MOUSEBUTTONUP)
                logical_point(window, &layout, event.button.x, event.button.y, &mapped.button.x, &mapped.button.y);
            if(event.type==SDL_WINDOWEVENT && (event.window.event==SDL_WINDOWEVENT_FOCUS_LOST || event.window.event==SDL_WINDOWEVENT_HIDDEN)) {
                set_search_focus(&controls,state,0);kit_ui_text_cancel_composition(&controls.search);
            }
            if(ball_ui_menu_scroll(&controls,state,layout.list,content_height(state),&mapped)) {
                set_search_focus(&controls,state,0);continue;
            }
            if(ball_picker_text_event(&controls,state,&mapped))continue;
            int claimed = 0;
            int action = 0;
            if(!state->search_focused || (event.type!=SDL_KEYDOWN && event.type!=SDL_KEYUP))
                action=ball_ui_menu_event(&controls,&mapped,&claimed);
            if(event.type==SDL_KEYDOWN && event.key.keysym.sym==SDLK_TAB && claimed) {
                KitUiSurfaceKey focus={0};
                kit_ui_surface_key(&controls.surface,controls.surface.interaction.focused_id,&focus);
                set_search_focus(&controls,state,focus.domain==1 && focus.value==6);
            }
            if (action) {
                set_search_focus(&controls,state,action==6);
                if(action==6) {
                    if(event.type==SDL_MOUSEBUTTONUP) ball_picker_text_hit(&controls,state,fonts.body,fonts.backing_scale,layout.search,
                        mapped.button.x,mapped.button.y,(SDL_GetModState()&KMOD_SHIFT)!=0);
                } else if(action>=100) {
                    simulation_menu_set_selected(state,(size_t)(action-100));
                    if((event.type==SDL_MOUSEBUTTONUP && event.button.clicks>=2) || (event.type==SDL_KEYUP && event.key.keysym.sym==SDLK_RETURN)){launch_requested=1;running=0;}
                } else if (action <= 3) simulation_menu_set_section(state, (SimulationMenuSection)(action - 1));
                else if (action == 4) activate_secondary(state);
                else { launch_requested = 1; running = 0; }
                ensure_selected_visible(state, &layout);
                continue;
            }
            if(claimed)continue;
            if(event.type==SDL_MOUSEBUTTONDOWN && event.button.button==SDL_BUTTON_LEFT)set_search_focus(&controls,state,0);
            if (event.type == SDL_QUIT) {
                running = 0;
            } else if (event.type == SDL_WINDOWEVENT &&
                       (event.window.event == SDL_WINDOWEVENT_SIZE_CHANGED ||
                        event.window.event == SDL_WINDOWEVENT_RESIZED)) {
                window_width = event.window.data1;
                window_height = event.window.data2;
                simulation_menu_layout_compute(window_width, window_height, &layout);
                if (!simulation_menu_presentation_sync(&presentation)) {
                    running = 0;
                    continue;
                }
                renderer = simulation_menu_presentation_canvas(&presentation);
                ensure_selected_visible(state, &layout);

            } else if (event.type == SDL_MOUSEWHEEL) {
                int mouse_x = 0;
                int mouse_y = 0;
                int logical_x = 0;
                int logical_y = 0;
                int offset;
                SDL_GetMouseState(&mouse_x, &mouse_y);
                logical_point(window, &layout, mouse_x, mouse_y, &logical_x, &logical_y);
                if (point_in_rect(logical_x, logical_y, layout.list)) {
                    KitUiScrollResult scroll=kit_ui_eval_scroll((KitRenderRect){layout.list.x,layout.list.y,layout.list.w,layout.list.h},
                        simulation_menu_scroll_offset(state),content_height(state),-event.wheel.y*WHEEL_STEP);
                    offset=(int)scroll.offset_y;
                    simulation_menu_set_scroll_offset(state, offset);
                    clamp_scroll(state, &layout);
                }
            } else if (event.type == SDL_KEYDOWN) {
                const SDL_Keycode key = event.key.keysym.sym;
                const SDL_Keymod modifiers = event.key.keysym.mod;
                count = simulation_menu_visible_count(state);
                if (key == SDLK_ESCAPE) {
                    if (simulation_menu_search_focused(state)) set_search_focus(&controls,state, 0);
                    else running = 0;
                } else if (key == SDLK_f && (modifiers & (KMOD_CTRL | KMOD_GUI))) {
                    set_search_focus(&controls,state, 1);
                } else if (key == SDLK_1 || key == SDLK_2 || key == SDLK_3) {
                    if (simulation_menu_search_focused(state)) continue;
                    set_search_focus(&controls,state, 0);
                    simulation_menu_set_section(state, key == SDLK_1 ? SIMULATION_MENU_2D :
                                                       (key == SDLK_2 ? SIMULATION_MENU_3D : SIMULATION_MENU_SCENES));
                    ensure_selected_visible(state, &layout);
                } else if (key == SDLK_TAB) {
                    set_search_focus(&controls,state,0);
                    int ignored=0;ball_ui_menu_event(&controls,&mapped,&ignored);
                    KitUiSurfaceKey focus={0};kit_ui_surface_key(&controls.surface,controls.surface.interaction.focused_id,&focus);
                    set_search_focus(&controls,state,focus.domain==1 && focus.value==6);
                } else if (key == SDLK_RIGHT || key == SDLK_LEFT) {
                    if (simulation_menu_search_focused(state)) continue;
                    int next = (int)state->section + (key == SDLK_LEFT ? -1 : 1);
                    if (next < 0) next = SIMULATION_MENU_SECTION_COUNT - 1;
                    if (next >= SIMULATION_MENU_SECTION_COUNT) next = 0;
                    simulation_menu_set_section(state, (SimulationMenuSection)next);
                    ensure_selected_visible(state, &layout);
                } else if (key == SDLK_DOWN && simulation_menu_selected(state) + 1 < count) {
                    simulation_menu_set_selected(state, simulation_menu_selected(state) + 1);
                    ensure_selected_visible(state, &layout);
                } else if (key == SDLK_UP && simulation_menu_selected(state) > 0) {
                    simulation_menu_set_selected(state, simulation_menu_selected(state) - 1);
                    ensure_selected_visible(state, &layout);

                } else if (key == SDLK_RETURN && count) {
                    if (simulation_menu_search_focused(state)) set_search_focus(&controls,state, 0);
                    else {
                        launch_requested = 1;
                        running = 0;
                    }
                }
            }
        }
        if(!simulation_menu_presentation_sync(&presentation)){running=0;break;}
        renderer=simulation_menu_presentation_canvas(&presentation);
        float next_scale=simulation_menu_presentation_backing_scale(&presentation);
        if(fabsf(next_scale-fonts.backing_scale)>0.001f) {
            ball_ui_font_close(fonts.heading);ball_ui_font_close(fonts.body);ball_ui_font_close(fonts.small);
            fonts.backing_scale=next_scale;
            fonts.heading=open_menu_font(&heading_spec,next_scale);
            fonts.body=open_menu_font(&body_spec,next_scale);
            fonts.small=open_menu_font(&small_spec,next_scale);
            if(!fonts.heading || !fonts.body || !fonts.small){running=0;break;}
        }
        picker_sync(&controls,&layout,state);
        draw_menu(window, renderer, &fonts, &style, state, &layout, &controls);
#ifdef BALL_PICKER_NATIVE_TEST
        ball_picker_native_after(state,&presentation);
#endif
        if (!simulation_menu_presentation_present(&presentation)) running = 0;
    }
    lifecycle_ok = 1;
    if (launch_requested && simulation_menu_visible_count(state)) {
        SimulationMenuItem selected;
        result.action = SIMULATION_MENU_ACTION_LAUNCH;
        if (simulation_menu_visible_item_at(state, simulation_menu_selected(state), &selected))
            result.launch_id = selected.id;
    }
cleanup:
    set_search_focus(&controls,state, 0);
    if (fonts.small) ball_ui_font_close(fonts.small);
    if (fonts.body) ball_ui_font_close(fonts.body);
    if (fonts.heading) ball_ui_font_close(fonts.heading);
    simulation_menu_presentation_destroy(&presentation);
    if (window) SDL_DestroyWindow(window);
    TTF_Quit();
    SDL_Quit();
    if (out_result) *out_result = result;
    return lifecycle_ok;
}

SimulationMenuResult run_simulation_menu_app(SimulationMenuState* state) {
    SimulationMenuResult result = {SIMULATION_MENU_ACTION_QUIT, NULL};
    (void)run_simulation_menu_internal(state, 0, &result);
    return result;
}

int run_simulation_menu_vulkan_self_test(void) {
    SimulationMenuState state;
    simulation_menu_state_init(&state);
    return run_simulation_menu_internal(&state, 1, NULL) ? 0 : 1;
}

int run_simulation_menu_sdl_fallback_self_test(void) {
    SimulationMenuState state;
    simulation_menu_state_init(&state);
    return run_simulation_menu_internal(&state, 2, NULL) ? 0 : 1;
}
