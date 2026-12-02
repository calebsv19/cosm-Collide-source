#include "render/ball_ui_painter.h"
#include "render/ball_depth_queue.h"
#include "kit_ui_sdl.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if BALL_BOUNCE_SIM_USE_VULKAN
#include "kit_render_external_text.h"
#include "vk_renderer.h"
/* Shared command executor is also used by kit_render's full backend. The host
 * owns begin/end because its compatibility viewport precedes this UI layer. */
CoreResult kit_render_vk_prepare_command(VkRenderer *, const KitRenderCommand *);
CoreResult kit_render_vk_draw_command(VkRenderer *, const KitRenderFrame *,
                                      const KitRenderCommand *);
#endif
#define BALL_UI_COMMANDS 2048
#define BALL_UI_TEXT_BYTES 65536
struct BallUiPainter {
    SDL_Renderer *canvas;
    struct BallUiPainter *next;
    KitRenderCommand commands[BALL_UI_COMMANDS];
    TTF_Font *fonts[BALL_UI_COMMANDS];
    SDL_Color colors[BALL_UI_COMMANDS];
    char text[BALL_UI_TEXT_BYTES];
    size_t used;
    KitRenderCommandBuffer buffer;
    KitRenderFrame frame;
    int active, failed, opaque, reported;
    TTF_Font *label_fonts[CORE_FONT_TEXT_SIZE_COUNT];
    int owns_ttf;
    BallDepthQueue *depth_queue;
    int clip_enabled;
    SDL_Rect clip;
};
static BallUiPainter *painters;
static BallUiPainter *find(SDL_Renderer *r) {
    for (BallUiPainter *p = painters; p; p = p->next)
        if (p->canvas == r)
            return p;
    return NULL;
}
BallUiPainter *ball_ui_painter_create(SDL_Renderer *r) {
    BallUiPainter *p = calloc(1, sizeof(*p));
    if (!p)
        return NULL;
    p->depth_queue=ball_depth_queue_create();
    if(!p->depth_queue){free(p);return NULL;}
    p->canvas = r;
    p->next = painters;
    painters = p;
    p->buffer = (KitRenderCommandBuffer){p->commands, BALL_UI_COMMANDS, 0};
    return p;
}
void ball_ui_painter_destroy(BallUiPainter *p) {
    if (!p)
        return;
    BallUiPainter **at = &painters;
    while (*at && *at != p)
        at = &(*at)->next;
    if (*at)
        *at = p->next;
    for (int i = 0; i < CORE_FONT_TEXT_SIZE_COUNT; ++i)
        ball_ui_font_close(p->label_fonts[i]);
    if (p->owns_ttf) TTF_Quit();
    ball_depth_queue_destroy(p->depth_queue);
    free(p);
}
void ball_ui_painter_begin(SDL_Renderer *r, int w, int h) {
    BallUiPainter *p = find(r);
    if (!p)
        return;
    p->buffer.count = p->used = 0;
    p->clip_enabled=0;
    ball_depth_queue_reset(p->depth_queue);
    p->active = 1;
    p->opaque = 0;
    p->failed = w <= 0 || h <= 0;
    p->frame = (KitRenderFrame){(uint32_t)w, (uint32_t)h, &p->buffer};
}
static int accepted(BallUiPainter *p, CoreResult result) {
    if (result.code != CORE_OK) {
        fprintf(stderr,"Ball UI recording failed: %s command=%zu\n",result.message,p->buffer.count);
        p->failed=1;
    }
    return !p->failed;
}
void ball_ui_painter_clip(SDL_Renderer *r, const SDL_Rect *clip) {
    SDL_RenderSetClipRect(r, clip);
    BallUiPainter *p = find(r);
    if (!p || !p->active)
        return;
    if (p->clip_enabled == (clip != NULL) && (!clip ||
        (p->clip.x==clip->x && p->clip.y==clip->y && p->clip.w==clip->w && p->clip.h==clip->h))) return;
    p->clip_enabled=clip!=NULL;if(clip)p->clip=*clip;
    accepted(p, clip ? kit_render_push_set_clip(&p->frame,
                                                (KitRenderRect){clip->x, clip->y, clip->w, clip->h})
                     : kit_render_push_clear_clip(&p->frame));
}
void ball_ui_painter_clear(SDL_Renderer *r, SDL_Color c) {
    BallUiPainter *p = find(r);
    if (p && p->active) {
        accepted(p, kit_render_push_clear(&p->frame, (KitRenderColor){c.r, c.g, c.b, c.a}));
        p->opaque = c.a == 255;
    } else {
        SDL_SetRenderDrawColor(r, c.r, c.g, c.b, c.a);
        SDL_RenderClear(r);
    }
}
int ball_ui_painter_rect(SDL_Renderer *r, SDL_Rect b, SDL_Color c, float radius) {
    BallUiPainter *p = find(r);
    if (b.w <= 0 || b.h <= 0)
        return 1;
    if (p && p->active) {
        KitRenderRectCommand command = {
            {b.x, b.y, b.w, b.h}, radius, {c.r, c.g, c.b, c.a}, kit_render_identity_transform()};
        return accepted(p, kit_render_push_rect(&p->frame, &command));
    }
    SDL_SetRenderDrawColor(r, c.r, c.g, c.b, c.a);
    if (radius > 0) {
        kit_ui_sdl_fill_rounded_rect(r, &b, (int)radius, (KitRenderColor){c.r, c.g, c.b, c.a});
        return 1;
    }
    return SDL_RenderFillRect(r, &b) == 0;
}
static SDL_Color current_color(SDL_Renderer *r) {
    SDL_Color c = {0};
    SDL_GetRenderDrawColor(r, &c.r, &c.g, &c.b, &c.a);
    return c;
}
void ball_ui_painter_begin_canvas(SDL_Renderer *r) {
    int w = 0, h = 0;
    SDL_RenderGetLogicalSize(r, &w, &h);
    if (w <= 0 || h <= 0) SDL_GetRendererOutputSize(r, &w, &h);
    ball_ui_painter_begin(r, w, h);
}
void ball_ui_painter_clear_current(SDL_Renderer *r) {
    ball_ui_painter_clear(r, current_color(r));
}
int ball_ui_painter_fill_current(SDL_Renderer *r, const SDL_Rect *b) {
    return b && ball_ui_painter_rect(r, *b, current_color(r), 0);
}
int ball_ui_painter_border_current(SDL_Renderer *r, const SDL_Rect *b) {
    return b && ball_ui_painter_border(r, *b, current_color(r));
}
int ball_ui_painter_line(SDL_Renderer *r, int x0, int y0, int x1, int y1) {
    BallUiPainter *p = find(r);
    if (!p || !p->active) return SDL_RenderDrawLine(r, x0, y0, x1, y1) == 0;
    SDL_Color c = current_color(r);
    KitRenderLineCommand cmd = {{x0, y0}, {x1, y1}, 1.0f,
        {c.r, c.g, c.b, c.a}, kit_render_identity_transform()};
    return accepted(p, kit_render_push_line(&p->frame, &cmd));
}
int ball_ui_painter_circle(SDL_Renderer *r, int x, int y, int radius) {
    if (radius <= 0) return 1;
    return ball_ui_painter_rect(r, (SDL_Rect){x-radius,y-radius,2*radius,2*radius},
                                current_color(r), radius);
}
/* Resolve shared roles/tiers, retain native fonts for the painter lifetime.
 * The explicit SDL fallback borrows no queued font and balances its TTF ref. */
int ball_ui_painter_label(SDL_Renderer *r, int x, int y, CoreFontTextSizeTier tier,
                          SDL_Color color, const char *text) {
    if (tier < 0 || tier >= CORE_FONT_TEXT_SIZE_COUNT) return 0;
    BallUiPainter *p = find(r);
    int owns_ttf = 0;
    TTF_Font *font = p ? p->label_fonts[tier] : NULL;
    if (!font) {
        if (!TTF_WasInit()) {
            if (TTF_Init() != 0) return 0;
            owns_ttf = 1;
            if (p) p->owns_ttf = 1;
        }
        CoreFontPreset preset;
        CoreFontRoleSpec role;
        int points = 0;
        if (core_font_get_preset(CORE_FONT_PRESET_IDE, &preset).code != CORE_OK ||
            core_font_resolve_role(&preset, CORE_FONT_ROLE_UI_REGULAR, &role).code != CORE_OK ||
            core_font_point_size_for_tier(&role, tier, &points).code != CORE_OK) {
            if (owns_ttf && !p) TTF_Quit();
            return 0;
        }
        char bundled[2048];
        const char *root = getenv("BALL_BOUNCE_SIM_RESOURCE_ROOT");
        const char *paths[6] = {NULL, role.fallback_path, role.primary_path,
            "/System/Library/Fonts/SFNS.ttf", "/System/Library/Fonts/Supplemental/Arial.ttf",
            "/Library/Fonts/Arial.ttf"};
        if (root && snprintf(bundled, sizeof(bundled), "%s/fonts/Lato-Regular.ttf", root) < (int)sizeof(bundled))
            paths[0] = bundled;
        for (int i = 0; i < 6 && !font; ++i) {
            if (!paths[i] || !paths[i][0]) continue;
            font = TTF_OpenFont(paths[i], points);
            if (font) ball_ui_font_register(font, paths[i], points, points);
        }
        if (p) p->label_fonts[tier] = font;
    }
    if (!font && p) p->failed = 1;
    int ok = font && ball_ui_painter_text(r, font, 1, x, y, 4096, color, text);
    if (!p) {
        ball_ui_font_close(font);
        if (owns_ttf) TTF_Quit();
    }
    return ok;
}
int ball_ui_painter_border(SDL_Renderer *r, SDL_Rect b, SDL_Color c) {
    return ball_ui_painter_rect(r, (SDL_Rect){b.x, b.y, b.w, 1}, c, 0) &&
           ball_ui_painter_rect(r, (SDL_Rect){b.x, b.y + b.h - 1, b.w, 1}, c, 0) &&
           ball_ui_painter_rect(r, (SDL_Rect){b.x, b.y + 1, 1, b.h - 2}, c, 0) &&
           ball_ui_painter_rect(r, (SDL_Rect){b.x + b.w - 1, b.y + 1, 1, b.h - 2}, c, 0);
}
int ball_ui_painter_text(SDL_Renderer *r, TTF_Font *font, float scale, int x, int y, int width,
                         SDL_Color c, const char *value) {
    if (!value || !*value)
        return 1;
    SDL_Rect old, clip = {x, y, width, (int)ceilf(TTF_FontHeight(font) / scale)};
    int clipped = SDL_RenderIsClipEnabled(r);
    SDL_RenderGetClipRect(r, &old);
    if (clipped)
        SDL_IntersectRect(&old, &clip, &clip);
    ball_ui_painter_clip(r, &clip);
    BallUiPainter *p = find(r);
    int ok = 1;
    if (p && p->active) {
        size_t length = strlen(value) + 1, at = p->buffer.count;
        if (length > BALL_UI_TEXT_BYTES - p->used || at >= BALL_UI_COMMANDS) {
            p->failed = 1;
            ok = 0;
        } else {
            char *copy = p->text + p->used;
            memcpy(copy, value, length);
            p->used += length;
            KitRenderTextCommand cmd = {{x, y},
                                        copy,
                                        CORE_FONT_ROLE_UI_REGULAR,
                                        CORE_FONT_TEXT_SIZE_BASIC,
                                        CORE_THEME_COLOR_TEXT_PRIMARY,
                                        kit_render_identity_transform()};
            p->fonts[at] = font;
            p->colors[at] = c;
            ok = accepted(p, kit_render_push_text(&p->frame, &cmd));
        }
    } else {
        SDL_Surface *s = TTF_RenderUTF8_Blended(font, value, c);
        SDL_Texture *t = s ? SDL_CreateTextureFromSurface(r, s) : NULL;
        if (!t)
            ok = 0;
        else {
            SDL_Rect dst = {x, y, (int)lroundf(s->w / scale), (int)lroundf(s->h / scale)};
            ok = SDL_RenderCopy(r, t, NULL, &dst) == 0;
            SDL_DestroyTexture(t);
        }
        if (s)
            SDL_FreeSurface(s);
    }
    ball_ui_painter_clip(r, clipped ? &old : NULL);
    return ok;
}
void ball_ui_font_register(TTF_Font *f, const char *path, int logical, int loaded) {
#if BALL_BOUNCE_SIM_USE_VULKAN
    kit_render_external_text_register_font_source(f, path, logical, loaded, 1);
#else
    (void)f;
    (void)path;
    (void)logical;
    (void)loaded;
#endif
}
void ball_ui_font_close(TTF_Font *f) {
    if (!f)
        return;
#if BALL_BOUNCE_SIM_USE_VULKAN
    kit_render_external_text_unregister_font_source(f);
#endif
    TTF_CloseFont(f);
}
int ball_ui_painter_covers_frame(const BallUiPainter *p) {
    return p && p->active && p->opaque && !p->failed;
}
int ball_ui_painter_replay(BallUiPainter *p, void *handle) {
    if (!p || !p->active)
        return 1;
    p->active = 0;
    if (p->failed) {
        fprintf(stderr,"Ball UI frame refused: commands=%zu text_bytes=%zu\n",p->buffer.count,p->used);
        return 0;
    }
#if BALL_BOUNCE_SIM_USE_VULKAN
    VkRenderer *r = handle;
    vk_renderer_set_logical_size(r, p->frame.width_px, p->frame.height_px);
    vk_renderer_set_clip_rect(r, NULL);
    for (size_t i = 0; i <= p->buffer.count; i++) {
        if(!ball_depth_queue_replay(p->depth_queue,r,i)) return 0;
        if(i==p->buffer.count) break;
        const KitRenderCommand *cmd = &p->commands[i];
        if (kit_render_vk_prepare_command(r, cmd).code != CORE_OK)
            return 0;
        int ok = cmd->kind == KIT_RENDER_CMD_TEXT
                     ? kit_render_external_text_draw_utf8_at(
                           (SDL_Renderer *)r, p->fonts[i], cmd->data.text.text,
                           (int)cmd->data.text.origin.x, (int)cmd->data.text.origin.y, p->colors[i])
                     : kit_render_vk_draw_command(r, &p->frame, cmd).code == CORE_OK;
        vk_renderer_reset_draw_transform(r);
        if (!ok) {
            fprintf(stderr,"Ball UI replay failed: command=%zu kind=%d text=%s SDL=%s\n",i,cmd->kind,
                cmd->kind==KIT_RENDER_CMD_TEXT?cmd->data.text.text:"",SDL_GetError());
            return 0;
        }
    }
    vk_renderer_set_clip_rect(r, NULL);
    if (!p->reported) {
        p->reported = 1;
        const char *root = getenv("BALL_BOUNCE_SIM_LOG_ROOT");
        char path[4096];
        if (root && snprintf(path, sizeof(path), "%s/renderer.log", root) < (int)sizeof(path)) {
            FILE *log = fopen(path, "a");
            if (log) {
                fprintf(log,
                        "ui=shared-native-commands commands=%zu logical=%ux%u canvas_upload=%s "
                        "text=shared-native-cache\n",
                        p->buffer.count, p->frame.width_px, p->frame.height_px,
                        p->opaque ? "skipped" : "viewport-only");
                fclose(log);
            }
        }
    }
    return 1;
#else
    (void)handle;
    return 0;
#endif
}

int ball_ui_painter_native(SDL_Renderer *r){return find(r)!=NULL;}
void ball_ui_painter_ensure_canvas(SDL_Renderer *r){
    BallUiPainter *p=find(r);if(p&&!p->active)ball_ui_painter_begin_canvas(r);
}
void ball_ui_painter_frame_size(SDL_Renderer *r,int *w,int *h){
    BallUiPainter *p=find(r);*w=p&&p->active?(int)p->frame.width_px:0;*h=p&&p->active?(int)p->frame.height_px:0;
}
int ball_ui_painter_depth_batch(SDL_Renderer *r,const float (*vertices)[7],size_t count){
    BallUiPainter *p=find(r);if(!p||!p->active)return 0;
    if(!ball_depth_queue_record(p->depth_queue,r,p->frame.width_px,p->frame.height_px,p->buffer.count,vertices,count))p->failed=1;
    return !p->failed;
}
void ball_ui_painter_compose(SDL_Renderer *r,int w,int h){
    BallUiPainter *p=find(r);if(!p||!p->active)ball_ui_painter_begin(r,w,h);
}
