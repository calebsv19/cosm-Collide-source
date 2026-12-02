#ifndef BALL_UI_PAINTER_H
#define BALL_UI_PAINTER_H
#include "kit_render.h"
#include <SDL2/SDL.h>
#include <SDL2/SDL_ttf.h>
/* Backend owns registration and lifetime. Recording is single-threaded, scoped
 * to an explicit UI frame; unregistered renderers use the SDL fallback. */
typedef struct BallUiPainter BallUiPainter;
BallUiPainter *ball_ui_painter_create(SDL_Renderer *);
void ball_ui_painter_destroy(BallUiPainter *);
void ball_ui_painter_begin(SDL_Renderer *, int width, int height);
int ball_ui_painter_covers_frame(const BallUiPainter *);
int ball_ui_painter_replay(BallUiPainter *, void *vk_renderer);
void ball_ui_painter_clear(SDL_Renderer *, SDL_Color);
void ball_ui_painter_clip(SDL_Renderer *, const SDL_Rect *);
int ball_ui_painter_rect(SDL_Renderer *, SDL_Rect, SDL_Color, float radius);
/* Scene primitives reuse the same queue; SDL draw color remains caller-owned. */
int ball_ui_painter_line(SDL_Renderer *, int x0, int y0, int x1, int y1);
int ball_ui_painter_fill_current(SDL_Renderer *, const SDL_Rect *);
int ball_ui_painter_border_current(SDL_Renderer *, const SDL_Rect *);
void ball_ui_painter_clear_current(SDL_Renderer *);
void ball_ui_painter_begin_canvas(SDL_Renderer *);
int ball_ui_painter_circle(SDL_Renderer *, int x, int y, int radius);
int ball_ui_painter_label(SDL_Renderer *, int x, int y, CoreFontTextSizeTier,
                          SDL_Color, const char *);
int ball_ui_painter_border(SDL_Renderer *, SDL_Rect, SDL_Color);
int ball_ui_painter_text(SDL_Renderer *, TTF_Font *, float scale, int x, int y, int width,
                         SDL_Color, const char *);
void ball_ui_font_register(TTF_Font *, const char *, int logical_points, int loaded_points);
void ball_ui_font_close(TTF_Font *);
int ball_ui_painter_native(SDL_Renderer *r);
void ball_ui_painter_ensure_canvas(SDL_Renderer *r);
void ball_ui_painter_frame_size(SDL_Renderer *r,int *w,int *h);
int ball_ui_painter_depth_batch(SDL_Renderer *r,const float (*vertices)[7],size_t count);
void ball_ui_painter_compose(SDL_Renderer *r,int w,int h);
#endif
