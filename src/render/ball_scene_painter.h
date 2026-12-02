#ifndef BALL_SCENE_PAINTER_H
#define BALL_SCENE_PAINTER_H
#include <SDL2/SDL.h>
#if BALL_BOUNCE_SIM_USE_VULKAN
int ball_scene_clear(SDL_Renderer *r);
int ball_scene_line(SDL_Renderer *r,int x0,int y0,int x1,int y1);
int ball_scene_fill(SDL_Renderer *r,const SDL_Rect *rect);
int ball_scene_border(SDL_Renderer *r,const SDL_Rect *rect);
int ball_scene_point(SDL_Renderer *r,int x,int y);
#else
#define ball_scene_clear SDL_RenderClear
#define ball_scene_line SDL_RenderDrawLine
#define ball_scene_fill SDL_RenderFillRect
#define ball_scene_border SDL_RenderDrawRect
#define ball_scene_point SDL_RenderDrawPoint
#endif
#endif
