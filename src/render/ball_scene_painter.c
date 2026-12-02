#if BALL_BOUNCE_SIM_USE_VULKAN
#include "render/ball_scene_painter.h"
#include "render/ball_ui_painter.h"
#include <math.h>
/* Translate SDL's drawable viewport coordinates into the current native frame.
 * Scene helpers preserve the clip and do not change the camera or view summary. */
static void map(SDL_Renderer *r,float *sx,float *sy,SDL_Rect *v){
    int w,h,fw,fh;SDL_GetRendererOutputSize(r,&w,&h);
    ball_ui_painter_frame_size(r,&fw,&fh);
    if(fw<1||fh<1){fw=w;fh=h;}
    SDL_RenderGetScale(r,sx,sy);SDL_RenderGetViewport(r,v);
    *sx*= (float)fw/w;*sy*= (float)fh/h;
    v->x=(int)lroundf((float)v->x*fw/w);v->y=(int)lroundf((float)v->y*fh/h);
    v->w=(int)lroundf((float)v->w*fw/w);v->h=(int)lroundf((float)v->h*fh/h);
}
static SDL_Rect scope(SDL_Renderer *r,SDL_Rect *old,int *enabled,float *sx,float *sy){
    SDL_Rect v;map(r,sx,sy,&v);*enabled=SDL_RenderIsClipEnabled(r);SDL_RenderGetClipRect(r,old);
    SDL_Rect clip=v;
    if(*enabled){SDL_Rect m={(int)lroundf(v.x+old->x**sx),(int)lroundf(v.y+old->y**sy),
        (int)lroundf(old->w**sx),(int)lroundf(old->h**sy)};SDL_IntersectRect(&v,&m,&clip);}
    ball_ui_painter_clip(r,&clip);return v;
}
int ball_scene_clear(SDL_Renderer *r){
    if(!ball_ui_painter_native(r))return SDL_RenderClear(r);
    ball_ui_painter_ensure_canvas(r);ball_ui_painter_clear_current(r);return 0;
}
int ball_scene_line(SDL_Renderer *r,int x0,int y0,int x1,int y1){
    if(!ball_ui_painter_native(r))return SDL_RenderDrawLine(r,x0,y0,x1,y1);
    SDL_Rect old;int enabled;float sx,sy;SDL_Rect v=scope(r,&old,&enabled,&sx,&sy);
    int ok=ball_ui_painter_line(r,(int)lroundf(v.x+x0*sx),(int)lroundf(v.y+y0*sy),
        (int)lroundf(v.x+x1*sx),(int)lroundf(v.y+y1*sy));
    SDL_RenderSetClipRect(r,enabled?&old:NULL);return ok?0:-1;
}
static int rect(SDL_Renderer *r,const SDL_Rect *b,int border){
    if(!ball_ui_painter_native(r))return border?SDL_RenderDrawRect(r,b):SDL_RenderFillRect(r,b);
    SDL_Rect old;int enabled;float sx,sy;SDL_Rect v=scope(r,&old,&enabled,&sx,&sy);
    SDL_Rect dst=b?(SDL_Rect){(int)lroundf(v.x+b->x*sx),(int)lroundf(v.y+b->y*sy),
        (int)lroundf(b->w*sx),(int)lroundf(b->h*sy)}:v;
    int ok=border?ball_ui_painter_border_current(r,&dst):ball_ui_painter_fill_current(r,&dst);
    SDL_RenderSetClipRect(r,enabled?&old:NULL);return ok?0:-1;
}
int ball_scene_fill(SDL_Renderer *r,const SDL_Rect *b){return rect(r,b,0);}
int ball_scene_border(SDL_Renderer *r,const SDL_Rect *b){return rect(r,b,1);}
int ball_scene_point(SDL_Renderer *r,int x,int y){SDL_Rect b={x,y,1,1};return ball_scene_fill(r,&b);}

#endif
