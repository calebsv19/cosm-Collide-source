#include "render/ball_depth_queue.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#if BALL_BOUNCE_SIM_USE_VULKAN
#include "vk_renderer.h"
#endif
#define BALL_DEPTH_BATCHES 64
#define BALL_DEPTH_MAX_VERTICES 1048576u
struct BallDepthQueue {
    float (*vertices)[7];
    size_t count, capacity, batch_count;
    struct {size_t command, first, count; SDL_Rect clip;} batches[BALL_DEPTH_BATCHES];
};
BallDepthQueue *ball_depth_queue_create(void) {return calloc(1,sizeof(BallDepthQueue));}
void ball_depth_queue_destroy(BallDepthQueue *q) {if(q){free(q->vertices);free(q);}}
void ball_depth_queue_reset(BallDepthQueue *q) {if(q)q->count=q->batch_count=0;}
int ball_depth_queue_record(BallDepthQueue *q,SDL_Renderer *canvas,int width,int height,
    size_t command,const float (*vertices)[7],size_t count) {
    if(!q||!vertices||count%3||q->batch_count==BALL_DEPTH_BATCHES||count>BALL_DEPTH_MAX_VERTICES-q->count)return 0;
    if(!count)return 1;
    if(q->count+count>q->capacity){
        size_t n=q->count+count;
        float (*v)[7]=realloc(q->vertices,n*sizeof(*v));
        if(!v)return 0;q->vertices=v;q->capacity=n;
    }
    int rw=0,rh=0;float sx=1,sy=1;SDL_Rect viewport,clip;
    SDL_GetRendererOutputSize(canvas,&rw,&rh);SDL_RenderGetScale(canvas,&sx,&sy);
    SDL_RenderGetViewport(canvas,&viewport);
    if(rw<1||rh<1||width<1||height<1)return 0;
    float fx=(float)width/rw,fy=(float)height/rh;
    SDL_Rect bounds={(int)floorf(viewport.x*fx),(int)floorf(viewport.y*fy),
        (int)ceilf(viewport.w*fx),(int)ceilf(viewport.h*fy)};
    if(SDL_RenderIsClipEnabled(canvas)){
        SDL_RenderGetClipRect(canvas,&clip);
        SDL_Rect mapped={(int)floorf((viewport.x+clip.x*sx)*fx),(int)floorf((viewport.y+clip.y*sy)*fy),
            (int)ceilf(clip.w*sx*fx),(int)ceilf(clip.h*sy*fy)};
        SDL_IntersectRect(&bounds,&mapped,&bounds);
    }
    for(size_t i=0;i<count;++i){
        memcpy(q->vertices[q->count+i],vertices[i],sizeof(*vertices));
        q->vertices[q->count+i][0]=(viewport.x+vertices[i][0]*sx)*fx;
        q->vertices[q->count+i][1]=(viewport.y+vertices[i][1]*sy)*fy;
    }
    q->batches[q->batch_count].command=command;
    q->batches[q->batch_count].first=q->count;
    q->batches[q->batch_count].count=count;
    q->batches[q->batch_count++].clip=bounds;
    q->count+=count;return 1;
}
int ball_depth_queue_replay(BallDepthQueue *q,void *renderer,size_t command){
#if BALL_BOUNCE_SIM_USE_VULKAN
    VkRenderer *r=renderer;
    for(size_t i=0;i<q->batch_count;++i){
        if(q->batches[i].command!=command)continue;
        SDL_Rect saved=r->draw_state.clip_rect;SDL_bool enabled=r->draw_state.clip_enabled;
        vk_renderer_set_clip_rect(r,&q->batches[i].clip);
        vk_renderer_clear_depth(r);
        VkResult result=vk_renderer_draw_depth_triangles(r,
            (const float (*)[7])(q->vertices+q->batches[i].first),(uint32_t)q->batches[i].count);
        vk_renderer_set_clip_rect(r,enabled?&saved:NULL);
        if(result!=VK_SUCCESS)return 0;
    }
    return 1;
#else
    (void)q;(void)renderer;(void)command;return 0;
#endif
}
