#ifndef BALL_DEPTH_QUEUE_H
#define BALL_DEPTH_QUEUE_H
#include <SDL2/SDL.h>
#include <stddef.h>
typedef struct BallDepthQueue BallDepthQueue;
BallDepthQueue *ball_depth_queue_create(void);
void ball_depth_queue_destroy(BallDepthQueue *q);
void ball_depth_queue_reset(BallDepthQueue *q);
int ball_depth_queue_record(BallDepthQueue *q, SDL_Renderer *canvas,
    int width, int height, size_t command, const float (*vertices)[7], size_t count);
int ball_depth_queue_replay(BallDepthQueue *q, void *renderer, size_t command);
#endif
