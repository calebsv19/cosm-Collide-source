#ifndef BALL_BOUNCE_SIM_RENDER3D_DEPTH_SURFACE_H
#define BALL_BOUNCE_SIM_RENDER3D_DEPTH_SURFACE_H

#include "render/ball_bounce_sim_render3d.h"

#include <SDL2/SDL.h>
#include <stdbool.h>
#include <stddef.h>

/* App-local producer for the renderer-neutral depth consumers in kit_viewport3d.
 * Native presentation batches shaded faces directly into the shared Vulkan
 * depth pipeline; the explicit SDL lane remains a deterministic raster oracle.
 * It deliberately accepts both triangle windings: nearest camera-space depth,
 * not an asset-winding convention, decides visibility for a compound surface. */
typedef struct BallRender3DProjectedVertex {
    int x, y;
    double camera_depth;
    SDL_Color color;
} BallRender3DProjectedVertex;
typedef struct BallRender3DDepthSurface {
    SDL_Renderer *renderer;
    BallRender3DProjectedVertex *vertices;
    size_t vertex_count, vertex_capacity;
    unsigned char* rgba;
    double* depth;
    SDL_Texture* texture;
    int width;
    int height;
    size_t covered_pixel_count;
    size_t depth_rejected_fragment_count;
} BallRender3DDepthSurface;

bool ball_render3d_depth_surface_init(
    BallRender3DDepthSurface* surface, SDL_Renderer* renderer,
    int width, int height);
bool ball_render3d_depth_surface_resize(
    BallRender3DDepthSurface* surface, SDL_Renderer* renderer,
    int width, int height);
void ball_render3d_depth_surface_reset(BallRender3DDepthSurface* surface);
bool ball_render3d_depth_surface_raster_triangle(
    BallRender3DDepthSurface* surface,
    const BallRender3DViewSummary* view,
    const BallCollisionVec3 vertices[3], SDL_Color color);
bool ball_render3d_depth_surface_present(
    BallRender3DDepthSurface* surface, SDL_Renderer* renderer);
void ball_render3d_depth_surface_free(BallRender3DDepthSurface* surface);

#endif
