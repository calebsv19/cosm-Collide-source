#include "render/ball_bounce_sim_render3d_depth_surface.h"
#include "render/ball_ui_painter.h"

#if !BALL_BOUNCE_SIM_USE_VULKAN
#define ball_ui_painter_native(r) 0
#define ball_ui_painter_depth_batch(r,v,n) 0
#endif

#include <float.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

static bool dimensions_valid(int width, int height) {
    return width > 0 && height > 0 &&
        (size_t)width <= SIZE_MAX / (size_t)height;
}

static bool allocate_buffers(BallRender3DDepthSurface* surface,
                            int width, int height) {
    if (!surface || !dimensions_valid(width, height))
        return false;
    const size_t pixels = (size_t)width * (size_t)height;
    if (pixels > SIZE_MAX / 4u || pixels > SIZE_MAX / sizeof(double))
        return false;
    unsigned char* rgba = calloc(pixels, 4u);
    double* depth = malloc(pixels * sizeof(*depth));
    if (!rgba || !depth) {
        free(rgba);
        free(depth);
        return false;
    }
    free(surface->rgba);
    free(surface->depth);
    surface->rgba = rgba;
    surface->depth = depth;
    surface->width = width;
    surface->height = height;
    return true;
}

static bool recreate_texture(BallRender3DDepthSurface* surface,
                             SDL_Renderer* renderer) {
    if (!surface || !renderer || surface->width <= 0 || surface->height <= 0)
        return false;
    if (surface->texture)
        SDL_DestroyTexture(surface->texture);
    surface->texture = SDL_CreateTexture(renderer, SDL_PIXELFORMAT_RGBA32,
        SDL_TEXTUREACCESS_STREAMING, surface->width, surface->height);
    if (!surface->texture)
        return false;
    return SDL_SetTextureBlendMode(surface->texture, SDL_BLENDMODE_BLEND) == 0;
}

bool ball_render3d_depth_surface_init(
    BallRender3DDepthSurface* surface, SDL_Renderer* renderer,
    int width, int height) {
    if (!surface)
        return false;
    *surface = (BallRender3DDepthSurface){.renderer=renderer};
    if(ball_ui_painter_native(renderer)) {
        if(!dimensions_valid(width,height))return false;
        surface->width=width;surface->height=height;return true;
    }
    if (!allocate_buffers(surface, width, height) ||
        !recreate_texture(surface, renderer)) {
        ball_render3d_depth_surface_free(surface);
        return false;
    }
    ball_render3d_depth_surface_reset(surface);
    return true;
}

bool ball_render3d_depth_surface_resize(
    BallRender3DDepthSurface* surface, SDL_Renderer* renderer,
    int width, int height) {
    if (!surface || !renderer)
        return false;
    if(ball_ui_painter_native(renderer)) {
        if(!dimensions_valid(width,height))return false;
        surface->width=width;surface->height=height;return true;
    }
    if (surface->width == width && surface->height == height &&
        surface->rgba && surface->depth && surface->texture)
        return true;
    if (!allocate_buffers(surface, width, height) ||
        !recreate_texture(surface, renderer))
        return false;
    ball_render3d_depth_surface_reset(surface);
    return true;
}

void ball_render3d_depth_surface_reset(BallRender3DDepthSurface* surface) {
    if(!surface)return;
    surface->vertex_count=0;
    surface->covered_pixel_count=surface->depth_rejected_fragment_count=0;
    if (!surface->rgba || !surface->depth) return;
    const size_t pixels = (size_t)surface->width * (size_t)surface->height;
    memset(surface->rgba, 0, pixels * 4u);
    for (size_t i = 0; i < pixels; ++i)
        surface->depth[i] = DBL_MAX;
    surface->covered_pixel_count = 0u;
    surface->depth_rejected_fragment_count = 0u;
}

static BallCollisionVec3 camera_to_scene(
    const BallRender3DViewSummary* view) {
    const BallCollisionVec3 screen_x = {
        view->axis_x_screen_x, view->axis_y_screen_x, view->axis_z_screen_x};
    const BallCollisionVec3 screen_y = {
        view->axis_x_screen_y, view->axis_y_screen_y, view->axis_z_screen_y};
    return ball_collision_geometry_vec3_cross(screen_x, screen_y);
}

static double edge(double ax, double ay, double bx, double by,
                   double px, double py) {
    return (px - ax) * (by - ay) - (py - ay) * (bx - ax);
}

bool ball_render3d_depth_surface_raster_triangle(
    BallRender3DDepthSurface* surface,
    const BallRender3DViewSummary* view,
    const BallCollisionVec3 vertices[3], SDL_Color color) {
    if (!surface || !view || !vertices)
        return false;
    BallRender3DProjectedPoint projected[3];
    double depth[3];
    const BallCollisionVec3 camera_ray = camera_to_scene(view);
    for (int i = 0; i < 3; ++i) {
        projected[i] = ball_render3d_project_point(view, vertices[i]);
        depth[i] = ball_collision_geometry_vec3_dot(vertices[i], camera_ray);
        if (!isfinite(depth[i]))
            return false;
    }
    if(ball_ui_painter_native(surface->renderer)) {
        if(surface->vertex_count > 1048576u-3u)return false;
        if(surface->vertex_count+3>surface->vertex_capacity){
            size_t n=surface->vertex_capacity?surface->vertex_capacity*2:192;
            if(n>1048576u)n=1048576u;
            BallRender3DProjectedVertex *v=realloc(surface->vertices,n*sizeof(*v));
            if(!v)return false;surface->vertices=v;surface->vertex_capacity=n;
        }
        for(int i=0;i<3;++i)surface->vertices[surface->vertex_count++]=
            (BallRender3DProjectedVertex){projected[i].x_px,projected[i].y_px,depth[i],color};
        return true;
    }
    if(!surface->rgba||!surface->depth)return false;
    const double area = edge(projected[0].x_px, projected[0].y_px,
        projected[1].x_px, projected[1].y_px,
        projected[2].x_px, projected[2].y_px);
    if (fabs(area) <= 1.0e-9)
        return true;
    int min_x = projected[0].x_px;
    int max_x = projected[0].x_px;
    int min_y = projected[0].y_px;
    int max_y = projected[0].y_px;
    for (int i = 1; i < 3; ++i) {
        min_x = projected[i].x_px < min_x ? projected[i].x_px : min_x;
        max_x = projected[i].x_px > max_x ? projected[i].x_px : max_x;
        min_y = projected[i].y_px < min_y ? projected[i].y_px : min_y;
        max_y = projected[i].y_px > max_y ? projected[i].y_px : max_y;
    }
    min_x = min_x < 0 ? 0 : min_x;
    min_y = min_y < 0 ? 0 : min_y;
    max_x = max_x >= surface->width ? surface->width - 1 : max_x;
    max_y = max_y >= surface->height ? surface->height - 1 : max_y;
    for (int y = min_y; y <= max_y; ++y) {
        for (int x = min_x; x <= max_x; ++x) {
            const double px = (double)x + 0.5;
            const double py = (double)y + 0.5;
            const double w0 = edge(projected[1].x_px, projected[1].y_px,
                projected[2].x_px, projected[2].y_px, px, py) / area;
            const double w1 = edge(projected[2].x_px, projected[2].y_px,
                projected[0].x_px, projected[0].y_px, px, py) / area;
            const double w2 = 1.0 - w0 - w1;
            if (w0 < -1.0e-9 || w1 < -1.0e-9 || w2 < -1.0e-9)
                continue;
            const size_t pixel = (size_t)y * (size_t)surface->width + (size_t)x;
            const double fragment_depth = w0 * depth[0] + w1 * depth[1] +
                w2 * depth[2];
            if (fragment_depth >= surface->depth[pixel]) {
                ++surface->depth_rejected_fragment_count;
                continue;
            }
            if (surface->rgba[pixel * 4u + 3u] == 0u)
                ++surface->covered_pixel_count;
            surface->depth[pixel] = fragment_depth;
            surface->rgba[pixel * 4u + 0u] = color.r;
            surface->rgba[pixel * 4u + 1u] = color.g;
            surface->rgba[pixel * 4u + 2u] = color.b;
            surface->rgba[pixel * 4u + 3u] = color.a;
        }
    }
    return true;
}

bool ball_render3d_depth_surface_present(
    BallRender3DDepthSurface* surface, SDL_Renderer* renderer) {
    if(surface && renderer && ball_ui_painter_native(renderer)) {
        if(!surface->vertex_count)return true;
        double low=DBL_MAX,high=-DBL_MAX;
        for(size_t i=0;i<surface->vertex_count;++i){
            double d=surface->vertices[i].camera_depth;
            if(d<low)low=d;if(d>high)high=d;
        }
        /* One monotone normalization for all bodies, retaining the nearest
         * camera-ray sign and double precision until the final GPU packing. */
        float (*v)[7]=malloc(surface->vertex_count*sizeof(*v));
        if(!v)return false;
        for(size_t i=0;i<surface->vertex_count;++i){
            const BallRender3DProjectedVertex *p=&surface->vertices[i];
            v[i][0]=p->x;v[i][1]=p->y;
            v[i][2]=high>low?(float)(0.05+0.90*((p->camera_depth-low)/(high-low))):0.5f;
            v[i][3]=p->color.r/255.f;v[i][4]=p->color.g/255.f;
            v[i][5]=p->color.b/255.f;v[i][6]=p->color.a/255.f;
        }
        bool ok=ball_ui_painter_depth_batch(renderer,(const float (*)[7])v,surface->vertex_count);
        free(v);return ok;
    }
    if (!surface || !renderer || !surface->texture || !surface->rgba ||
        SDL_UpdateTexture(surface->texture, NULL, surface->rgba,
            surface->width * 4) != 0)
        return false;
    return SDL_RenderCopy(renderer, surface->texture, NULL, NULL) == 0;
}

void ball_render3d_depth_surface_free(BallRender3DDepthSurface* surface) {
    if (!surface)
        return;
    if (surface->texture)
        SDL_DestroyTexture(surface->texture);
    free(surface->rgba);
    free(surface->depth);
    free(surface->vertices);
    *surface = (BallRender3DDepthSurface){0};
}
