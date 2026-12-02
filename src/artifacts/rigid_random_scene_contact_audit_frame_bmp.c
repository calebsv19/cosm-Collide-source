// SPDX-License-Identifier: Apache-2.0

#include "artifacts/rigid_random_scene_contact_audit_frame_bmp.h"

#include <SDL2/SDL.h>

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "physics/collision2d/collision_geometry_2d.h"

enum {
    BALL_CONTACT_AUDIT_FRAME_WIDTH = 960,
    BALL_CONTACT_AUDIT_FRAME_HEIGHT = 540,
    BALL_CONTACT_AUDIT_MARGIN_PX = 42
};

typedef struct BallContactAuditViewport2D {
    SDL_Rect room;
    double pixels_per_meter;
} BallContactAuditViewport2D;

static Uint32 audit_color(SDL_PixelFormat* format, Uint8 r, Uint8 g, Uint8 b) {
    return SDL_MapRGB(format, r, g, b);
}

static void put_pixel(SDL_Surface* surface, int x, int y, Uint32 color) {
    if (surface == NULL || x < 0 || y < 0 || x >= surface->w || y >= surface->h) {
        return;
    }
    Uint32* row = (Uint32*)((Uint8*)surface->pixels + y * surface->pitch);
    row[x] = color;
}

static void draw_line(SDL_Surface* surface, int x0, int y0, int x1, int y1, Uint32 color) {
    int dx = x1 > x0 ? x1 - x0 : x0 - x1;
    int sx = x0 < x1 ? 1 : -1;
    int dy = y1 > y0 ? y0 - y1 : y1 - y0;
    int sy = y0 < y1 ? 1 : -1;
    int err = dx + dy;

    for (;;) {
        put_pixel(surface, x0, y0, color);
        if (x0 == x1 && y0 == y1) {
            break;
        }
        const int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

static void draw_rect_outline(SDL_Surface* surface, SDL_Rect rect, Uint32 color) {
    draw_line(surface, rect.x, rect.y, rect.x + rect.w - 1, rect.y, color);
    draw_line(surface, rect.x + rect.w - 1, rect.y, rect.x + rect.w - 1, rect.y + rect.h - 1, color);
    draw_line(surface, rect.x + rect.w - 1, rect.y + rect.h - 1, rect.x, rect.y + rect.h - 1, color);
    draw_line(surface, rect.x, rect.y + rect.h - 1, rect.x, rect.y, color);
}

static void world_to_screen(
    const BallContactAuditViewport2D* viewport,
    BallCollisionVec2 point_m,
    int* out_x,
    int* out_y) {
    *out_x = viewport->room.x + (int)(point_m.x * viewport->pixels_per_meter + 0.5);
    *out_y = viewport->room.y + viewport->room.h - (int)(point_m.y * viewport->pixels_per_meter + 0.5);
}

static void draw_cross(
    SDL_Surface* surface,
    const BallContactAuditViewport2D* viewport,
    BallCollisionVec2 point_m,
    int radius_px,
    Uint32 color) {
    int x;
    int y;
    world_to_screen(viewport, point_m, &x, &y);
    draw_line(surface, x - radius_px, y, x + radius_px, y, color);
    draw_line(surface, x, y - radius_px, x, y + radius_px, color);
}

static Uint32 contact_source_color(SDL_PixelFormat* format, const char* source_detail) {
    if (source_detail != NULL && strcmp(source_detail, "exact_compound") == 0) {
        return audit_color(format, 226, 132, 255);
    }
    if (source_detail != NULL && strcmp(source_detail, "exact_polygon") == 0) {
        return audit_color(format, 111, 231, 171);
    }
    if (source_detail != NULL && strcmp(source_detail, "proxy_aabb") == 0) {
        return audit_color(format, 255, 190, 84);
    }
    return audit_color(format, 255, 95, 95);
}

static void draw_body(
    SDL_Surface* surface,
    const BallContactAuditViewport2D* viewport,
    const BallRigidBody2D* body,
    Uint32 color) {
    if (body->shape.kind == BALL_COLLISION_SHAPE_BOX) {
        const double hw = body->shape.data.box.half_width_m;
        const double hh = body->shape.data.box.half_height_m;
        const double c = cos(body->angle_rad);
        const double s = sin(body->angle_rad);
        const BallCollisionVec2 corners[4] = {
            {-hw, -hh},
            {hw, -hh},
            {hw, hh},
            {-hw, hh},
        };
        int x[4];
        int y[4];
        for (int i = 0; i < 4; ++i) {
            const BallCollisionVec2 world = {
                body->position_m.x + corners[i].x * c - corners[i].y * s,
                body->position_m.y + corners[i].x * s + corners[i].y * c,
            };
            world_to_screen(viewport, world, &x[i], &y[i]);
        }
        for (int i = 0; i < 4; ++i) {
            const int next = (i + 1) % 4;
            draw_line(surface, x[i], y[i], x[next], y[next], color);
        }
        draw_cross(surface, viewport, body->position_m, 4, color);
    } else if (body->shape.kind == BALL_COLLISION_SHAPE_CONVEX_POLYGON) {
        int x[BALL_COLLISION_MAX_POLYGON_VERTICES];
        int y[BALL_COLLISION_MAX_POLYGON_VERTICES];
        const int count = body->shape.data.polygon.vertex_count;
        if (count <= 0 || count > BALL_COLLISION_MAX_POLYGON_VERTICES) {
            return;
        }
        for (int i = 0; i < count; ++i) {
            const BallCollisionVec2 world = ball_collision_geometry_transform_point(
                body->shape.data.polygon.vertices[i],
                body->position_m,
                body->angle_rad);
            world_to_screen(viewport, world, &x[i], &y[i]);
        }
        for (int i = 0; i < count; ++i) {
            const int next = (i + 1) % count;
            draw_line(surface, x[i], y[i], x[next], y[next], color);
        }
        draw_cross(surface, viewport, body->position_m, 4, color);
    }
}

static const BallRigidBody2D* find_body(
    const BallRigidRandomSceneContactAuditFrame2D* frame,
    int body_count,
    int body_id) {
    for (int i = 0; i < body_count; ++i) {
        if (frame->bodies[i].id == body_id) {
            return &frame->bodies[i];
        }
    }
    return NULL;
}

int write_rigid_random_scene_contact_audit_frame_bmp(
    const BallRigidRandomSceneContactAudit2D* audit,
    const BallRigidRandomSceneContactAuditFrame2D* frame,
    const char* output_path) {
    SDL_Surface* surface = SDL_CreateRGBSurfaceWithFormat(
        0,
        BALL_CONTACT_AUDIT_FRAME_WIDTH,
        BALL_CONTACT_AUDIT_FRAME_HEIGHT,
        32,
        SDL_PIXELFORMAT_ARGB8888);
    if (surface == NULL) {
        fprintf(stderr, "SDL_CreateRGBSurfaceWithFormat failed: %s\n", SDL_GetError());
        return -1;
    }

    SDL_Rect available = {
        BALL_CONTACT_AUDIT_MARGIN_PX,
        BALL_CONTACT_AUDIT_MARGIN_PX,
        BALL_CONTACT_AUDIT_FRAME_WIDTH - BALL_CONTACT_AUDIT_MARGIN_PX * 2,
        BALL_CONTACT_AUDIT_FRAME_HEIGHT - BALL_CONTACT_AUDIT_MARGIN_PX * 2,
    };
    const double ppm_x = (double)available.w / audit->scene.config.room_width_m;
    const double ppm_y = (double)available.h / audit->scene.config.room_height_m;
    const double ppm = ppm_x < ppm_y ? ppm_x : ppm_y;
    const int room_w = (int)(audit->scene.config.room_width_m * ppm + 0.5);
    const int room_h = (int)(audit->scene.config.room_height_m * ppm + 0.5);
    const BallContactAuditViewport2D viewport = {
        .room = {
            available.x + (available.w - room_w) / 2,
            available.y + (available.h - room_h) / 2,
            room_w,
            room_h,
        },
        .pixels_per_meter = ppm,
    };

    SDL_FillRect(surface, NULL, audit_color(surface->format, 10, 14, 18));
    SDL_FillRect(surface, &viewport.room, audit_color(surface->format, 24, 31, 34));

    if (SDL_MUSTLOCK(surface) && SDL_LockSurface(surface) != 0) {
        fprintf(stderr, "SDL_LockSurface failed: %s\n", SDL_GetError());
        SDL_FreeSurface(surface);
        return -1;
    }

    const Uint32 border = audit_color(surface->format, 72, 84, 90);
    const Uint32 body_color = audit_color(surface->format, 110, 205, 235);
    const Uint32 event_color = audit_color(surface->format, 255, 95, 95);
    const Uint32 risk_color = audit_color(surface->format, 246, 203, 91);
    const Uint32 progress_color = audit_color(surface->format, 122, 219, 169);
    const Uint32 inactive = audit_color(surface->format, 43, 53, 58);

    draw_rect_outline(surface, viewport.room, border);
    for (int i = 0; i < audit->body_count; ++i) {
        draw_body(surface, &viewport, &frame->bodies[i], body_color);
    }

    const BallRigidBody2D* risk_a = find_body(frame, audit->body_count, frame->risk_body_a_id);
    const BallRigidBody2D* risk_b = find_body(frame, audit->body_count, frame->risk_body_b_id);
    if (risk_a != NULL && risk_b != NULL) {
        int ax;
        int ay;
        int bx;
        int by;
        world_to_screen(&viewport, risk_a->position_m, &ax, &ay);
        world_to_screen(&viewport, risk_b->position_m, &bx, &by);
        draw_line(surface, ax, ay, bx, by, frame->event_frame ? event_color : risk_color);
        draw_cross(
            surface,
            &viewport,
            (BallCollisionVec2){
                (risk_a->position_m.x + risk_b->position_m.x) * 0.5,
                (risk_a->position_m.y + risk_b->position_m.y) * 0.5,
            },
            frame->event_frame ? 9 : 6,
            frame->event_frame ? event_color : risk_color);
    }

    for (int contact_index = 0; contact_index < frame->contact_debug.contact_count; ++contact_index) {
        const BallRigidContactWorldDebugContact2D* contact = &frame->contact_debug.contacts[contact_index];
        const Uint32 contact_color = contact_source_color(surface->format, contact->source_detail);
        for (int point = 0; point < contact->contact_point_count; ++point) {
            const BallCollisionVec2 p = contact->contact_points_m[point];
            const BallCollisionVec2 n = contact->normal_from_a_to_b;
            int x0;
            int y0;
            int x1;
            int y1;
            draw_cross(surface, &viewport, p, frame->event_frame ? 8 : 5, contact_color);
            world_to_screen(&viewport, p, &x0, &y0);
            world_to_screen(
                &viewport,
                (BallCollisionVec2){p.x + n.x * 0.28, p.y + n.y * 0.28},
                &x1,
                &y1);
            draw_line(surface, x0, y0, x1, y1, contact_color);
        }
    }

    const int strip_x = BALL_CONTACT_AUDIT_MARGIN_PX;
    const int strip_y = BALL_CONTACT_AUDIT_FRAME_HEIGHT - 26;
    const int strip_w = BALL_CONTACT_AUDIT_FRAME_WIDTH - BALL_CONTACT_AUDIT_MARGIN_PX * 2;
    const int strip_h = 8;
    SDL_Rect strip = {strip_x, strip_y, strip_w, strip_h};
    SDL_FillRect(surface, &strip, inactive);
    if (audit->frame_count > 1) {
        const int filled = (strip_w * (frame->relative_index - audit->first_relative_frame)) /
            (audit->last_relative_frame - audit->first_relative_frame);
        SDL_Rect progress = {strip_x, strip_y, filled, strip_h};
        SDL_FillRect(surface, &progress, progress_color);
    }

    if (SDL_MUSTLOCK(surface)) {
        SDL_UnlockSurface(surface);
    }
    const int save_result = SDL_SaveBMP(surface, output_path);
    SDL_FreeSurface(surface);
    if (save_result != 0) {
        fprintf(stderr, "SDL_SaveBMP failed path=%s error=%s\n", output_path, SDL_GetError());
        return -1;
    }
    return 0;
}
