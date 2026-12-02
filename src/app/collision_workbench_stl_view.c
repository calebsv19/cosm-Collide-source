#include "app/collision_workbench_ui.h"
#include "render/ball_ui_painter.h"
#include <math.h>
#include <stdio.h>

const SDL_Color ball_stl_source_color = {106, 205, 242, 255};
const SDL_Color ball_stl_collider_color = {242, 178, 88, 255};
const SDL_Color ball_stl_witness_color = {255, 109, 118, 255};
static const SDL_Color path_color = {142, 239, 184, 255};

typedef struct StlProjection {
    int horizontal, vertical, normal;
    double x, y, center_x, center_y, pixels_per_m;
} StlProjection;

static StlProjection projection(const BallStlInspection *s, SDL_Rect area) {
    const int axes[][3] = {{0,1,2},{0,2,1},{1,2,0}};
    const int *a = axes[s->plane];
    double radius = 0, clearance = 0;
    ball_stl_inspection_number(s->radius,&radius);
    ball_stl_inspection_number(s->clearance,&clearance);
    const double span_x = s->bounds[1][a[0]]-s->bounds[0][a[0]];
    const double span_y = s->bounds[1][a[1]]-s->bounds[0][a[1]];
    const double padding = fmax(fmax(span_x,span_y)*.24, fmax(0,radius+clearance)*1.6);
    return (StlProjection){a[0], a[1], a[2], area.x+area.w*.5, area.y+area.h*.5,
        (s->bounds[0][a[0]]+s->bounds[1][a[0]])*.5,
        (s->bounds[0][a[1]]+s->bounds[1][a[1]])*.5,
        fmin(area.w/fmax(1e-12,span_x+2*padding),area.h/fmax(1e-12,span_y+2*padding))};
}

static SDL_Point project(StlProjection p, const double *point) {
    const double x = p.x+(point[p.horizontal]-p.center_x)*p.pixels_per_m;
    const double y = p.y-(point[p.vertical]-p.center_y)*p.pixels_per_m;
    return (SDL_Point){(int)lround(fmax(-1000000,fmin(1000000,x))),
                       (int)lround(fmax(-1000000,fmin(1000000,y)))};
}

bool ball_stl_view_pick(BallWorkbench *w, const SDL_Rect *area, int x, int y) {
    BallStlInspection *s = &w->stl;
    SDL_Point click = {x,y};
    if (!s->open || s->pending || !SDL_PointInRect(&click,area))
        return false;
    if (s->count>=BALL_STL_PROBE_POINTS) {
        ball_workbench_message(w,true,"Probe path is limited to 33 points");
        return true;
    }
    double depth;
    if (!ball_stl_inspection_number(s->depth,&depth)) {
        ball_workbench_message(w,true,"Enter a finite slice coordinate in meters");
        return true;
    }
    const StlProjection p = projection(s,*area);
    double *point = s->path[s->count];
    point[p.horizontal] = p.center_x+(x-p.x)/p.pixels_per_m;
    point[p.vertical] = p.center_y-(y-p.y)/p.pixels_per_m;
    point[p.normal] = depth;
    for (int i=0; i<3; i++) {
        if (fabs(point[i])>1e6) {
            ball_workbench_message(w,true,"Picked point is outside the source coordinate limit");
            return true;
        }
    }
    s->count++;
    ball_stl_inspection_clear_result(s);
    ball_workbench_message(w,false,s->count==1?"Pick another point to make a path":"Path updated. Choose Check path to evaluate it.");
    return true;
}

static void ink(SDL_Renderer *r, SDL_Color color) {
    SDL_SetRenderDrawColor(r,color.r,color.g,color.b,color.a);
}

static void line(SDL_Renderer *r, SDL_Point a, SDL_Point b) {
    if (a.x!=b.x || a.y!=b.y)
        ball_ui_painter_line(r,a.x,a.y,b.x,b.y);
}

static void outline(SDL_Renderer *r, StlProjection p, const BallStlTriangle *triangle) {
    SDL_Point a = project(p,triangle->vertices[0]);
    SDL_Point b = project(p,triangle->vertices[1]);
    SDL_Point c = project(p,triangle->vertices[2]);
    line(r,a,b);
    line(r,b,c);
    line(r,c,a);
}

void ball_stl_view_draw(SDL_Renderer *r, SDL_Rect area, const BallStlInspection *s) {
    ball_ui_painter_rect(r,area,(SDL_Color){12,22,33,255},0);
    ball_ui_painter_clip(r,&area);
    const StlProjection p = projection(s,area);
    if (s->layer != 2 || s->fixed) {
        ink(r,s->fixed&&s->layer==2?ball_stl_collider_color:ball_stl_source_color);
        for (size_t i=0; i<s->triangle_count && s->triangles[i].cell<0; i++)
            outline(r,p,&s->triangles[i]);
    }
    if (s->layer != 1 && !s->fixed) {
        ink(r,ball_stl_collider_color);
        for (size_t i=0; i<s->triangle_count; i++)
            if (s->triangles[i].cell>=0)
                outline(r,p,&s->triangles[i]);
    }
    ink(r,path_color);
    for (size_t i=0; i<s->count; i++) {
        SDL_Point at = project(p,s->path[i]);
        if (i)
            line(r,project(p,s->path[i-1]),at);
        ball_ui_painter_circle(r,at.x,at.y,4);
    }
    if (s->result.has_witness) {
        ink(r,ball_stl_witness_color);
        if (s->result.cell>=0)
            for (size_t i=0; i<s->triangle_count; i++)
                if (s->triangles[i].cell==s->result.cell)
                    outline(r,p,&s->triangles[i]);
        outline(r,p,&s->result.witness);
        const SDL_Point center = project(p,s->result.center);
        const SDL_Point surface = project(p,s->result.surface);
        line(r,center,surface);
        ball_ui_painter_circle(r,surface.x,surface.y,7);
        ball_ui_painter_circle(r,center.x,center.y,4);
    }
    ball_ui_painter_clip(r,NULL);
    ball_ui_painter_border(r,area,(SDL_Color){62,82,104,255});
}
