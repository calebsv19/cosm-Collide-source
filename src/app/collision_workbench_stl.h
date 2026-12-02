#ifndef BALL_COLLISION_WORKBENCH_STL_H
#define BALL_COLLISION_WORKBENCH_STL_H
#include <stdbool.h>
#include <stddef.h>
#include <sys/types.h>

enum { BALL_STL_PATH_CAP = 1024, BALL_STL_PROBE_POINTS = 33, BALL_STL_PREVIEW_TRIANGLES = 456 };
typedef double BallStlPoint[3];

typedef struct BallStlTriangle {
    BallStlPoint vertices[3];
    int cell;
} BallStlTriangle;

typedef struct BallStlResult {
    char status[24], source[24], collider[24], reason[160];
    int cell, triangle, segment;
    bool has_witness;
    BallStlTriangle witness;
    BallStlPoint center, surface;
    double distance_m, required_m;
} BallStlResult;

typedef struct BallStlInspection {
    bool open, sampled, fixed, checking, pending;
    int plane, layer;
    char bundle[BALL_STL_PATH_CAP], revision[65], name[48];
    char depth[32], radius[32], clearance[32];
    BallStlPoint bounds[2], path[BALL_STL_PROBE_POINTS];
    size_t count, triangle_count;
    BallStlTriangle triangles[BALL_STL_PREVIEW_TRIANGLES];
    BallStlResult result;
    pid_t child;
    double deadline;
    char temporary[BALL_STL_PATH_CAP], pending_bundle[BALL_STL_PATH_CAP], pending_revision[65];
} BallStlInspection;

bool ball_stl_inspection_open(BallStlInspection *, const char *, const char *, char *, size_t);
bool ball_stl_inspection_check(BallStlInspection *, char *, size_t);
bool ball_stl_inspection_poll(BallStlInspection *, char *, size_t, bool *);
void ball_stl_inspection_close(BallStlInspection *);
void ball_stl_inspection_clear_result(BallStlInspection *);
void ball_stl_inspection_next_plane(BallStlInspection *);
bool ball_stl_inspection_number(const char *, double *);
#endif
