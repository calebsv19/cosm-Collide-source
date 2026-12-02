// SPDX-License-Identifier: Apache-2.0

#include "physics/rigid2d/rigid_runtime_2d.h"

static const BallCollisionVec2 BALL_RIGID_RUNTIME_POLYGON_VERTICES[BALL_RIGID_RUNTIME_POLYGON_VERTEX_COUNT] = {
    {0.0, -0.5},
    {1.0, -0.25},
    {0.75, 0.55},
    {-0.55, 0.35},
    {-0.8, -0.25},
};

const BallCollisionVec2* ball_rigid_runtime_polygon_fixture_vertices(int* out_vertex_count) {
    if (out_vertex_count != NULL) {
        *out_vertex_count = BALL_RIGID_RUNTIME_POLYGON_VERTEX_COUNT;
    }
    return BALL_RIGID_RUNTIME_POLYGON_VERTICES;
}
