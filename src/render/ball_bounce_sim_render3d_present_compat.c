#include "render/ball_bounce_sim_render3d.h"

#define SUBMIT_2(name, type) \
    void ball_bounce_sim_render3d_submit_##name( \
        SDL_Renderer *renderer, const type *value) { \
        ball_bounce_sim_render3d_draw_##name(renderer, value); \
        SDL_RenderPresent(renderer); \
    }

#define SUBMIT_3(name, type) \
    void ball_bounce_sim_render3d_submit_##name( \
        SDL_Renderer *renderer, const BallRender3DViewSummary *view, \
        const type *value) { \
        ball_bounce_sim_render3d_draw_##name(renderer, view, value); \
        SDL_RenderPresent(renderer); \
    }

SUBMIT_2(basic_box, BallRender3DViewSummary)
SUBMIT_2(solver_fixture, BallRender3DFixtureSummary)
SUBMIT_2(two_sphere, BallRender3DTwoSphereViewSummary)
SUBMIT_3(runtime_box, BallRigid3DBoundedBoxRuntimeState)
SUBMIT_3(two_sphere_runtime, BallRigid3DTwoSphereRuntimeState)
SUBMIT_3(multi_sphere_runtime, BallRigid3DMultiSphereRuntimeState)
SUBMIT_3(mixed_shape_runtime, BallRigid3DMixedShapeRuntimeState)
SUBMIT_3(dynamic_box_runtime, BallRigid3DDynamicBoxRuntimeState)
SUBMIT_3(sphere_dynamic_box_runtime, BallRigid3DSphereDynamicBoxRuntimeState)
SUBMIT_3(rotating_dynamic_box_runtime, BallRigid3DRotatingDynamicBoxRuntimeState)
SUBMIT_3(sphere_rotating_box_runtime, BallRigid3DSphereRotatingBoxRuntimeState)
SUBMIT_3(box_box_dynamic_runtime, BallRigid3DBoxBoxDynamicRuntimeState)
SUBMIT_3(multi_box_oriented_runtime, BallRigid3DObbBodySet3D)
SUBMIT_3(box_static_convex_runtime, BallRigid3DBoxStaticConvexRuntimeState)
SUBMIT_3(convex_pair_runtime, BallRigid3DConvexPairRuntimeState)
SUBMIT_3(convex_world_runtime, BallRigid3DConvexWorldRuntimeState)
