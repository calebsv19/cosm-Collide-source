#ifndef BALL_BOUNCE_SIM_RENDER3D_COLLISION_SCENARIO_H
#define BALL_BOUNCE_SIM_RENDER3D_COLLISION_SCENARIO_H

#include "physics/rigid3d/rigid_collision_scenario_visual_3d.h"
#include "render/ball_bounce_sim_render3d.h"

typedef struct BallRender3DCollisionScenarioTrace {
    unsigned clear_count;
    unsigned present_count;
    unsigned body_count;
    unsigned child_count;
    unsigned feature_edge_count;
    unsigned floor_line_count;
    unsigned divider_line_count;
    unsigned center_of_mass_marker_count;
    unsigned contact_marker_count;
    unsigned semantic_marker_count;
    size_t milestone_index;
    BallRigidCollisionScenarioEventKind3D milestone_kind;
    uint64_t reference_tick;
    uint64_t compiler_tick;
} BallRender3DCollisionScenarioTrace;

typedef struct BallRender3DCollisionPairInput3D {
    const char* profile_name;
    const BallRigidCollisionVisualStream3D* streams[2];
    const BallCollisionRepresentationArtifact3D* artifacts[2][2];
    double playback_ticks[2];
    size_t checkpoint_index;
    BallRigidCollisionScenarioEventKind3D checkpoint_kind;
} BallRender3DCollisionPairInput3D;

bool ball_bounce_sim_render3d_collision_pair_view_init(
    const BallRender3DCollisionPairInput3D* input,
    BallRender3DViewSummary* out_view);
bool ball_bounce_sim_render3d_submit_collision_pair_traced(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRender3DCollisionPairInput3D* input,
    BallRender3DCollisionScenarioTrace* trace);
bool ball_bounce_sim_render3d_draw_collision_pair_traced(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRender3DCollisionPairInput3D* input,
    BallRender3DCollisionScenarioTrace* trace);

bool ball_bounce_sim_render3d_collision_scenario_view_init(
    const BallRigidCollisionScenarioVisualState3D* state,
    BallRender3DViewSummary* out_view);
bool ball_bounce_sim_render3d_submit_collision_scenario_traced(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigidCollisionScenarioVisualState3D* state,
    BallRender3DCollisionScenarioTrace* trace);
bool ball_bounce_sim_render3d_draw_collision_scenario_traced(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigidCollisionScenarioVisualState3D* state,
    BallRender3DCollisionScenarioTrace* trace);
void ball_bounce_sim_render3d_submit_collision_scenario(
    SDL_Renderer* renderer,
    const BallRender3DViewSummary* view,
    const BallRigidCollisionScenarioVisualState3D* state);

#endif
