// SPDX-License-Identifier: Apache-2.0

#include "runtime/runtime_cli_dispatch.h"
#include "interop/collision_scene_cli.h"
#include "app/app_collision_scene.h"
#include "runtime/runtime_collision_session.h"
#include "runtime/runtime_collision_document.h"
#include "runtime/runtime_collision_control.h"

#include "app/app_random_scene_shell.h"
#include "app/app_imported_compound_lab.h"
#include "app/app_imported_compound_pair_lab.h"
#include "app/app_session_controller.h"
#include "app/app_seeded_compound_pair.h"
#include "app/app_seeded_compound_room.h"
#include "app/app_rigid3d_shell.h"
#include "app/app_simulation_menu_shell.h"
#include "app/app_shell.h"
#include "launch/simulation_launch_resolver.h"
#include "physics/rigid2d/rigid_runtime_2d.h"
#include "runtime/runtime_modes.h"
#if defined(BALL_BOUNCE_SIM_USE_VULKAN)
#include "runtime/ball_bounce_sim_vulkan_rollout.h"
#endif
#include "scenario/scenario_catalog.h"
#include "sim/simulation_core.h"
#include "worker/worker_job_contract.h"

#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef enum BallBounceSimCliMode {
    BALL_BOUNCE_SIM_CLI_HEADLESS_ARTIFACT = 0,
    BALL_BOUNCE_SIM_CLI_WORKER_JOB,
    BALL_BOUNCE_SIM_CLI_HEADLESS_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_STATE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_RUNTIME_SUMMARY,
    BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_FIXTURE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_OUTLINE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_FIXTURE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_DECOMPOSITION_SUMMARY,
    BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_DECOMPOSITION_SUMMARY,
    BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_COMPOUND_SUMMARY,
    BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_COMPOUND_SUMMARY,
    BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_RUNTIME_CONTACT_SUMMARY,
    BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_RUNTIME_CONTACT_SUMMARY,
    BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_RESPONSE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_RESPONSE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_POLYGON_RUNTIME_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_COMPOUND_RUNTIME_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_COMPOUND_CONTACT_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_COMPOUND_RESPONSE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_PAIR_CIRCLE_RESPONSE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_PAIR_SQUARE_RESPONSE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_PAIR_HEX_RESPONSE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_PAIR_COMPOUND_RESPONSE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_AGENT_SCENE_EXPECTATION,
    BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_PAIR_CANDIDATES,
    BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_BROADPHASE_FILTER_REVIEW,
    BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_FILTERED_CANDIDATES,
    BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_FILTERED_CONTACT_CENSUS,
    BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_PART_COLLECTION_REVIEW,
    BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_CONTACT_CENSUS,
    BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_RESPONSE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_TIMELINE,
    BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_REVIEW_ARTIFACTS,
    BALL_BOUNCE_SIM_CLI_RIGID_RUNTIME_WORLD_BODY_SET,
    BALL_BOUNCE_SIM_CLI_RIGID_RUNTIME_WORLD_RESPONSE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_STEP_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_RISK_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_ADAPTIVE_STEP_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_TOI_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_FEEDBACK_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_EXACT_CCD_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_CONTACT_WORLD_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_CONTACT_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_TEMPORAL_SCAN,
    BALL_BOUNCE_SIM_CLI_RIGID_CONTACT_LAB_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_FOUNDATION_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONTACT_GENERATION_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONTACT_WORLD_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_SOLVER_RESPONSE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_TWO_SPHERE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_VIEW_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_VIEW_FIXTURE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_RUNTIME_VIEW_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_TWO_SPHERE_VIEW_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_VIEW_ARTIFACT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_RUNTIME_STEP_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_RUNTIME_BOX_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_TWO_SPHERE_RUNTIME_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_MULTI_SPHERE_RUNTIME_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_MIXED_SHAPE_RUNTIME_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_MIXED_SHAPE_DIAGNOSTIC,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_DYNAMIC_BOX_RUNTIME_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_SPHERE_DYNAMIC_BOX_RUNTIME_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_ROTATING_DYNAMIC_BOX_RUNTIME_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_SPHERE_ROTATING_BOX_RUNTIME_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_BOX_BOX_DYNAMIC_RUNTIME_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_MULTI_BOX_ORIENTED_RUNTIME_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_WORLD_RUNTIME_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_FOUNDATION_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_TEMPORAL_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_MULTIBODY_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CONTACT_CHURN_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_DEGENERACY_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_PERTURBATION_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_DIFFERENTIAL_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_SPHERE_POLYTOPE_DIFFERENTIAL_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_SPHERE_POLYTOPE_WITNESS_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_POLYTOPE_MANIFOLD_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_POLYTOPE_MANIFOLD_PERSISTENCE_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_POLYTOPE_PERSISTENCE_TRAJECTORY_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_PERSISTENCE_STRESS_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_MIXED_CONVEX_PERSISTENCE_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_MOTION_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CAST_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_SHADOW_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_RESPONSE_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_RUNTIME_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_ROTATION_STRESS_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_ROTATION_RUNTIME_STRESS_AUDIT,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_VISUAL_COMPARE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_3D_VIEW_SDL,
    BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_SDL,
    BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_FIXTURE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_CONTACT_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_CURATED_CONTACT_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_RESPONSE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_CURATED_RESPONSE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_VISUAL_SCENE,
    BALL_BOUNCE_SIM_CLI_RIGID_PAIR_VISUAL_SCENE,
    BALL_BOUNCE_SIM_CLI_RIGID_COLLISION_TIMELINE,
    BALL_BOUNCE_SIM_CLI_RIGID_POLYGON_CONTACT_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_POLYGON_RESPONSE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_BOX_RUNTIME_GATE_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_BOX_ANGULAR_SUMMARY,
    BALL_BOUNCE_SIM_CLI_RIGID_BOX_FRICTION_SUMMARY,
    BALL_BOUNCE_SIM_CLI_CONTACT_DEBUG_SUMMARY,
    BALL_BOUNCE_SIM_CLI_MODE_COUNT
} BallBounceSimCliMode;

typedef enum BallBounceSimCliArgKind {
    BALL_BOUNCE_SIM_CLI_ARG_NONE = 0,
    BALL_BOUNCE_SIM_CLI_ARG_SCENARIO,
    BALL_BOUNCE_SIM_CLI_ARG_NAME,
    BALL_BOUNCE_SIM_CLI_ARG_WORKER_JOB
} BallBounceSimCliArgKind;

typedef struct BallBounceSimCliModeSpec {
    const char* prefix;
    BallBounceSimCliMode mode;
    BallBounceSimCliArgKind arg_kind;
} BallBounceSimCliModeSpec;

typedef struct BallBounceSimCliDispatchState {
    int scenario_index;
    const char* headless_output_dir;
    const char* worker_job_request_path;
    const char* rigid_random_seed;
    const char* rigid_random_profile;
    const char* rigid_random_report_dir;
    const char* rigid_random_material_profile;
    double rigid_random_time_scale;
    int rigid_random_exact_ccd_visual_policy;
    int wall_solver_mode;
    int rigid_runtime_render_mode;
    int mode_enabled[BALL_BOUNCE_SIM_CLI_MODE_COUNT];
    const char* mode_value[BALL_BOUNCE_SIM_CLI_MODE_COUNT];
} BallBounceSimCliDispatchState;

static const BallBounceSimCliModeSpec BALL_BOUNCE_SIM_CLI_MODE_SPECS[] = {
    {"--headless-summary=", BALL_BOUNCE_SIM_CLI_HEADLESS_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--rigid-state-summary=", BALL_BOUNCE_SIM_CLI_RIGID_STATE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--rigid-runtime-summary=", BALL_BOUNCE_SIM_CLI_RIGID_RUNTIME_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--collider-mask-fixture-summary=", BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_FIXTURE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--collider-mask-outline-summary=", BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_OUTLINE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--collider-mask-curated-fixture-summary=", BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_FIXTURE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--collider-mask-decomposition-summary=", BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_DECOMPOSITION_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--collider-mask-curated-decomposition-summary=", BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_DECOMPOSITION_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--collider-mask-compound-summary=", BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_COMPOUND_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--collider-mask-curated-compound-summary=", BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_COMPOUND_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--collider-mask-runtime-contact-summary=", BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_RUNTIME_CONTACT_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--collider-mask-curated-runtime-contact-summary=", BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_RUNTIME_CONTACT_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--collider-mask-response-summary=", BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_RESPONSE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--collider-mask-curated-response-summary=", BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_RESPONSE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-polygon-runtime-summary=", BALL_BOUNCE_SIM_CLI_RIGID_POLYGON_RUNTIME_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--rigid-compound-runtime-summary=", BALL_BOUNCE_SIM_CLI_RIGID_COMPOUND_RUNTIME_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--rigid-compound-contact-summary=", BALL_BOUNCE_SIM_CLI_RIGID_COMPOUND_CONTACT_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--rigid-compound-response-summary=", BALL_BOUNCE_SIM_CLI_RIGID_COMPOUND_RESPONSE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--rigid-pair-circle-response-summary=", BALL_BOUNCE_SIM_CLI_RIGID_PAIR_CIRCLE_RESPONSE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--rigid-pair-square-response-summary=", BALL_BOUNCE_SIM_CLI_RIGID_PAIR_SQUARE_RESPONSE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--rigid-pair-hex-response-summary=", BALL_BOUNCE_SIM_CLI_RIGID_PAIR_HEX_RESPONSE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--rigid-pair-compound-response-summary=", BALL_BOUNCE_SIM_CLI_RIGID_PAIR_COMPOUND_RESPONSE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--rigid-agent-scene-expectation=", BALL_BOUNCE_SIM_CLI_RIGID_AGENT_SCENE_EXPECTATION, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-multi-scene-summary=", BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-multi-scene-pair-candidates=", BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_PAIR_CANDIDATES, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-multi-scene-broadphase-filter-review=", BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_BROADPHASE_FILTER_REVIEW, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-multi-scene-filtered-candidates=", BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_FILTERED_CANDIDATES, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-multi-scene-filtered-contact-census=", BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_FILTERED_CONTACT_CENSUS, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-multi-scene-part-collection-review=", BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_PART_COLLECTION_REVIEW, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-multi-scene-contact-census=", BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_CONTACT_CENSUS, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-multi-scene-response-summary=", BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_RESPONSE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-multi-timeline=", BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_TIMELINE, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-multi-review-artifacts=", BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_REVIEW_ARTIFACTS, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-runtime-world-body-set=", BALL_BOUNCE_SIM_CLI_RIGID_RUNTIME_WORLD_BODY_SET, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-runtime-world-response-summary=", BALL_BOUNCE_SIM_CLI_RIGID_RUNTIME_WORLD_RESPONSE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-random-scene-summary=", BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-random-scene-step-summary=", BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_STEP_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-random-scene-risk-summary=", BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_RISK_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-random-scene-adaptive-step-summary=", BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_ADAPTIVE_STEP_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-random-scene-toi-summary=", BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_TOI_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-random-scene-feedback-summary=", BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_FEEDBACK_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-random-scene-exact-ccd-summary=", BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_EXACT_CCD_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-contact-world-summary=", BALL_BOUNCE_SIM_CLI_RIGID_CONTACT_WORLD_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-random-scene-contact-audit=", BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_CONTACT_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-random-scene-temporal-scan=", BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_TEMPORAL_SCAN, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-contact-lab-audit=", BALL_BOUNCE_SIM_CLI_RIGID_CONTACT_LAB_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-foundation-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_FOUNDATION_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-contact-generation-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONTACT_GENERATION_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-contact-world-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONTACT_WORLD_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-solver-response-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_SOLVER_RESPONSE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-two-sphere-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_TWO_SPHERE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-view-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_VIEW_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-view-fixture-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_VIEW_FIXTURE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-runtime-view-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_RUNTIME_VIEW_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-two-sphere-view-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_TWO_SPHERE_VIEW_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-view-artifact=", BALL_BOUNCE_SIM_CLI_RIGID_3D_VIEW_ARTIFACT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-runtime-step-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_RUNTIME_STEP_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-runtime-box-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_RUNTIME_BOX_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-two-sphere-runtime-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_TWO_SPHERE_RUNTIME_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-multi-sphere-runtime-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_MULTI_SPHERE_RUNTIME_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-mixed-shape-runtime-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_MIXED_SHAPE_RUNTIME_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-mixed-shape-diagnostic=", BALL_BOUNCE_SIM_CLI_RIGID_3D_MIXED_SHAPE_DIAGNOSTIC, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-dynamic-box-runtime-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_DYNAMIC_BOX_RUNTIME_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-sphere-dynamic-box-runtime-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_SPHERE_DYNAMIC_BOX_RUNTIME_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-rotating-dynamic-box-runtime-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_ROTATING_DYNAMIC_BOX_RUNTIME_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-sphere-rotating-box-runtime-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_SPHERE_ROTATING_BOX_RUNTIME_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-box-box-dynamic-runtime-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_BOX_BOX_DYNAMIC_RUNTIME_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-multi-box-oriented-runtime-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_MULTI_BOX_ORIENTED_RUNTIME_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-world-runtime-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_WORLD_RUNTIME_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-foundation-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_FOUNDATION_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-temporal-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_TEMPORAL_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-multibody-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_MULTIBODY_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-contact-churn-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CONTACT_CHURN_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-degeneracy-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_DEGENERACY_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-perturbation-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_PERTURBATION_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-differential-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_DIFFERENTIAL_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-sphere-polytope-differential-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_SPHERE_POLYTOPE_DIFFERENTIAL_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-sphere-polytope-witness-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_SPHERE_POLYTOPE_WITNESS_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-polytope-manifold-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_POLYTOPE_MANIFOLD_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-polytope-manifold-persistence-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_POLYTOPE_MANIFOLD_PERSISTENCE_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-polytope-persistence-trajectory-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_POLYTOPE_PERSISTENCE_TRAJECTORY_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-persistence-stress-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_PERSISTENCE_STRESS_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-mixed-convex-persistence-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_MIXED_CONVEX_PERSISTENCE_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-motion-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_MOTION_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-cast-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CAST_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-ccd-shadow-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_SHADOW_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-ccd-response-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_RESPONSE_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-ccd-runtime-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_RUNTIME_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-ccd-rotation-stress-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_ROTATION_STRESS_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-ccd-rotation-runtime-stress-audit=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_ROTATION_RUNTIME_STRESS_AUDIT, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-convex-ccd-visual-compare-summary=", BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_VISUAL_COMPARE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-3d-view=", BALL_BOUNCE_SIM_CLI_RIGID_3D_VIEW_SDL, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-generated-pair-fixture-summary=", BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_FIXTURE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-generated-pair-contact-summary=", BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_CONTACT_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-generated-pair-curated-contact-summary=", BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_CURATED_CONTACT_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-generated-pair-response-summary=", BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_RESPONSE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-generated-pair-curated-response-summary=", BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_CURATED_RESPONSE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-generated-pair-visual-scene=", BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_VISUAL_SCENE, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-pair-visual-scene=", BALL_BOUNCE_SIM_CLI_RIGID_PAIR_VISUAL_SCENE, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-collision-timeline=", BALL_BOUNCE_SIM_CLI_RIGID_COLLISION_TIMELINE, BALL_BOUNCE_SIM_CLI_ARG_NAME},
    {"--rigid-polygon-contact-summary=", BALL_BOUNCE_SIM_CLI_RIGID_POLYGON_CONTACT_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--rigid-polygon-response-summary=", BALL_BOUNCE_SIM_CLI_RIGID_POLYGON_RESPONSE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--rigid-box-runtime-summary=", BALL_BOUNCE_SIM_CLI_RIGID_BOX_RUNTIME_GATE_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--rigid-box-angular-summary=", BALL_BOUNCE_SIM_CLI_RIGID_BOX_ANGULAR_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--rigid-box-friction-summary=", BALL_BOUNCE_SIM_CLI_RIGID_BOX_FRICTION_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--contact-debug-summary=", BALL_BOUNCE_SIM_CLI_CONTACT_DEBUG_SUMMARY, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--headless-run=", BALL_BOUNCE_SIM_CLI_HEADLESS_ARTIFACT, BALL_BOUNCE_SIM_CLI_ARG_SCENARIO},
    {"--worker-job=", BALL_BOUNCE_SIM_CLI_WORKER_JOB, BALL_BOUNCE_SIM_CLI_ARG_WORKER_JOB},
};

static int ball_bounce_sim_cli_starts_with(const char* arg, const char* prefix) {
    const size_t prefix_len = strlen(prefix);
    return strncmp(arg, prefix, prefix_len) == 0;
}

static void ball_bounce_sim_cli_dispatch_state_init(BallBounceSimCliDispatchState* state) {
    *state = (BallBounceSimCliDispatchState){
        .scenario_index = 0,
        .rigid_random_time_scale = 1.0,
        .wall_solver_mode = BALL_WALL_SOLVER_LEGACY,
        .rigid_runtime_render_mode = BALL_RIGID_RUNTIME_RENDER_OFF,
    };
}

static int ball_bounce_sim_cli_parse_scenario(
    BallBounceSimCliDispatchState* state,
    const char* value,
    const char* program_name) {
    state->scenario_index = scenario_index_from_name(value);
    if (state->scenario_index < 0) {
        print_usage(stderr, program_name);
        return 2;
    }
    return 0;
}

static int ball_bounce_sim_cli_apply_mode_arg(
    BallBounceSimCliDispatchState* state,
    const BallBounceSimCliModeSpec* spec,
    const char* value,
    const char* program_name) {
    if (spec->arg_kind == BALL_BOUNCE_SIM_CLI_ARG_SCENARIO) {
        const int parse_result = ball_bounce_sim_cli_parse_scenario(state, value, program_name);
        if (parse_result != 0) {
            return parse_result;
        }
    } else if (spec->arg_kind == BALL_BOUNCE_SIM_CLI_ARG_WORKER_JOB) {
        state->worker_job_request_path = value;
    } else if (spec->arg_kind == BALL_BOUNCE_SIM_CLI_ARG_NAME) {
        state->mode_value[spec->mode] = value;
    }

    state->mode_enabled[spec->mode] = 1;
    return 0;
}

static int ball_bounce_sim_cli_try_apply_mode_arg(
    BallBounceSimCliDispatchState* state,
    const char* arg,
    const char* program_name,
    int* handled) {
    const size_t mode_count = sizeof(BALL_BOUNCE_SIM_CLI_MODE_SPECS) / sizeof(BALL_BOUNCE_SIM_CLI_MODE_SPECS[0]);

    *handled = 0;
    for (size_t i = 0; i < mode_count; ++i) {
        const BallBounceSimCliModeSpec* spec = &BALL_BOUNCE_SIM_CLI_MODE_SPECS[i];
        if (ball_bounce_sim_cli_starts_with(arg, spec->prefix)) {
            *handled = 1;
            return ball_bounce_sim_cli_apply_mode_arg(state, spec, arg + strlen(spec->prefix), program_name);
        }
    }
    return 0;
}

static int ball_bounce_sim_cli_dispatch_named_scenario_mode(
    const BallBounceSimCliDispatchState* state,
    BallBounceSimCliMode mode,
    const char* program_name,
    int (*run_mode)(FILE*, int)) {
    const int scenario_index = scenario_index_from_name(state->mode_value[mode]);
    if (scenario_index < 0) {
        print_usage(stderr, program_name);
        return 2;
    }
    return run_mode(stdout, scenario_index);
}

static int ball_bounce_sim_cli_dispatch_mode(
    const BallBounceSimCliDispatchState* state,
    const char* program_name,
    BallBounceSimCliMode mode) {
    switch (mode) {
        case BALL_BOUNCE_SIM_CLI_HEADLESS_ARTIFACT:
            return run_headless_artifact_mode(
                state->scenario_index,
                state->headless_output_dir,
                state->wall_solver_mode,
                state->rigid_runtime_render_mode);
        case BALL_BOUNCE_SIM_CLI_WORKER_JOB:
            return run_worker_job_contract(state->worker_job_request_path, state->headless_output_dir);
        case BALL_BOUNCE_SIM_CLI_HEADLESS_SUMMARY:
            return run_headless_summary_mode(stdout, state->scenario_index, state->wall_solver_mode);
        case BALL_BOUNCE_SIM_CLI_RIGID_STATE_SUMMARY:
            return run_rigid_state_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_RIGID_RUNTIME_SUMMARY:
            return run_rigid_runtime_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_FIXTURE_SUMMARY:
            return run_collider_mask_fixture_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_OUTLINE_SUMMARY:
            return run_collider_mask_outline_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_FIXTURE_SUMMARY:
            return run_collider_mask_curated_fixture_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_DECOMPOSITION_SUMMARY:
            return run_collider_mask_decomposition_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_DECOMPOSITION_SUMMARY:
            return run_collider_mask_curated_decomposition_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_COMPOUND_SUMMARY:
            return ball_bounce_sim_cli_dispatch_named_scenario_mode(
                state,
                mode,
                program_name,
                run_collider_mask_compound_summary_mode);
        case BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_COMPOUND_SUMMARY:
            return run_collider_mask_curated_compound_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_RUNTIME_CONTACT_SUMMARY:
            return ball_bounce_sim_cli_dispatch_named_scenario_mode(
                state,
                mode,
                program_name,
                run_collider_mask_runtime_contact_summary_mode);
        case BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_RUNTIME_CONTACT_SUMMARY:
            return run_collider_mask_curated_runtime_contact_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_RESPONSE_SUMMARY:
            return ball_bounce_sim_cli_dispatch_named_scenario_mode(
                state,
                mode,
                program_name,
                run_collider_mask_response_summary_mode);
        case BALL_BOUNCE_SIM_CLI_COLLIDER_MASK_CURATED_RESPONSE_SUMMARY:
            return run_collider_mask_curated_response_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_POLYGON_RUNTIME_SUMMARY:
            return run_rigid_polygon_runtime_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_RIGID_COMPOUND_RUNTIME_SUMMARY:
            return run_rigid_compound_runtime_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_RIGID_COMPOUND_CONTACT_SUMMARY:
            return run_rigid_compound_contact_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_RIGID_COMPOUND_RESPONSE_SUMMARY:
            return run_rigid_compound_response_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_RIGID_PAIR_CIRCLE_RESPONSE_SUMMARY:
            return run_rigid_pair_circle_response_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_RIGID_PAIR_SQUARE_RESPONSE_SUMMARY:
            return run_rigid_pair_square_response_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_RIGID_PAIR_HEX_RESPONSE_SUMMARY:
            return run_rigid_pair_hex_response_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_RIGID_PAIR_COMPOUND_RESPONSE_SUMMARY:
            return run_rigid_pair_compound_response_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_RIGID_AGENT_SCENE_EXPECTATION:
            return run_rigid_agent_scene_expectation_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_SUMMARY:
            return run_rigid_multi_scene_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_PAIR_CANDIDATES:
            return run_rigid_multi_scene_pair_candidates_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_BROADPHASE_FILTER_REVIEW:
            return run_rigid_multi_scene_broadphase_filter_review_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_FILTERED_CANDIDATES:
            return run_rigid_multi_scene_filtered_candidates_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_FILTERED_CONTACT_CENSUS:
            return run_rigid_multi_scene_filtered_contact_census_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_PART_COLLECTION_REVIEW:
            return run_rigid_multi_scene_part_collection_review_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_CONTACT_CENSUS:
            return run_rigid_multi_scene_contact_census_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_RESPONSE_SUMMARY:
            return run_rigid_multi_scene_response_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_TIMELINE:
            return run_rigid_multi_scene_timeline_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_MULTI_SCENE_REVIEW_ARTIFACTS:
            return run_rigid_multi_scene_review_artifacts_mode(
                stdout,
                state->mode_value[mode],
                state->headless_output_dir);
        case BALL_BOUNCE_SIM_CLI_RIGID_RUNTIME_WORLD_BODY_SET:
            return run_rigid_runtime_world_body_set_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_RUNTIME_WORLD_RESPONSE_SUMMARY:
            return run_rigid_runtime_world_response_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_SUMMARY:
            return run_rigid_random_scene_summary_mode(
                stdout,
                state->mode_value[mode],
                state->rigid_random_seed,
                state->rigid_random_profile);
        case BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_STEP_SUMMARY:
            return run_rigid_random_scene_step_summary_mode(
                stdout,
                state->mode_value[mode],
                state->rigid_random_seed,
                state->rigid_random_profile);
        case BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_RISK_SUMMARY:
            return run_rigid_random_scene_risk_summary_mode(
                stdout,
                state->mode_value[mode],
                state->rigid_random_seed,
                state->rigid_random_profile);
        case BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_ADAPTIVE_STEP_SUMMARY:
            return run_rigid_random_scene_adaptive_step_summary_mode(
                stdout,
                state->mode_value[mode],
                state->rigid_random_seed,
                state->rigid_random_profile);
        case BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_TOI_SUMMARY:
            return run_rigid_random_scene_toi_summary_mode(
                stdout,
                state->mode_value[mode],
                state->rigid_random_seed,
                state->rigid_random_profile);
        case BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_FEEDBACK_SUMMARY:
            return run_rigid_random_scene_feedback_summary_mode(
                stdout,
                state->mode_value[mode],
                state->rigid_random_seed,
                state->rigid_random_profile);
        case BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_EXACT_CCD_SUMMARY:
            return run_rigid_random_scene_exact_ccd_summary_mode(
                stdout,
                state->mode_value[mode],
                state->rigid_random_seed,
                state->rigid_random_profile);
        case BALL_BOUNCE_SIM_CLI_RIGID_CONTACT_WORLD_SUMMARY:
            return run_rigid_contact_world_summary_mode(
                stdout,
                state->mode_value[mode],
                state->rigid_random_seed,
                state->rigid_random_profile);
        case BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_CONTACT_AUDIT:
            return run_rigid_random_scene_contact_audit_mode(
                stdout,
                state->mode_value[mode],
                state->rigid_random_seed,
                state->rigid_random_profile,
                state->headless_output_dir);
        case BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_TEMPORAL_SCAN:
            return run_rigid_random_scene_temporal_scan_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_CONTACT_LAB_AUDIT:
            return run_rigid_contact_lab_audit_mode(stdout, state->mode_value[mode], state->headless_output_dir);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_FOUNDATION_SUMMARY:
            return run_rigid_3d_foundation_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONTACT_GENERATION_SUMMARY:
            return run_rigid_3d_contact_generation_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONTACT_WORLD_SUMMARY:
            return run_rigid_3d_contact_world_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_SOLVER_RESPONSE_SUMMARY:
            return run_rigid_3d_solver_response_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_TWO_SPHERE_SUMMARY:
            return run_rigid_3d_two_sphere_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_VIEW_SUMMARY:
            return run_rigid_3d_view_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_VIEW_FIXTURE_SUMMARY:
            return run_rigid_3d_view_fixture_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_RUNTIME_VIEW_SUMMARY:
            return run_rigid_3d_runtime_view_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_TWO_SPHERE_VIEW_SUMMARY:
            return run_rigid_3d_two_sphere_view_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_VIEW_ARTIFACT:
            return run_rigid_3d_view_artifact_mode(stdout, state->mode_value[mode], state->headless_output_dir);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_RUNTIME_STEP_SUMMARY:
            return run_rigid_3d_runtime_step_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_RUNTIME_BOX_SUMMARY:
            return run_rigid_3d_runtime_box_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_TWO_SPHERE_RUNTIME_SUMMARY:
            return run_rigid_3d_two_sphere_runtime_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_MULTI_SPHERE_RUNTIME_SUMMARY:
            return run_rigid_3d_multi_sphere_runtime_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_MIXED_SHAPE_RUNTIME_SUMMARY:
            return run_rigid_3d_mixed_shape_runtime_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_MIXED_SHAPE_DIAGNOSTIC:
            return run_rigid_3d_mixed_shape_diagnostic_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_DYNAMIC_BOX_RUNTIME_SUMMARY:
            return run_rigid_3d_dynamic_box_runtime_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_SPHERE_DYNAMIC_BOX_RUNTIME_SUMMARY:
            return run_rigid_3d_sphere_dynamic_box_runtime_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_ROTATING_DYNAMIC_BOX_RUNTIME_SUMMARY:
            return run_rigid_3d_rotating_dynamic_box_runtime_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_SPHERE_ROTATING_BOX_RUNTIME_SUMMARY:
            return run_rigid_3d_sphere_rotating_box_runtime_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_BOX_BOX_DYNAMIC_RUNTIME_SUMMARY:
            return run_rigid_3d_box_box_dynamic_runtime_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_MULTI_BOX_ORIENTED_RUNTIME_SUMMARY:
            return run_rigid_3d_multi_box_oriented_runtime_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_WORLD_RUNTIME_SUMMARY:
            return run_rigid_3d_convex_world_runtime_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_FOUNDATION_AUDIT:
            return run_rigid_3d_convex_foundation_audit_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_TEMPORAL_AUDIT:
            return run_rigid_3d_convex_temporal_audit_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_MULTIBODY_AUDIT:
            return run_rigid_3d_convex_multibody_audit_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CONTACT_CHURN_AUDIT:
            return run_rigid_3d_convex_contact_churn_audit_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_DEGENERACY_AUDIT:
            return run_rigid_3d_convex_degeneracy_audit_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_PERTURBATION_AUDIT:
            return run_rigid_3d_convex_perturbation_audit_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_DIFFERENTIAL_AUDIT:
            return run_rigid_3d_convex_differential_audit_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_SPHERE_POLYTOPE_DIFFERENTIAL_AUDIT:
            return run_rigid_3d_sphere_polytope_differential_audit_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_SPHERE_POLYTOPE_WITNESS_AUDIT:
            return run_rigid_3d_sphere_polytope_witness_audit_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_POLYTOPE_MANIFOLD_AUDIT:
            return run_rigid_3d_polytope_manifold_audit_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_POLYTOPE_MANIFOLD_PERSISTENCE_AUDIT:
            return run_rigid_3d_polytope_manifold_persistence_audit_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_POLYTOPE_PERSISTENCE_TRAJECTORY_AUDIT:
            return run_rigid_3d_polytope_persistence_trajectory_audit_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_PERSISTENCE_STRESS_AUDIT:
            return run_rigid_3d_convex_persistence_stress_audit_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_MIXED_CONVEX_PERSISTENCE_AUDIT:
            return run_rigid_3d_mixed_convex_persistence_audit_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_MOTION_AUDIT:
            return run_rigid_3d_convex_motion_audit_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CAST_AUDIT:
            return run_rigid_3d_convex_cast_audit_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_SHADOW_AUDIT:
            return run_rigid_3d_convex_ccd_shadow_audit_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_RESPONSE_AUDIT:
            return run_rigid_3d_convex_ccd_response_audit_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_RUNTIME_AUDIT:
            return run_rigid_3d_convex_ccd_runtime_audit_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_ROTATION_STRESS_AUDIT:
            return run_rigid_3d_convex_ccd_rotation_stress_audit_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_ROTATION_RUNTIME_STRESS_AUDIT:
            return run_rigid_3d_convex_ccd_rotation_runtime_stress_audit_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_CONVEX_CCD_VISUAL_COMPARE_SUMMARY:
            return run_rigid_3d_convex_ccd_visual_compare_summary_mode(
                stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_3D_VIEW_SDL:
            return run_rigid_3d_view_app(state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_SDL:
            return run_random_scene_sdl_app(
                state->rigid_random_seed,
                state->rigid_random_profile,
                state->rigid_random_report_dir,
                state->rigid_random_material_profile,
                state->rigid_random_exact_ccd_visual_policy,
                state->rigid_random_time_scale);
        case BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_FIXTURE_SUMMARY:
            return run_rigid_generated_pair_fixture_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_CONTACT_SUMMARY:
            return run_rigid_generated_pair_contact_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_CURATED_CONTACT_SUMMARY:
            return run_rigid_generated_pair_curated_contact_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_RESPONSE_SUMMARY:
            return run_rigid_generated_pair_response_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_CURATED_RESPONSE_SUMMARY:
            return run_rigid_generated_pair_curated_response_summary_mode(stdout, state->mode_value[mode]);
        case BALL_BOUNCE_SIM_CLI_RIGID_GENERATED_PAIR_VISUAL_SCENE:
            return run_rigid_generated_pair_visual_scene_mode(
                stdout,
                state->mode_value[mode],
                state->headless_output_dir);
        case BALL_BOUNCE_SIM_CLI_RIGID_PAIR_VISUAL_SCENE:
            return run_rigid_pair_visual_scene_mode(
                stdout,
                state->mode_value[mode],
                state->headless_output_dir);
        case BALL_BOUNCE_SIM_CLI_RIGID_COLLISION_TIMELINE:
            return run_rigid_collision_timeline_mode(stdout, state->mode_value[mode], state->headless_output_dir);
        case BALL_BOUNCE_SIM_CLI_RIGID_POLYGON_CONTACT_SUMMARY:
            return run_rigid_polygon_contact_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_RIGID_POLYGON_RESPONSE_SUMMARY:
            return run_rigid_polygon_response_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_RIGID_BOX_RUNTIME_GATE_SUMMARY:
            return run_rigid_box_runtime_gate_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_RIGID_BOX_ANGULAR_SUMMARY:
            return run_rigid_box_angular_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_RIGID_BOX_FRICTION_SUMMARY:
            return run_rigid_box_friction_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_CONTACT_DEBUG_SUMMARY:
            return run_contact_debug_summary_mode(stdout, state->scenario_index);
        case BALL_BOUNCE_SIM_CLI_MODE_COUNT:
            break;
    }
    return run_sdl_app(state->scenario_index, state->wall_solver_mode, state->rigid_runtime_render_mode);
}

static int ball_bounce_sim_dispatch_simulation_id(const char* id_or_alias) {
    SimulationLaunchPlan plan;
    BallSceneLibrary library;
    const SimulationPresetDescriptor* preset;
    const int library_ready = ball_scene_library_init_default(&library);
    if (!(library_ready && simulation_launch_resolve_with_library(id_or_alias, &library, &plan)) &&
        !simulation_launch_resolve(id_or_alias, &plan)) {
        fprintf(stderr, "Unknown simulation preset: %s\n", id_or_alias ? id_or_alias : "");
        return 2;
    }
    if (plan.identity_kind == SIMULATION_LAUNCH_IDENTITY_SCENE)
        ball_scene_library_mark_opened(&library, id_or_alias);
    preset = plan.preset;
    if (preset->launch_target_kind == SIMULATION_LAUNCH_TARGET_SCENARIO) {
        const int scenario_index = scenario_index_from_name(preset->launch_target);
        return scenario_index >= 0 ? run_sdl_app(scenario_index, BALL_WALL_SOLVER_LEGACY, BALL_RIGID_RUNTIME_RENDER_OFF) : 2;
    }
    if (preset->launch_target_kind == SIMULATION_LAUNCH_TARGET_RANDOM_SCENE)
        return run_random_scene_sdl_app(NULL, NULL, NULL, NULL, 0, 1.0);
    return run_rigid_3d_view_app(preset->launch_target);
}

static int ball_bounce_sim_launch_session_preset(const char* preset_id, void* user_context) {
    (void)user_context;
    return ball_bounce_sim_dispatch_simulation_id(preset_id);
}

static int ball_bounce_sim_dispatch_menu(void) {
    return ball_bounce_sim_run_app_session(ball_bounce_sim_launch_session_preset, NULL);
}

int ball_bounce_sim_dispatch_modes(int argc, char** argv) {
    const int scene_result = ball_collision_scene_dispatch(argc,argv);
    if(scene_result>=0)return scene_result;
    const int scene_ui_result = ball_collision_scene_app_dispatch(argc,argv);
    if(scene_ui_result>=0)return scene_ui_result;
    const int control_result = ball_runtime_collision_control_dispatch(argc, argv);
    if (control_result >= 0) return control_result;
    const int document_result = ball_runtime_collision_document_dispatch(argc, argv);
    if (document_result >= 0) return document_result;
    const int session_result = ball_runtime_collision_session_dispatch(argc, argv);
    if (session_result >= 0) return session_result;
    BallBounceSimCliDispatchState state;

    ball_bounce_sim_cli_dispatch_state_init(&state);

    if (argc >= 2) {
        for (int arg_index = 1; arg_index < argc; ++arg_index) {
            const char* arg = argv[arg_index];
            int handled = 0;
            int result = 0;

            if (strcmp(arg, "--vulkan-rollout-self-test") == 0) {
#if defined(BALL_BOUNCE_SIM_USE_VULKAN)
                return ball_bounce_sim_vulkan_rollout_self_test();
#else
                fprintf(stderr,
                        "ball_bounce_sim: Vulkan rollout self-test is unavailable in this build\n");
                return 2;
#endif
            }
            if (strcmp(arg, "--simulation-menu-vulkan-self-test") == 0)
                return run_simulation_menu_vulkan_self_test();
            if (strcmp(arg, "--simulation-menu-sdl-fallback-self-test") == 0)
                return run_simulation_menu_sdl_fallback_self_test();
            if (strcmp(arg, "--seeded-room-vulkan-self-test") == 0)
                return run_seeded_compound_room_vulkan_self_test();
            if (strcmp(arg, "--seeded-room-sdl-fallback-self-test") == 0)
                return run_seeded_compound_room_sdl_fallback_self_test();
            if (strcmp(arg, "--seeded-pair-vulkan-self-test") == 0)
                return run_seeded_compound_pair_vulkan_self_test();
            if (strcmp(arg, "--seeded-pair-sdl-fallback-self-test") == 0)
                return run_seeded_compound_pair_sdl_fallback_self_test();
            if (strcmp(arg, "--imported-compound-vulkan-self-test") == 0)
                return run_imported_compound_lab_vulkan_self_test();
            if (strcmp(arg, "--imported-compound-sdl-fallback-self-test") == 0)
                return run_imported_compound_lab_sdl_fallback_self_test();
            if (strcmp(arg, "--imported-compound-pair-vulkan-self-test") == 0)
                return run_imported_compound_pair_lab_vulkan_self_test();
            if (strcmp(arg, "--imported-compound-pair-sdl-fallback-self-test") == 0)
                return run_imported_compound_pair_lab_sdl_fallback_self_test();
            if (strcmp(arg, "--simulation-menu") == 0) return ball_bounce_sim_dispatch_menu();
            if (strcmp(arg, "--list-simulations") == 0) { simulation_catalog_print(stdout); return 0; }
            if (strcmp(arg, "--list-simulation-schedules") == 0) {
                simulation_pass_schedule_print_all(stdout);
                return 0;
            }
            if (ball_bounce_sim_cli_starts_with(arg, "--describe-simulation-schedule=")) {
                const char* schedule_id = arg + strlen("--describe-simulation-schedule=");
                if (simulation_pass_schedule_print(stdout, schedule_id)) return 0;
                fprintf(stderr, "Unknown simulation schedule: %s\n", schedule_id);
                return 2;
            }
            if (strcmp(arg, "--list-scenes") == 0) {
                BallSceneLibrary library;
                if (!ball_scene_library_init_default(&library)) return 1;
                ball_scene_library_print(&library, stdout);
                return 0;
            }
            if (ball_bounce_sim_cli_starts_with(arg, "--open-simulation=")) {
                return ball_bounce_sim_dispatch_simulation_id(arg + strlen("--open-simulation="));
            }
            if (ball_bounce_sim_cli_starts_with(arg, "--open-scene=")) {
                return ball_bounce_sim_dispatch_simulation_id(arg + strlen("--open-scene="));
            }

            if (strcmp(arg, "--list-scenarios") == 0) {
                print_scenario_list(stdout);
                return 0;
            }
            if (strcmp(arg, "--validate-scenarios") == 0) {
                return validate_scenarios(stdout);
            }
            if (ball_bounce_sim_cli_starts_with(arg, "--describe-scenario=")) {
                result = ball_bounce_sim_cli_parse_scenario(
                    &state,
                    arg + strlen("--describe-scenario="),
                    argv[0]);
                if (result != 0) {
                    return result;
                }
                print_scenario_details(stdout, state.scenario_index);
                return 0;
            }

            result = ball_bounce_sim_cli_try_apply_mode_arg(&state, arg, argv[0], &handled);
            if (result != 0) {
                return result;
            }
            if (handled) {
                continue;
            }

            if (strcmp(arg, "--rigid-random-scene") == 0) {
                state.mode_enabled[BALL_BOUNCE_SIM_CLI_RIGID_RANDOM_SCENE_SDL] = 1;
                continue;
            }

            if (ball_bounce_sim_cli_starts_with(arg, "--output-dir=")) {
                state.headless_output_dir = arg + strlen("--output-dir=");
                continue;
            }
            if (ball_bounce_sim_cli_starts_with(arg, "--wall-solver=")) {
                if (!world_parse_wall_solver_mode(arg + strlen("--wall-solver="), &state.wall_solver_mode)) {
                    print_usage(stderr, argv[0]);
                    return 2;
                }
                continue;
            }
            if (ball_bounce_sim_cli_starts_with(arg, "--rigid-runtime=")) {
                if (!ball_rigid_runtime_parse_render_mode(
                        arg + strlen("--rigid-runtime="),
                        &state.rigid_runtime_render_mode)) {
                    print_usage(stderr, argv[0]);
                    return 2;
                }
                continue;
            }
            if (ball_bounce_sim_cli_starts_with(arg, "--rigid-random-seed=")) {
                state.rigid_random_seed = arg + strlen("--rigid-random-seed=");
                continue;
            }
            if (ball_bounce_sim_cli_starts_with(arg, "--rigid-random-profile=")) {
                state.rigid_random_profile = arg + strlen("--rigid-random-profile=");
                continue;
            }
            if (ball_bounce_sim_cli_starts_with(arg, "--rigid-random-report-dir=")) {
                state.rigid_random_report_dir = arg + strlen("--rigid-random-report-dir=");
                continue;
            }
            if (ball_bounce_sim_cli_starts_with(arg, "--rigid-random-material=")) {
                const char* material = arg + strlen("--rigid-random-material=");
                if (strcmp(material, "soft") == 0 ||
                    strcmp(material, "lossy") == 0 ||
                    strcmp(material, "elastic") == 0 ||
                    strcmp(material, "default") == 0) {
                    state.rigid_random_material_profile = material;
                } else {
                    print_usage(stderr, argv[0]);
                    return 2;
                }
                continue;
            }
            if (ball_bounce_sim_cli_starts_with(arg, "--rigid-random-time-scale=")) {
                char* end = NULL;
                const char* value = arg + strlen("--rigid-random-time-scale=");
                const double parsed = strtod(value, &end);
                if (end == value || end == NULL || *end != '\0' || parsed < 0.0 || parsed > 1.0) {
                    print_usage(stderr, argv[0]);
                    return 2;
                }
                state.rigid_random_time_scale = parsed;
                continue;
            }
            if (ball_bounce_sim_cli_starts_with(arg, "--rigid-random-ccd=")) {
                const char* policy = arg + strlen("--rigid-random-ccd=");
                if (strcmp(policy, "exact") == 0 || strcmp(policy, "exact-opt-in") == 0) {
                    state.rigid_random_exact_ccd_visual_policy = 1;
                } else if (strcmp(policy, "proxy") == 0 || strcmp(policy, "default") == 0) {
                    state.rigid_random_exact_ccd_visual_policy = 0;
                } else {
                    print_usage(stderr, argv[0]);
                    return 2;
                }
                continue;
            }
            if (ball_bounce_sim_cli_starts_with(arg, "--scenario=")) {
                result = ball_bounce_sim_cli_parse_scenario(&state, arg + strlen("--scenario="), argv[0]);
            } else {
                result = ball_bounce_sim_cli_parse_scenario(&state, arg, argv[0]);
            }

            if (result != 0) {
                return result;
            }
        }
    }

    for (int mode = 0; mode < BALL_BOUNCE_SIM_CLI_MODE_COUNT; ++mode) {
        if (state.mode_enabled[mode]) {
            return ball_bounce_sim_cli_dispatch_mode(&state, argv[0], (BallBounceSimCliMode)mode);
        }
    }
    return ball_bounce_sim_dispatch_menu();
}
