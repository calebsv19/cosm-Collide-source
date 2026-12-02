#ifndef BALL_RIGID_GENERATED_SCENE_REPLAY_3D_H
#define BALL_RIGID_GENERATED_SCENE_REPLAY_3D_H

#include "physics/rigid3d/rigid_generated_scene_execution_3d.h"

#define BALL_RIGID_GENERATED_SCENE_FAILURE_REPORT_SCHEMA_3D \
    "ball_rigid_generated_scene_failure_report_3d_v1"

enum {
    BALL_RIGID_GENERATED_SCENE_FAILURE_REPORT_VERSION_3D = 1,
    BALL_RIGID_GENERATED_SCENE_FAILURE_REPORT_TEXT_CAPACITY_3D = 32768
};

typedef enum BallRigidGeneratedSceneReportFailureClass3D {
    BALL_RIGID_GENERATED_SCENE_REPORT_FAILURE_3D_EXECUTION = 0,
    BALL_RIGID_GENERATED_SCENE_REPORT_FAILURE_3D_BEHAVIOR_EXPECTATION,
    BALL_RIGID_GENERATED_SCENE_REPORT_FAILURE_3D_EXACT_REPEAT,
    BALL_RIGID_GENERATED_SCENE_REPORT_FAILURE_3D_REGISTRATION_INVARIANCE,
    BALL_RIGID_GENERATED_SCENE_REPORT_FAILURE_3D_ACCEPTANCE
} BallRigidGeneratedSceneReportFailureClass3D;

typedef enum BallRigidGeneratedSceneReportMetric3D {
    BALL_RIGID_GENERATED_SCENE_REPORT_METRIC_3D_NONE = 0,
    BALL_RIGID_GENERATED_SCENE_REPORT_METRIC_3D_EPISODE_COUNT,
    BALL_RIGID_GENERATED_SCENE_REPORT_METRIC_3D_PENETRATION_M,
    BALL_RIGID_GENERATED_SCENE_REPORT_METRIC_3D_POSITION_CORRECTION_M,
    BALL_RIGID_GENERATED_SCENE_REPORT_METRIC_3D_ENERGY_GAIN_RATIO,
    BALL_RIGID_GENERATED_SCENE_REPORT_METRIC_3D_MOMENTUM_ERROR_KG_MPS,
    BALL_RIGID_GENERATED_SCENE_REPORT_METRIC_3D_CAPACITY_PRESSURE
} BallRigidGeneratedSceneReportMetric3D;

typedef struct BallRigidGeneratedSceneFailureReport3D {
    char schema[64];
    uint32_t report_version;
    uint64_t report_digest;
    BallRigidGeneratedSceneReportFailureClass3D failure_class;
    BallRigidGeneratedSceneReportMetric3D worst_metric;
    double worst_metric_value;
    BallRigidGeneratedSceneBehaviorClass3D expected_behavior;
    BallRigidGeneratedSceneFailure3D generation_failure;
    BallRigidGeneratedSceneDescriptor3D descriptor;
    uint64_t execution_digest;
    BallRigidGeneratedSceneBehaviorClass3D actual_behavior;
    BallRigidGeneratedSceneExecutionFailure3D execution_failure;
    bool accepted;
    BallRigidGeneratedSceneExecutionEvidence3D evidence;
    BallRigidCollisionContactEpisodeSummary3D episodes;
} BallRigidGeneratedSceneFailureReport3D;

typedef struct BallRigidGeneratedSceneReplayResult3D {
    bool exact_match;
    BallRigidGeneratedSceneExecutionResult3D execution;
} BallRigidGeneratedSceneReplayResult3D;

bool ball_rigid_generated_scene_failure_report_3d_capture(
    const BallRigidGeneratedSceneDescriptor3D* descriptor,
    const BallRigidGeneratedSceneExecutionResult3D* execution,
    BallRigidGeneratedSceneReportFailureClass3D failure_class,
    BallRigidGeneratedSceneBehaviorClass3D expected_behavior,
    BallRigidGeneratedSceneReportMetric3D worst_metric,
    double worst_metric_value,
    BallRigidGeneratedSceneFailureReport3D* output);
bool ball_rigid_generated_scene_failure_report_3d_validate(
    const BallRigidGeneratedSceneFailureReport3D* report);
bool ball_rigid_generated_scene_failure_report_3d_format(
    const BallRigidGeneratedSceneFailureReport3D* report,
    char* output,
    size_t output_size);
bool ball_rigid_generated_scene_failure_report_3d_parse(
    const char* text,
    BallRigidGeneratedSceneFailureReport3D* output);
bool ball_rigid_generated_scene_failure_report_3d_write(
    const BallRigidGeneratedSceneFailureReport3D* report,
    const char* path);
bool ball_rigid_generated_scene_failure_report_3d_read(
    const char* path,
    BallRigidGeneratedSceneFailureReport3D* output);
bool ball_rigid_generated_scene_failure_report_3d_replay(
    const BallRigidGeneratedSceneFailureReport3D* report,
    const BallCollisionRepresentationArtifact3D* const
        artifacts[BALL_RIGID_GENERATED_SCENE_FIXTURE_COUNT_3D],
    BallRigidGeneratedSceneReplayResult3D* output);
void ball_rigid_generated_scene_replay_result_3d_free(
    BallRigidGeneratedSceneReplayResult3D* result);
const char* ball_rigid_generated_scene_report_failure_class_3d_name(
    BallRigidGeneratedSceneReportFailureClass3D failure_class);
const char* ball_rigid_generated_scene_report_metric_3d_name(
    BallRigidGeneratedSceneReportMetric3D metric);

#endif
