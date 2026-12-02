#ifndef BALL_BOUNCE_SIM_SCENE_PROJECT_H
#define BALL_BOUNCE_SIM_SCENE_PROJECT_H

#include "catalog/simulation_catalog.h"

#define BALL_SCENE_PROJECT_SCHEMA "ball_bounce_scene_project_v1"
#define BALL_SCENE_PROJECT_FILE "scene_project.json"
#define BALL_SCENE_ID_CAP 160
#define BALL_SCENE_TITLE_CAP 128
#define BALL_SCENE_PATH_CAP 1024
#define BALL_SCENE_JSON_LIMIT 16384

typedef struct BallSceneProject {
    char id[BALL_SCENE_ID_CAP];
    char title[BALL_SCENE_TITLE_CAP];
    char source_preset_id[BALL_SCENE_ID_CAP];
    char pass_schedule_id[BALL_SCENE_ID_CAP];
    SimulationDimension dimension;
    int favorite;
    long long created_at;
    long long updated_at;
    long long last_opened_at;
    char portable_scene_ref[BALL_SCENE_PATH_CAP];
    char project_root[BALL_SCENE_PATH_CAP];
} BallSceneProject;

int ball_scene_project_init(BallSceneProject* project,
                            const SimulationPresetDescriptor* preset,
                            const char* project_id,
                            const char* title,
                            long long timestamp);
int ball_scene_project_validate(const BallSceneProject* project);
/* Optional caller-owned diagnostic buffer; no global error state. */
int ball_scene_project_write_ex(const BallSceneProject* project, char* error, size_t error_cap);
int ball_scene_project_read_ex(const char* project_root, BallSceneProject* out_project, char* error, size_t error_cap);
int ball_scene_project_write(const BallSceneProject* project);
int ball_scene_project_read(const char* project_root, BallSceneProject* out_project);

#endif
