#ifndef BALL_BOUNCE_SIM_SCENE_LIBRARY_H
#define BALL_BOUNCE_SIM_SCENE_LIBRARY_H

#include <stddef.h>
#include <stdio.h>

#include "scene/scene_project.h"

#define BALL_SCENE_LIBRARY_CAP 64

typedef struct BallSceneLibrary {
    char root[BALL_SCENE_PATH_CAP];
    BallSceneProject projects[BALL_SCENE_LIBRARY_CAP];
    size_t count;
} BallSceneLibrary;

int ball_scene_library_init(BallSceneLibrary* library, const char* root);
int ball_scene_library_init_default(BallSceneLibrary* library);
int ball_scene_library_reload(BallSceneLibrary* library);
const BallSceneProject* ball_scene_library_at(const BallSceneLibrary* library, size_t index);
const BallSceneProject* ball_scene_library_find(const BallSceneLibrary* library, const char* id);
int ball_scene_library_create(BallSceneLibrary* library,
                              const SimulationPresetDescriptor* preset,
                              const char* explicit_id,
                              BallSceneProject* out_project);
int ball_scene_library_set_favorite(BallSceneLibrary* library, const char* id, int favorite);
int ball_scene_library_mark_opened(BallSceneLibrary* library, const char* id);
void ball_scene_library_print(const BallSceneLibrary* library, FILE* stream);

#endif
