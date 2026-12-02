#ifndef BALL_RIGID_SCENE_SOURCE_COMPILE_H
#define BALL_RIGID_SCENE_SOURCE_COMPILE_H
#include "interop/rigid_scene_assets.h"
/* Explicit source-pinned exact-region compiler; no arbitrary STL fallback. */
cJSON *ball_rigid_scene_compile_source_regions(const char *directory,
    const char *id,const char *output,char *error,size_t n);
#endif
