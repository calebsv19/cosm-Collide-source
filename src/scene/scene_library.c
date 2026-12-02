#include "scene/scene_library.h"

#include <ctype.h>
#include <dirent.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

static int make_dir(const char* path) {
    return mkdir(path, 0755) == 0 || errno == EEXIST;
}

static int make_dirs(const char* path) {
    char copy[BALL_SCENE_PATH_CAP];
    char* cursor;
    if (!path || !path[0] || snprintf(copy, sizeof(copy), "%s", path) >= (int)sizeof(copy)) return 0;
    for (cursor = copy + 1; *cursor; ++cursor) {
        if (*cursor == '/') {
            *cursor = '\0';
            if (!make_dir(copy)) return 0;
            *cursor = '/';
        }
    }
    return make_dir(copy);
}

static int compare_projects(const void* a, const void* b) {
    const BallSceneProject* left = (const BallSceneProject*)a;
    const BallSceneProject* right = (const BallSceneProject*)b;
    if (left->favorite != right->favorite) return right->favorite - left->favorite;
    if (left->last_opened_at != right->last_opened_at) return left->last_opened_at < right->last_opened_at ? 1 : -1;
    if (left->updated_at != right->updated_at) return left->updated_at < right->updated_at ? 1 : -1;
    return strcmp(left->title, right->title);
}

static void slug(const char* source, char* out, size_t cap) {
    size_t read_at = 0;
    size_t write_at = 0;
    int previous_dash = 0;
    while (source && source[read_at] && write_at + 1 < cap) {
        const unsigned char c = (unsigned char)source[read_at++];
        if (isalnum(c)) {
            out[write_at++] = (char)tolower(c);
            previous_dash = 0;
        } else if (!previous_dash && write_at > 0) {
            out[write_at++] = '-';
            previous_dash = 1;
        }
    }
    if (write_at && out[write_at - 1] == '-') --write_at;
    out[write_at] = '\0';
}

int ball_scene_library_init(BallSceneLibrary* library, const char* root) {
    if (!library || !root || !root[0]) return 0;
    memset(library, 0, sizeof(*library));
    if (snprintf(library->root, sizeof(library->root), "%s", root) >= (int)sizeof(library->root)) return 0;
    if (!make_dirs(library->root)) return 0;
    return ball_scene_library_reload(library);
}

int ball_scene_library_init_default(BallSceneLibrary* library) {
    const char* explicit_root = getenv("BALL_BOUNCE_SIM_SCENE_ROOT");
    const char* runtime_root = getenv("BALL_BOUNCE_SIM_RUNTIME_ROOT");
    const char* home = getenv("HOME");
    char root[BALL_SCENE_PATH_CAP];
    if (explicit_root && explicit_root[0]) return ball_scene_library_init(library, explicit_root);
    if (runtime_root && runtime_root[0]) {
        snprintf(root, sizeof(root), "%s/scenes", runtime_root);
    } else if (home && home[0]) {
        snprintf(root, sizeof(root), "%s/Library/Application Support/BallBounceSim/runtime/scenes", home);
    } else {
        snprintf(root, sizeof(root), "/tmp/BallBounceSim/runtime/scenes");
    }
    return ball_scene_library_init(library, root);
}

int ball_scene_library_reload(BallSceneLibrary* library) {
    DIR* directory;
    struct dirent* entry;
    if (!library || !library->root[0]) return 0;
    directory = opendir(library->root);
    if (!directory) return 0;
    BallSceneProject *next = calloc(BALL_SCENE_LIBRARY_CAP, sizeof(*next));
    if (!next) {
        closedir(directory);
        return 0;
    }
    size_t count = 0;
    int ok = 1;
    while (count < BALL_SCENE_LIBRARY_CAP) {
        errno = 0;
        entry = readdir(directory);
        if (!entry) {
            ok = errno == 0;
            break;
        }
        char project_root[BALL_SCENE_PATH_CAP];
        if (entry->d_name[0] == '.') continue;
        if (snprintf(project_root, sizeof(project_root), "%s/%s", library->root, entry->d_name) >= (int)sizeof(project_root)) continue;
        if (ball_scene_project_read(project_root, &next[count])) ++count;
    }
    if (closedir(directory) != 0) ok = 0;
    if (ok) {
        qsort(next, count, sizeof(*next), compare_projects);
        memcpy(library->projects, next, count * sizeof(*next));
        library->count = count;
    }
    free(next);
    return ok;
}

const BallSceneProject* ball_scene_library_at(const BallSceneLibrary* library, size_t index) {
    return library && index < library->count ? &library->projects[index] : NULL;
}

const BallSceneProject* ball_scene_library_find(const BallSceneLibrary* library, const char* id) {
    size_t i;
    if (!library || !id) return NULL;
    for (i = 0; i < library->count; ++i) if (strcmp(library->projects[i].id, id) == 0) return &library->projects[i];
    return NULL;
}

int ball_scene_library_create(BallSceneLibrary* library,
                              const SimulationPresetDescriptor* preset,
                              const char* explicit_id,
                              BallSceneProject* out_project) {
    BallSceneProject project;
    char project_id[BALL_SCENE_ID_CAP];
    char title[BALL_SCENE_TITLE_CAP];
    char title_base[BALL_SCENE_TITLE_CAP];
    char preset_slug[96];
    long long now = (long long)time(NULL);
    unsigned int suffix = 1;
    size_t i;
    if (!library || !preset || library->count >= BALL_SCENE_LIBRARY_CAP) return 0;
    snprintf(title_base, sizeof(title_base), "%s Scene", preset->title);
    snprintf(title, sizeof(title), "%s", title_base);
    for (i = 0; i < library->count; ++i) {
        if (strncmp(library->projects[i].title, title_base, strlen(title_base)) == 0) ++suffix;
    }
    if (suffix > 1) snprintf(title, sizeof(title), "%.*s %u", (int)sizeof(title) - 16, title_base, suffix);
    if (explicit_id && explicit_id[0]) {
        if (strlen(explicit_id)>=sizeof(project_id)) return 0;
        snprintf(project_id, sizeof(project_id), "%s", explicit_id);
    } else {
        slug(preset->title, preset_slug, sizeof(preset_slug));
        suffix = 1;
        do {
            snprintf(project_id, sizeof(project_id), "scene.%s.%lld.%u", preset_slug, now, suffix++);
        } while (ball_scene_library_find(library, project_id));
    }
    if (ball_scene_library_find(library, project_id)) return 0;
    if (!ball_scene_project_init(&project, preset, project_id, title, now)) return 0;
    if (snprintf(project.project_root, sizeof(project.project_root), "%s/%s", library->root, project.id) >= (int)sizeof(project.project_root)) return 0;
    if (project.id[0] == '.' || mkdir(project.project_root, 0755) != 0) return 0;
    if (!ball_scene_project_write(&project)) {
        rmdir(project.project_root);
        return 0;
    }
    library->projects[library->count++] = project;
    qsort(library->projects, library->count, sizeof(project), compare_projects);
    if (out_project) *out_project = project;
    return 1;
}

static int update_project(BallSceneLibrary* library, const char* id, int set_favorite, int favorite) {
    BallSceneProject project;
    const BallSceneProject* stored = ball_scene_library_find(library, id);
    const long long now = (long long)time(NULL);
    if (!stored) return 0;
    if (!ball_scene_project_read(stored->project_root, &project) ||
        strcmp(project.id, stored->id) != 0) return 0;
    if (set_favorite) project.favorite = favorite != 0;
    else project.last_opened_at = now;
    project.updated_at = now;
    if (!ball_scene_project_write(&project)) return 0;
    library->projects[stored - library->projects] = project;
    qsort(library->projects, library->count, sizeof(project), compare_projects);
    return 1;
}

int ball_scene_library_set_favorite(BallSceneLibrary* library, const char* id, int favorite) {
    return update_project(library, id, 1, favorite);
}

int ball_scene_library_mark_opened(BallSceneLibrary* library, const char* id) {
    return update_project(library, id, 0, 0);
}

void ball_scene_library_print(const BallSceneLibrary* library, FILE* stream) {
    size_t i;
    if (!library || !stream) return;
    for (i = 0; i < library->count; ++i) {
        const BallSceneProject* project = &library->projects[i];
        fprintf(stream, "%s|%s|%dD|%s|favorite=%d\n", project->id, project->title,
                (int)project->dimension, project->source_preset_id, project->favorite);
    }
}
