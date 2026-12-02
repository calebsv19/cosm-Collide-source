#include "app/app_simulation_menu_model.h"

#include <ctype.h>
#include <string.h>

static int contains_ci(const char* text, const char* query) {
    size_t i, j, length;
    if (!query || !query[0]) return 1;
    if (!text) return 0;
    length = strlen(query);
    for (i = 0; text[i]; ++i) {
        for (j = 0; j < length && text[i + j] &&
             tolower((unsigned char)text[i + j]) == tolower((unsigned char)query[j]); ++j) {}
        if (j == length) return 1;
    }
    return 0;
}

static int matches(const SimulationPresetDescriptor* preset, const SimulationMenuState* state) {
    int section_matches;
    const char* query;
    if (!preset || !state) return 0;
    query = simulation_menu_query(state);
    section_matches = (state->section == SIMULATION_MENU_2D && preset->dimension == SIMULATION_DIMENSION_2D) ||
                      (state->section == SIMULATION_MENU_3D && preset->dimension == SIMULATION_DIMENSION_3D);
    return section_matches &&
        (contains_ci(preset->title, query) || contains_ci(preset->category, query) ||
         contains_ci(preset->description, query) || contains_ci(preset->id, query));
}

static int scene_matches(const BallSceneProject* scene, const SimulationMenuState* state) {
    const char* query;
    const SimulationPresetDescriptor* preset;
    if (!scene || !state || state->section != SIMULATION_MENU_SCENES) return 0;
    query = simulation_menu_query(state);
    preset = simulation_catalog_find(scene->source_preset_id);
    return contains_ci(scene->title, query) || contains_ci(scene->id, query) ||
           contains_ci(scene->source_preset_id, query) || (preset && contains_ci(preset->title, query));
}

void simulation_menu_state_init(SimulationMenuState* state) {
    if (!state) return;
    memset(state, 0, sizeof(*state));
    state->section = SIMULATION_MENU_2D;
}

void simulation_menu_bind_scene_library(SimulationMenuState* state, BallSceneLibrary* library) {
    if (state) state->scene_library = library;
}

void simulation_menu_set_section(SimulationMenuState* state, SimulationMenuSection section) {
    if (!state || section < SIMULATION_MENU_2D || section >= SIMULATION_MENU_SECTION_COUNT) return;
    state->section = section;
}

size_t simulation_menu_selected(const SimulationMenuState* state) {
    return state ? state->selected[state->section] : 0;
}

void simulation_menu_set_selected(SimulationMenuState* state, size_t selected) {
    if (!state) return;
    state->selected[state->section] = selected;
}

int simulation_menu_scroll_offset(const SimulationMenuState* state) {
    return state ? state->scroll_offset[state->section] : 0;
}

void simulation_menu_set_scroll_offset(SimulationMenuState* state, int scroll_offset) {
    if (!state) return;
    state->scroll_offset[state->section] = scroll_offset > 0 ? scroll_offset : 0;
}

const char* simulation_menu_query(const SimulationMenuState* state) {
    return state ? state->query[state->section] : "";
}

char* simulation_menu_query_mutable(SimulationMenuState* state) {
    return state ? state->query[state->section] : NULL;
}

size_t simulation_menu_visible_count(const SimulationMenuState* state) {
    size_t i, count = 0;
    if (!state) return 0;
    if (state->section == SIMULATION_MENU_SCENES) {
        if (!state->scene_library) return 0;
        for (i = 0; i < state->scene_library->count; ++i)
            if (scene_matches(ball_scene_library_at(state->scene_library, i), state)) ++count;
        return count;
    }
    for (i = 0; i < simulation_catalog_count(); ++i)
        if (matches(simulation_catalog_at(i), state)) ++count;
    return count;
}

const SimulationPresetDescriptor* simulation_menu_visible_at(const SimulationMenuState* state, size_t index) {
    size_t i, found = 0;
    for (i = 0; i < simulation_catalog_count(); ++i) {
        const SimulationPresetDescriptor* preset = simulation_catalog_at(i);
        if (matches(preset, state) && found++ == index) return preset;
    }
    return NULL;
}

int simulation_menu_visible_item_at(const SimulationMenuState* state, size_t index, SimulationMenuItem* out_item) {
    size_t i;
    size_t found = 0;
    if (!state || !out_item) return 0;
    memset(out_item, 0, sizeof(*out_item));
    if (state->section == SIMULATION_MENU_SCENES) {
        if (!state->scene_library) return 0;
        for (i = 0; i < state->scene_library->count; ++i) {
            const BallSceneProject* scene = ball_scene_library_at(state->scene_library, i);
            const SimulationPresetDescriptor* preset;
            if (!scene_matches(scene, state) || found++ != index) continue;
            preset = simulation_catalog_find(scene->source_preset_id);
            out_item->kind = SIMULATION_MENU_ITEM_SCENE;
            out_item->id = scene->id;
            out_item->title = scene->title;
            out_item->description = preset ? preset->description : "Saved simulation scene.";
            out_item->category = scene->favorite ? "Favorites" : "Recent";
            out_item->dimension = scene->dimension;
            out_item->favorite = scene->favorite;
            out_item->preset = preset;
            out_item->scene = scene;
            return 1;
        }
        return 0;
    }
    {
        const SimulationPresetDescriptor* preset = simulation_menu_visible_at(state, index);
        if (!preset) return 0;
        out_item->kind = SIMULATION_MENU_ITEM_PRESET;
        out_item->id = preset->id;
        out_item->title = preset->title;
        out_item->description = preset->description;
        out_item->category = preset->category;
        out_item->dimension = preset->dimension;
        out_item->preset = preset;
        return 1;
    }
}

const char* simulation_menu_section_name(SimulationMenuSection section) {
    static const char* names[] = {"2D", "3D", "Scenes"};
    return section >= SIMULATION_MENU_2D && section < SIMULATION_MENU_SECTION_COUNT ? names[section] : "Unknown";
}
