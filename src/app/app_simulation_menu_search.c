#include "app/app_simulation_menu_search.h"

#include <string.h>

int simulation_menu_search_focused(const SimulationMenuState* state) {
    return state && state->search_focused;
}

void simulation_menu_search_set_focused(SimulationMenuState* state, int focused) {
    if (state) state->search_focused = focused != 0;
}

int simulation_menu_search_append(SimulationMenuState* state, const char* text) {
    char* query;
    size_t current, added;
    if (!simulation_menu_search_focused(state) || !text || !text[0]) return 0;
    query = simulation_menu_query_mutable(state);
    current = strlen(query);
    added = strlen(text);
    if (current + added >= sizeof(state->query[0])) return 0;
    memcpy(query + current, text, added + 1);
    simulation_menu_set_selected(state, 0);
    simulation_menu_set_scroll_offset(state, 0);
    return 1;
}

int simulation_menu_search_backspace(SimulationMenuState* state) {
    char* query;
    size_t length;
    if (!simulation_menu_search_focused(state)) return 0;
    query = simulation_menu_query_mutable(state);
    length = strlen(query);
    if (!length) return 0;
    query[length - 1] = '\0';
    simulation_menu_set_selected(state, 0);
    simulation_menu_set_scroll_offset(state, 0);
    return 1;
}
