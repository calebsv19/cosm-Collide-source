#include "app/app_session_control.h"
#include "app/app_simulation_menu_layout.h"
#include "app/app_simulation_menu_model.h"
#include "app/app_simulation_menu_search.h"
#include "app/app_simulation_menu_style.h"
#include "render/ball_bounce_sim_viewport.h"
#include "render/ball_bounce_sim_render3d.h"

#include <stdio.h>
#include <string.h>

static int expect(int condition, const char* message) {
    if (!condition) {
        fprintf(stderr, "app_session_menu_contract failed: %s\n", message);
        return 0;
    }
    return 1;
}

int main(void) {
    SimulationMenuState state;
    SimulationMenuStyle style;
    SimulationMenuFontSpec display_font;
    SimulationMenuFontSpec body_font;
    SimulationMenuLayout compact_layout;
    SimulationMenuLayout expanded_layout;
    BallSceneLibrary scene_library = {0};
    SimulationMenuItem scene_item;
    BallBounceSimViewportFit wide_fit;
    BallBounceSimViewportFit tall_fit;
    BallRender3DViewSummary view3d = {
        .room_min_m = {-2.0, 0.0, -2.0},
        .room_max_m = {2.0, 3.0, 2.0},
        .axis_x_screen_x = 0.8660254037844386,
        .axis_x_screen_y = 0.5,
        .axis_y_screen_x = 0.0,
        .axis_y_screen_y = -1.0,
        .axis_z_screen_x = -0.8660254037844386,
        .axis_z_screen_y = 0.5,
    };
    const SimulationPresetDescriptor* preset;
    char* query;

    simulation_menu_state_init(&state);
    simulation_menu_layout_compute(520, 360, &compact_layout);
    simulation_menu_layout_compute(1100, 760, &expanded_layout);
    if (!expect(compact_layout.list.w > 0 && compact_layout.list.h > 0,
                "minimum menu retains a usable list")) return 1;
    if (!expect(expanded_layout.list.w > compact_layout.list.w &&
                expanded_layout.list.h > compact_layout.list.h,
                "menu list consumes newly available resize space")) return 1;
    if (!expect(expanded_layout.search.x + expanded_layout.search.w ==
                expanded_layout.width - expanded_layout.margin,
                "search remains aligned to the resized right edge")) return 1;
    if (!expect(ball_bounce_sim_viewport_fit(1400, 600, 80, 10.0, 5.0, &wide_fit),
                "wide simulation viewport fits")) return 1;
    if (!expect(ball_bounce_sim_viewport_fit(600, 1000, 80, 10.0, 5.0, &tall_fit),
                "tall simulation viewport fits")) return 1;
    if (!expect(wide_fit.room.w * 5 == wide_fit.room.h * 10,
                "wide resize preserves world aspect")) return 1;
    if (!expect(tall_fit.room.w * 5 == tall_fit.room.h * 10,
                "tall resize preserves world aspect")) return 1;
    if (!expect(wide_fit.room.x > 0 && tall_fit.room.y > 0,
                "fit policy centers letterbox space on the unconstrained axis")) return 1;
    if (!expect(ball_render3d_view_summary_resize(&view3d, 1440, 720),
                "3D projection resizes into a wide viewport")) return 1;
    if (!expect(view3d.screen_center_px.x_px == 720 && view3d.screen_center_px.y_px == 360,
                "3D resize recenters the world projection")) return 1;
    if (!expect(view3d.projected_min_x_px >= 0 && view3d.projected_max_x_px <= 1440 &&
                view3d.projected_min_y_px >= 0 && view3d.projected_max_y_px <= 720,
                "3D world bounds remain fitted after resize")) return 1;
    if (!expect(state.section == SIMULATION_MENU_2D, "session starts in the compact 2D picker")) return 1;
    if (!expect(!simulation_menu_search_append(&state, "ignored") && simulation_menu_query(&state)[0] == '\0',
                "typing is ignored until search has focus")) return 1;
    simulation_menu_search_set_focused(&state, 1);
    if (!expect(simulation_menu_search_append(&state, "room") && strcmp(simulation_menu_query(&state), "room") == 0,
                "focused preset search accepts typing")) return 1;
    if (!expect(simulation_menu_search_backspace(&state) && strcmp(simulation_menu_query(&state), "roo") == 0,
                "focused search owns backspace editing")) return 1;
    simulation_menu_query_mutable(&state)[0] = '\0';
    simulation_menu_search_set_focused(&state, 0);
    if (!expect(simulation_menu_visible_count(&state) == 2, "2D section contains two curated presets")) return 1;
    preset = simulation_menu_visible_at(&state, 0);
    if (!expect(preset && preset->dimension == SIMULATION_DIMENSION_2D, "2D section only exposes 2D presets")) return 1;
    simulation_menu_set_selected(&state, 1);
    simulation_menu_set_scroll_offset(&state, 18);

    simulation_menu_set_section(&state, SIMULATION_MENU_3D);
    if (!expect(simulation_menu_visible_count(&state) == 25, "3D picker contains the audited native Z-up catalog")) return 1;
    query = simulation_menu_query_mutable(&state);
    snprintf(query, sizeof(state.query[0]), "%s", "generated compound");
    if (!expect(simulation_menu_visible_count(&state) == 0, "retired Phase 41 generated playback routes are absent")) return 1;
    snprintf(query, sizeof(state.query[0]), "%s", "seeded compound room");
    if (!expect(simulation_menu_visible_count(&state) == 0, "retired pre-Z-up seeded room is absent")) return 1;
    snprintf(query, sizeof(state.query[0]), "%s", "compound gravity room");
    if (!expect(simulation_menu_visible_count(&state) == 1 &&
                strcmp(simulation_menu_visible_at(&state, 0)->launch_target,
                       "seeded_compound_gravity_room_z_up_v2") == 0,
                "gravity search resolves the active native Z-up route")) return 1;
    snprintf(query, sizeof(state.query[0]), "%s", "twin wrench");
    if (!expect(simulation_menu_visible_count(&state) == 1, "mode-local search filters presets")) return 1;
    if (!expect(strstr(simulation_menu_visible_at(&state, 0)->id, "twin-wrench") != NULL, "search resolves stable native wrench identity")) return 1;
    simulation_menu_set_section(&state, SIMULATION_MENU_2D);
    if (!expect(simulation_menu_selected(&state) == 1, "2D selection survives mode switching")) return 1;
    if (!expect(simulation_menu_scroll_offset(&state) == 18, "2D scroll survives mode switching")) return 1;
    if (!expect(simulation_menu_query(&state)[0] == '\0', "search is retained independently per mode")) return 1;
    simulation_menu_set_section(&state, SIMULATION_MENU_3D);
    if (!expect(strcmp(simulation_menu_query(&state), "twin wrench") == 0, "3D search survives mode switching")) return 1;
    snprintf(scene_library.projects[0].id, sizeof(scene_library.projects[0].id), "%s", "scene.contract.menu.v1");
    snprintf(scene_library.projects[0].title, sizeof(scene_library.projects[0].title), "%s", "Menu Contract Scene");
    snprintf(scene_library.projects[0].source_preset_id, sizeof(scene_library.projects[0].source_preset_id), "%s",
             "curated.2d.balanced-room.v1");
    scene_library.projects[0].dimension = SIMULATION_DIMENSION_2D;
    scene_library.projects[0].favorite = 1;
    scene_library.count = 1;
    simulation_menu_bind_scene_library(&state, &scene_library);
    simulation_menu_set_section(&state, SIMULATION_MENU_SCENES);
    simulation_menu_search_set_focused(&state, 1);
    if (!expect(simulation_menu_search_append(&state, "Menu Contract") && simulation_menu_visible_count(&state) == 1,
                "focused scene search uses the same edit flow")) return 1;
    simulation_menu_search_set_focused(&state, 0);
    if (!expect(simulation_menu_visible_count(&state) == 1, "Scenes section exposes retained projects")) return 1;
    if (!expect(simulation_menu_visible_item_at(&state, 0, &scene_item) &&
                scene_item.kind == SIMULATION_MENU_ITEM_SCENE && scene_item.favorite &&
                strcmp(scene_item.id, "scene.contract.menu.v1") == 0,
                "scene rows retain stable identity and favorite state")) return 1;
    if (!expect(strcmp(simulation_menu_section_name(SIMULATION_MENU_SCENES), "Scenes") == 0,
                "third picker mode has a concise label")) return 1;

    if (!expect(simulation_menu_style_init(&style), "menu style resolves shared theme and font presets")) return 1;
    if (!expect(style.theme.id == CORE_THEME_PRESET_MAP_FORGE_DEFAULT, "menu uses the shared blue workbench theme")) return 1;
    if (!expect(style.fonts.id == CORE_FONT_PRESET_IDE, "menu uses the shared readable UI font roles")) return 1;
    if (!expect(simulation_menu_style_font(&style, SIMULATION_MENU_FONT_DISPLAY, &display_font), "display font resolves")) return 1;
    if (!expect(simulation_menu_style_font(&style, SIMULATION_MENU_FONT_BODY, &body_font), "body font resolves")) return 1;
    if (!expect(display_font.role.weight == CORE_FONT_WEIGHT_BOLD && display_font.point_size > body_font.point_size,
                "display hierarchy is derived from shared font roles and tiers")) return 1;
    if (!expect(simulation_menu_style_color(&style, SIMULATION_MENU_COLOR_MODE_2D).g >
                simulation_menu_style_color(&style, SIMULATION_MENU_COLOR_MODE_2D).r,
                "2D workspace uses the shared success semantic")) return 1;

    ball_bounce_sim_app_session_set_hosted(0);
    ball_bounce_sim_app_session_record_escape();
    if (!expect(!ball_bounce_sim_app_session_consume_return_request(), "direct-open Escape does not request menu")) return 1;
    ball_bounce_sim_app_session_set_hosted(1);
    ball_bounce_sim_app_session_record_escape();
    if (!expect(ball_bounce_sim_app_session_consume_return_request(), "hosted Escape requests menu return")) return 1;
    if (!expect(!ball_bounce_sim_app_session_consume_return_request(), "menu return request is consumed once")) return 1;

    puts("app_session_menu_contract: ok");
    return 0;
}
