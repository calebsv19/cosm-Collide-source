#include "app/app_simulation_menu_presentation.h"

uint32_t simulation_menu_presentation_window_flags(void) {
    return ball_bounce_sim_app_presentation_window_flags();
}

uint32_t simulation_menu_presentation_sdl_fallback_window_flags(void) {
    return ball_bounce_sim_app_presentation_sdl_fallback_window_flags();
}

int simulation_menu_presentation_init(
    SimulationMenuPresentation *presentation,
    SDL_Window *window) {
    return ball_bounce_sim_app_presentation_init(
        presentation, window,
        BALL_BOUNCE_SIM_PRESENTATION_LOGICAL_COORDINATES);
}

int simulation_menu_presentation_init_sdl_fallback(
    SimulationMenuPresentation *presentation,
    SDL_Window *window) {
    return ball_bounce_sim_app_presentation_init_sdl_fallback(
        presentation, window,
        BALL_BOUNCE_SIM_PRESENTATION_LOGICAL_COORDINATES);
}

void simulation_menu_presentation_destroy(
    SimulationMenuPresentation *presentation) {
    ball_bounce_sim_app_presentation_destroy(presentation);
}

int simulation_menu_presentation_sync(
    SimulationMenuPresentation *presentation) {
    return ball_bounce_sim_app_presentation_sync(presentation);
}

SDL_Renderer *simulation_menu_presentation_canvas(
    SimulationMenuPresentation *presentation) {
    return ball_bounce_sim_app_presentation_canvas(presentation);
}

float simulation_menu_presentation_backing_scale(
    const SimulationMenuPresentation *presentation) {
    return ball_bounce_sim_app_presentation_backing_scale(presentation);
}

int simulation_menu_presentation_present(
    SimulationMenuPresentation *presentation) {
    return ball_bounce_sim_app_presentation_present(presentation);
}

int simulation_menu_presentation_request_capture(
    SimulationMenuPresentation *presentation,
    const char *output_path) {
    return ball_bounce_sim_app_presentation_request_capture(
        presentation, output_path);
}

int simulation_menu_presentation_verify_vulkan(
    const SimulationMenuPresentation *presentation,
    const char *stage) {
    return ball_bounce_sim_app_presentation_verify_vulkan(
        presentation, stage);
}

BallBounceSimRendererBackendKind simulation_menu_presentation_backend_kind(
    const SimulationMenuPresentation *presentation) {
    return ball_bounce_sim_app_presentation_backend_kind(presentation);
}
