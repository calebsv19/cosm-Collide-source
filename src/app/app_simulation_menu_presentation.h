#ifndef APP_SIMULATION_MENU_PRESENTATION_H
#define APP_SIMULATION_MENU_PRESENTATION_H

#include "app/app_presentation.h"

typedef BallBounceSimAppPresentation SimulationMenuPresentation;

uint32_t simulation_menu_presentation_window_flags(void);
uint32_t simulation_menu_presentation_sdl_fallback_window_flags(void);
int simulation_menu_presentation_init(
    SimulationMenuPresentation *presentation,
    SDL_Window *window);
int simulation_menu_presentation_init_sdl_fallback(
    SimulationMenuPresentation *presentation,
    SDL_Window *window);
void simulation_menu_presentation_destroy(
    SimulationMenuPresentation *presentation);
int simulation_menu_presentation_sync(
    SimulationMenuPresentation *presentation);
SDL_Renderer *simulation_menu_presentation_canvas(
    SimulationMenuPresentation *presentation);
float simulation_menu_presentation_backing_scale(
    const SimulationMenuPresentation *presentation);
int simulation_menu_presentation_present(
    SimulationMenuPresentation *presentation);
int simulation_menu_presentation_request_capture(
    SimulationMenuPresentation *presentation,
    const char *output_path);
int simulation_menu_presentation_verify_vulkan(
    const SimulationMenuPresentation *presentation,
    const char *stage);
BallBounceSimRendererBackendKind simulation_menu_presentation_backend_kind(
    const SimulationMenuPresentation *presentation);

#endif
