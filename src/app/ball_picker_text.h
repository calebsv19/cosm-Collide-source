#ifndef BALL_PICKER_TEXT_H
#define BALL_PICKER_TEXT_H
#include "app/app_simulation_menu_style.h"
#include "app/ball_shared_ui.h"
int ball_picker_text_event(BallMenuControls *, SimulationMenuState *, const SDL_Event *);
void ball_picker_text_draw(BallMenuControls *, SimulationMenuState *, SDL_Window *, SDL_Renderer *,
                           TTF_Font *, float, const SimulationMenuStyle *, SDL_Rect);
void ball_picker_text_hit(BallMenuControls *, SimulationMenuState *, TTF_Font *, float, SDL_Rect,
                          int, int, int);
#endif
