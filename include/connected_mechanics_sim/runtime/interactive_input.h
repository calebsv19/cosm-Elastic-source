#ifndef CONNECTED_MECHANICS_SIM_RUNTIME_INTERACTIVE_INPUT_H
#define CONNECTED_MECHANICS_SIM_RUNTIME_INTERACTIVE_INPUT_H

#include <stdbool.h>

#include <SDL2/SDL.h>

#include "connected_mechanics_sim/app/app_context.h"

typedef struct ConnectedMechanicsInteractiveEventOutcome {
    bool processed;
    bool redraw_requested;
    bool close_requested;
} ConnectedMechanicsInteractiveEventOutcome;

bool connected_mechanics_sim_interactive_handle_event(
    ConnectedMechanicsAppContext *context,
    const SDL_Event *event,
    ConnectedMechanicsInteractiveEventOutcome *outcome);

#endif
