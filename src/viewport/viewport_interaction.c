#include "connected_mechanics_sim/viewport/viewport.h"

#include <math.h>

bool connected_mechanics_sim_viewport_begin_navigation(
    ConnectedMechanicsAppContext *context,
    double screen_x,
    double screen_y,
    bool orbit) {
    ConnectedMechanicsViewportState *viewport;
    if (context == NULL || !context->viewport.initialized ||
        !isfinite(screen_x) || !isfinite(screen_y)) {
        return false;
    }
    viewport = &context->viewport;
    viewport->drag_x = screen_x;
    viewport->drag_y = screen_y;
    viewport->drag_orbit = orbit;
    viewport->drag_active = true;
    return true;
}

bool connected_mechanics_sim_viewport_update_navigation(
    ConnectedMechanicsAppContext *context,
    double screen_x,
    double screen_y) {
    ConnectedMechanicsViewportState *viewport;
    double delta_x;
    double delta_y;
    bool applied;
    if (context == NULL || !context->viewport.initialized ||
        !isfinite(screen_x) || !isfinite(screen_y)) {
        return false;
    }
    viewport = &context->viewport;
    if (!viewport->drag_active) {
        return true;
    }
    delta_x = screen_x - viewport->drag_x;
    delta_y = screen_y - viewport->drag_y;
    viewport->drag_x = screen_x;
    viewport->drag_y = screen_y;
    if (viewport->drag_orbit) {
        applied = connected_mechanics_sim_viewport_orbit(
            context, -delta_x * 0.008, -delta_y * 0.008);
    } else {
        applied = connected_mechanics_sim_viewport_pan(
            context, delta_x, delta_y);
    }
    return applied;
}

void connected_mechanics_sim_viewport_end_navigation(
    ConnectedMechanicsAppContext *context) {
    if (context != NULL && context->viewport.initialized) {
        context->viewport.drag_active = false;
    }
}
