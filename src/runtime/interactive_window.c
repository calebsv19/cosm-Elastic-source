#include "connected_mechanics_sim/runtime/interactive_window.h"
#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include <math.h>

/* Cancel gestures without ending a connector drag through its commit route.
 * Draft content, accepted state, selection, camera and command owners survive. */
static void cancel_gestures(ConnectedMechanicsAppContext *c) {
    cms_ui_controls_cancel(c);
    c->workspace.pressed_control = CONNECTED_MECHANICS_WORKSPACE_CONTROL_NONE;
    c->workspace.hovered_control = CONNECTED_MECHANICS_WORKSPACE_CONTROL_NONE;
    c->workspace.dynamic_drag_active = false;
    c->workspace.dynamic_drag_mode = CONNECTED_MECHANICS_DYNAMIC_DRAG_NONE;
    c->workspace.dynamic_connection_target_index = UINT32_MAX;
    c->workspace.dynamic_fixture_scroll_drag_active = false;
    (void)connected_mechanics_sim_workspace_clear_dynamic_hover(c);
    (void)connected_mechanics_sim_workspace_clear_spring_property_interaction(c);
    connected_mechanics_sim_workspace_end_splitter_drag(c);
    connected_mechanics_sim_viewport_end_navigation(c);
}

void cms_window_event(ConnectedMechanicsAppContext *c, const SDL_Event *e) {
    if (!c || !e || e->type != SDL_WINDOWEVENT) return;
    if (kit_ui_window_event_invalidates_sdl(e)) cancel_gestures(c);
    if (e->window.event == SDL_WINDOWEVENT_FOCUS_LOST ||
        e->window.event == SDL_WINDOWEVENT_HIDDEN ||
        e->window.event == SDL_WINDOWEVENT_MINIMIZED) {
        c->interactive_window.input_suspended = true;
        SDL_StopTextInput();
    } else if (e->window.event == SDL_WINDOWEVENT_FOCUS_GAINED) {
        c->interactive_window.input_suspended = false;
        if (c->experiment_ui.draft && c->experiment_ui.focused >= 0) SDL_StartTextInput();
    }
}

bool cms_window_refresh(ConnectedMechanicsAppContext *c) {
    uint32_t changes;
    if (!c || !c->backend.window || kit_ui_window_refresh_sdl(
            &c->interactive_window.native, c->backend.window, &changes).code != CORE_OK) return false;
    KitUiWindowState *s = &c->interactive_window.native;
    if (changes) cancel_gestures(c);
    if (s->logical_width > 0 && s->logical_height > 0 &&
        s->drawable_width > 0 && s->drawable_height > 0) {
        double sx = (double)s->drawable_width / s->logical_width;
        double sy = (double)s->drawable_height / s->logical_height;
        double scale = sx > sy ? sx : sy;
        c->viewport_width = (uint32_t)s->logical_width;
        c->viewport_height = (uint32_t)s->logical_height;
        if (fabs(c->viewport.device_scale - scale) > .001 &&
            !connected_mechanics_sim_viewport_set_device_scale(c, scale)) return false;
    }
    return true;
}

static int capture(void *user, const char *path) {
    ConnectedMechanicsAppContext *c = user;
    return vk_renderer_request_capture(&c->backend.renderer, path) == VK_SUCCESS;
}
int cms_window_proof_tick(ConnectedMechanicsAppContext *c) {
    CmsInteractiveWindow *s = &c->interactive_window;
    if (!s->proof_initialized) {
        kit_ui_window_probe_init_sdl(&s->proof, "cms");
        s->proof_initialized = true;
    }
    return kit_ui_window_probe_tick_sdl(&s->proof, c->backend.window,
        s->presented_frames, capture, c);
}
