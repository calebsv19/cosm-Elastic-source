#include "connected_mechanics_sim/review/review.h"
#include "connected_mechanics_sim/project/project_quit.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/workspace/workspace_mixed_editor.h"
#include "connected_mechanics_sim/project/project_dialog.h"
#include "connected_mechanics_sim/workspace/workspace_deformable_editor.h"
#include "connected_mechanics_sim/runtime/interactive_input.h"

#include "connected_mechanics_sim/input/input.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/ui/workspace_visual.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "connected_mechanics_sim/workspace/workspace_experiment.h"

#include <stdio.h>
#include <string.h>

static bool point_in_rect(CorePaneRect rect, float x, float y) {
    return x >= rect.x && y >= rect.y &&
           x < rect.x + rect.width && y < rect.y + rect.height;
}

static ConnectedMechanicsInputTarget target_at(
    const ConnectedMechanicsAppContext *context,
    float x,
    float y) {
    const CorePaneLeafRect *pane;
    pane = connected_mechanics_sim_workspace_pane(
        context,
        CONNECTED_MECHANICS_PANE_CENTER);
    if (pane != NULL && point_in_rect(pane->rect, x, y)) {
        return CONNECTED_MECHANICS_INPUT_TARGET_VIEWPORT;
    }
    pane = connected_mechanics_sim_workspace_pane(
        context,
        CONNECTED_MECHANICS_PANE_RIGHT);
    if (pane != NULL && point_in_rect(pane->rect, x, y)) {
        return CONNECTED_MECHANICS_INPUT_TARGET_INSPECTOR;
    }
    pane = connected_mechanics_sim_workspace_pane(
        context,
        CONNECTED_MECHANICS_PANE_BOTTOM);
    if (pane != NULL && point_in_rect(pane->rect, x, y)) {
        return CONNECTED_MECHANICS_INPUT_TARGET_TIMELINE;
    }
    return CONNECTED_MECHANICS_INPUT_TARGET_NONE;
}

static bool route_raw(
    ConnectedMechanicsAppContext *context,
    const ConnectedMechanicsRawInput *raw,
    ConnectedMechanicsInputRoute *out_route) {
    const ConnectedMechanicsRouteOutcome *outcome;
    connected_mechanics_sim_input_begin_frame(context);
    if (!connected_mechanics_sim_input_intake(context, raw) ||
        !connected_mechanics_sim_input_process(context) ||
        context->input.outcome_count != 1u) {
        return false;
    }
    outcome = &context->input.outcomes[0];
    if (out_route != NULL) {
        *out_route = outcome->route;
    }
    return outcome->consumed;
}

static bool route_trigger(
    ConnectedMechanicsAppContext *context,
    const char *trigger) {
    ConnectedMechanicsRawInput raw;
    int written;
    memset(&raw, 0, sizeof(raw));
    raw.kind = CONNECTED_MECHANICS_INPUT_KEY;
    written = snprintf(raw.trigger, sizeof(raw.trigger), "%s", trigger);
    if (written < 0 || (size_t)written >= sizeof(raw.trigger)) {
        return false;
    }
    return route_raw(context, &raw, NULL);
}

static bool splitter_at(
    const ConnectedMechanicsAppContext *context,
    float x,
    float y) {
    CorePaneSplitterHit hit;
    return context != NULL &&
           core_pane_hit_test_splitter_hits(
               context->workspace.splitter_hits,
               context->workspace.splitter_count,
               x,
               y,
               &hit);
}

static bool route_pointer(
    ConnectedMechanicsAppContext *context,
    float x,
    float y,
    bool over_splitter,
    ConnectedMechanicsInputRoute *out_route) {
    ConnectedMechanicsRawInput raw;
    memset(&raw, 0, sizeof(raw));
    raw.kind = CONNECTED_MECHANICS_INPUT_POINTER_PRIMARY;
    raw.focused_target = target_at(context, x, y);
    raw.pointer_over_splitter = over_splitter;
    return route_raw(context, &raw, out_route);
}

static bool set_toolbar_hover(
    ConnectedMechanicsAppContext *context,
    float x,
    float y) {
    const CorePaneLeafRect *top = connected_mechanics_sim_workspace_pane(
        context, CONNECTED_MECHANICS_PANE_TOP);
    ConnectedMechanicsWorkspaceControl control =
        CONNECTED_MECHANICS_WORKSPACE_CONTROL_NONE;
    if (top != NULL) {
        (void)connected_mechanics_sim_ui_hit_test_control(top, x, y, &control);
    }
    if (context->workspace.hovered_control == control) {
        return false;
    }
    context->workspace.hovered_control = control;
    return true;
}

static bool clear_toolbar_press(ConnectedMechanicsAppContext *context) {
    if (context->workspace.pressed_control ==
        CONNECTED_MECHANICS_WORKSPACE_CONTROL_NONE) {
        return false;
    }
    context->workspace.pressed_control = CONNECTED_MECHANICS_WORKSPACE_CONTROL_NONE;
    return true;
}

static bool handle_pointer_motion(
    ConnectedMechanicsAppContext *context,
    float x,
    float y,
    ConnectedMechanicsInteractiveEventOutcome *outcome) {
    bool dragging = context->workspace.splitter.drag_active != 0;
    bool over_splitter = dragging || splitter_at(context, x, y);
    bool was_hovered = context->workspace.splitter.hover_active != 0;
    ConnectedMechanicsInputRoute route = CONNECTED_MECHANICS_ROUTE_NONE;
    const CorePaneLeafRect *center;

    if (context->workspace.dynamic_fixture_scroll_drag_active) {
        if (!connected_mechanics_sim_workspace_update_dynamic_fixture_scroll_drag(context, y)) {
            return false;
        }
        outcome->redraw_requested = true;
        return true;
    }

    if (context->workspace.dynamic_dragged_spring_property !=
        CONNECTED_MECHANICS_SPRING_PROPERTY_NONE) {
        (void)connected_mechanics_sim_workspace_clear_dynamic_hover(context);
        (void)set_toolbar_hover(context, x, y);
        if (!connected_mechanics_sim_workspace_update_spring_property_drag(context, x, y)) {
            return false;
        }
        outcome->redraw_requested = true;
        return true;
    }
    if (context->workspace.dynamic_drag_active) {
        (void)connected_mechanics_sim_workspace_clear_dynamic_hover(context);
        (void)connected_mechanics_sim_workspace_clear_spring_property_interaction(context);
        (void)set_toolbar_hover(context, x, y);
        if (!connected_mechanics_sim_workspace_update_dynamic_drag(context, x, y)) {
            return false;
        }
        outcome->redraw_requested = true;
        return true;
    }
    if (context->viewport.drag_active) {
        (void)connected_mechanics_sim_workspace_clear_dynamic_hover(context);
        (void)connected_mechanics_sim_workspace_clear_spring_property_interaction(context);
        (void)set_toolbar_hover(context, x, y);
        if (!connected_mechanics_sim_viewport_update_navigation(
                context, (double)x, (double)y)) {
            return false;
        }
        outcome->redraw_requested = true;
        return true;
    }
    if (!route_pointer(context, x, y, over_splitter, &route)) {
        return false;
    }
    if (dragging) {
        (void)connected_mechanics_sim_workspace_clear_dynamic_hover(context);
        (void)connected_mechanics_sim_workspace_clear_spring_property_interaction(context);
        (void)set_toolbar_hover(context, x, y);
        if (route != CONNECTED_MECHANICS_ROUTE_SPLITTER ||
            !connected_mechanics_sim_workspace_update_splitter_drag(
                context,
                x,
                y)) {
            return false;
        }
        outcome->redraw_requested = true;
        return true;
    }
    (void)connected_mechanics_sim_workspace_hover_splitter(context, x, y);
    if (was_hovered != (context->workspace.splitter.hover_active != 0)) {
        outcome->redraw_requested = true;
    }
    if (set_toolbar_hover(context, x, y)) {
        outcome->redraw_requested = true;
    }
    {
        ConnectedMechanicsSpringPropertyCandidate candidate;
        if (route == CONNECTED_MECHANICS_ROUTE_FOCUSED &&
            connected_mechanics_sim_workspace_spring_property_candidate_at(
                context, x, y, &candidate)) {
            (void)connected_mechanics_sim_workspace_clear_dynamic_hover(context);
            if (connected_mechanics_sim_workspace_set_spring_property_hover(
                    context, candidate.property)) {
                outcome->redraw_requested = true;
            }
            return true;
        }
        if (connected_mechanics_sim_workspace_clear_spring_property_interaction(context)) {
            outcome->redraw_requested = true;
        }
    }
    center = connected_mechanics_sim_workspace_pane(
        context,
        CONNECTED_MECHANICS_PANE_CENTER);
    if (route == CONNECTED_MECHANICS_ROUTE_FOCUSED &&
        center != NULL &&
        point_in_rect(center->rect, x, y)) {
        (void)connected_mechanics_sim_viewport_pick(
            context,
            center,
            (double)x,
            (double)y,
            false);
        if (context->dynamic_published) {
            ConnectedMechanicsDynamicHit hit;
            if (!connected_mechanics_sim_workspace_dynamic_hit_at(context, x, y, &hit)) {
                return false;
            }
            if (connected_mechanics_sim_workspace_set_dynamic_hover(context, hit)) {
                outcome->redraw_requested = true;
            }
        } else if (connected_mechanics_sim_workspace_clear_dynamic_hover(context)) {
            outcome->redraw_requested = true;
        }
        outcome->redraw_requested = true;
        return true;
    }
    if (connected_mechanics_sim_workspace_clear_dynamic_hover(context)) {
        outcome->redraw_requested = true;
    }
    if (route == CONNECTED_MECHANICS_ROUTE_FOCUSED &&
        connected_mechanics_sim_workspace_select_experiment_at(context, x, y)) {
        outcome->redraw_requested = true;
    }
    return true;
}

static bool handle_viewport_navigation_begin(
    ConnectedMechanicsAppContext *context,
    float x,
    float y,
    bool orbit,
    ConnectedMechanicsInteractiveEventOutcome *outcome) {
    const CorePaneLeafRect *center;
    if (splitter_at(context, x, y)) {
        return true;
    }
    center = connected_mechanics_sim_workspace_pane(
        context, CONNECTED_MECHANICS_PANE_CENTER);
    if (center == NULL || !point_in_rect(center->rect, x, y)) {
        return true;
    }
    if (!connected_mechanics_sim_viewport_begin_navigation(
            context, (double)x, (double)y, orbit && context->viewport.inspection_3d_active)) {
        return false;
    }
    outcome->redraw_requested = true;
    return true;
}

static bool handle_pointer_down(
    ConnectedMechanicsAppContext *context,
    float x,
    float y,
    ConnectedMechanicsInteractiveEventOutcome *outcome) {
    bool over_splitter = splitter_at(context, x, y);
    ConnectedMechanicsInputRoute route = CONNECTED_MECHANICS_ROUTE_NONE;
    const CorePaneLeafRect *center;

    if (!route_pointer(context, x, y, over_splitter, &route)) {
        return false;
    }
    (void)connected_mechanics_sim_workspace_clear_dynamic_hover(context);
    (void)connected_mechanics_sim_workspace_clear_spring_property_interaction(context);
    (void)clear_toolbar_press(context);
    (void)set_toolbar_hover(context, x, y);
    if (route == CONNECTED_MECHANICS_ROUTE_SPLITTER) {
        if (!connected_mechanics_sim_workspace_begin_splitter_drag(
                context,
                x,
                y)) {
            return false;
        }
        outcome->redraw_requested = true;
        return true;
    }
    if(route == CONNECTED_MECHANICS_ROUTE_FOCUSED && cms_experiment_pointer(context,x,y)) {
        if(context->experiment_ui.draft && context->experiment_ui.focused>=0)SDL_StartTextInput();else SDL_StopTextInput();
        outcome->redraw_requested=true;return true;
    }
    if (route == CONNECTED_MECHANICS_ROUTE_FOCUSED &&
        (connected_mechanics_sim_mixed_property_pointer(context, x, y) ||
         connected_mechanics_sim_deformable_property_pointer(context, x, y))) {
        outcome->redraw_requested = true;
        return true;
    }
    if (route == CONNECTED_MECHANICS_ROUTE_FOCUSED &&
        connected_mechanics_sim_workspace_rigid_property_pointer(context, x, y)) {
        outcome->redraw_requested = true;
        return true;
    }
    if (route == CONNECTED_MECHANICS_ROUTE_FOCUSED &&
        connected_mechanics_sim_workspace_begin_spring_property_drag(context, x, y)) {
        outcome->redraw_requested = true;
        return true;
    }
    if (cms_ui_scrollbar_strip(context, x, y) && connected_mechanics_sim_workspace_select_dynamic_fixture_at(context, x, y)) {
        outcome->redraw_requested = true;
        return true;
    }
    center = connected_mechanics_sim_workspace_pane(
        context,
        CONNECTED_MECHANICS_PANE_CENTER);
    if (route == CONNECTED_MECHANICS_ROUTE_FOCUSED &&
        center != NULL &&
        point_in_rect(center->rect, x, y)) {
        if (context->dynamic_published) {
            ConnectedMechanicsDynamicHit hit;
            if (!connected_mechanics_sim_workspace_dynamic_hit_at(context, x, y, &hit)) {
                return false;
            }
            if (connected_mechanics_sim_workspace_consume_dynamic_hit(context, hit, x, y)) {
                outcome->redraw_requested = true;
                return true;
            }
            if (!context->viewport.inspection_3d_active &&
                !connected_mechanics_sim_viewport_begin_navigation(
                    context, (double)x, (double)y, false)) {
                return false;
            }
        }
        /* The M1 picker owns only the static comparison scene.  Once a
         * dynamic assembly is published, misses are harmless dynamic-space
         * clicks, not a request to select hidden reference geometry. */
        if (context->dynamic_published) {
            outcome->redraw_requested = true;
            return true;
        }
        if (!connected_mechanics_sim_viewport_pick(
                context,
                center,
                (double)x,
                (double)y,
                true)) {
            return false;
        }
        if (!context->viewport.inspection_3d_active &&
            context->viewport.hovered_key == 0u &&
            !connected_mechanics_sim_viewport_begin_navigation(
                context, (double)x, (double)y, false)) {
            return false;
        }
        outcome->redraw_requested = true;
    }
    return true;
}

static bool handle_wheel(
    ConnectedMechanicsAppContext *context,
    const SDL_MouseWheelEvent *wheel,
    ConnectedMechanicsInteractiveEventOutcome *outcome) {
    int mouse_x;
    int mouse_y;
    const CorePaneLeafRect *left;
    const CorePaneLeafRect *center;
    ConnectedMechanicsInputRoute route = CONNECTED_MECHANICS_ROUTE_NONE;
    (void)SDL_GetMouseState(&mouse_x, &mouse_y);
    left = connected_mechanics_sim_workspace_pane(
        context,
        CONNECTED_MECHANICS_PANE_LEFT);
    if (left != NULL && point_in_rect(left->rect, (float)mouse_x, (float)mouse_y)) {
        if (connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(
                context, wheel->y > 0 ? -54.0f : 54.0f)) {
            outcome->redraw_requested = true;
        }
        return true;
    }
    center = connected_mechanics_sim_workspace_pane(
        context,
        CONNECTED_MECHANICS_PANE_CENTER);
    if (center == NULL ||
        !point_in_rect(center->rect, (float)mouse_x, (float)mouse_y)) {
        return true;
    }
    if (!route_pointer(
            context,
            (float)mouse_x,
            (float)mouse_y,
            false,
            &route) ||
        route != CONNECTED_MECHANICS_ROUTE_FOCUSED ||
        !connected_mechanics_sim_viewport_zoom_at(
            context,
            (double)mouse_x,
            (double)mouse_y,
            wheel->y > 0 ? 1.10 : 0.90)) {
        return false;
    }
    outcome->redraw_requested = true;
    return true;
}

static bool dispatch_interactive_event(
    ConnectedMechanicsAppContext *context,
    const SDL_Event *event,
    ConnectedMechanicsInteractiveEventOutcome *outcome) {
    if (context == NULL || event == NULL || outcome == NULL ||
        !context->input.initialized || !context->workspace.initialized) {
        return false;
    }
    memset(outcome, 0, sizeof(*outcome));
    outcome->processed = true;
    if (event->type == SDL_QUIT) {
        outcome->close_requested = connected_mechanics_sim_project_request_quit(context,"native_quit");
        outcome->redraw_requested = !outcome->close_requested;
        return true;
    }
    if (event->type == SDL_WINDOWEVENT) {
        cms_window_event(context, event);
        if (kit_ui_window_event_invalidates_sdl(event) ||
            event->window.event == SDL_WINDOWEVENT_FOCUS_GAINED) outcome->redraw_requested = true;
        if (event->window.event == SDL_WINDOWEVENT_CLOSE) {
            outcome->close_requested = connected_mechanics_sim_project_request_quit(context,"window_close");
            outcome->redraw_requested = !outcome->close_requested;
        } else if (event->window.event == SDL_WINDOWEVENT_RESIZED ||
                   event->window.event == SDL_WINDOWEVENT_SIZE_CHANGED ||
                   event->window.event == SDL_WINDOWEVENT_EXPOSED) {
            outcome->redraw_requested = true;
        }
        return true;
    }
    if (context->interactive_window.input_suspended &&
        (event->type == SDL_MOUSEMOTION || event->type == SDL_MOUSEBUTTONDOWN ||
         event->type == SDL_MOUSEBUTTONUP || event->type == SDL_MOUSEWHEEL ||
         event->type == SDL_KEYDOWN || event->type == SDL_TEXTINPUT || event->type == SDL_TEXTEDITING)) return true;
    {
        int ordinary = cms_ui_controls_event(context, event);
        if (ordinary < 0) return false;
        if (ordinary > 0) { outcome->redraw_requested = true; return true; }
    }
    if(event->type==SDL_TEXTINPUT && cms_experiment_text(context,event->text.text,false,false)){outcome->redraw_requested=true;return true;}
    if (event->type == SDL_KEYDOWN && event->key.repeat == 0u) {
        if(context->experiment_ui.focused>=0 && context->experiment_ui.draft) {
            if(event->key.keysym.sym==SDLK_BACKSPACE || event->key.keysym.sym==SDLK_RETURN) {
                (void)cms_experiment_text(context,NULL,event->key.keysym.sym==SDLK_BACKSPACE,event->key.keysym.sym==SDLK_RETURN);
                if(context->experiment_ui.focused<0)SDL_StopTextInput();outcome->redraw_requested=true;
            }
            return true;
        }
        if(context->viewport.inspection_3d_active && (event->key.keysym.sym==SDLK_LEFT || event->key.keysym.sym==SDLK_RIGHT || event->key.keysym.sym==SDLK_UP || event->key.keysym.sym==SDLK_DOWN)) {
            double az=event->key.keysym.sym==SDLK_LEFT?-.08:event->key.keysym.sym==SDLK_RIGHT?.08:0;
            double el=event->key.keysym.sym==SDLK_UP?.08:event->key.keysym.sym==SDLK_DOWN?-.08:0;
            outcome->redraw_requested=connected_mechanics_sim_viewport_orbit(context,az,el);return true;
        }
        if(event->key.keysym.sym==SDLK_x){context->experiment_ui.visible=!context->experiment_ui.visible;outcome->redraw_requested=true;return true;}
        if (event->key.keysym.sym == SDLK_ESCAPE) {
            connected_mechanics_sim_control_pause(context);
            if(context->command_system.run_state==CONNECTED_MECHANICS_RUN_RUNNING)
                context->command_system.run_state=CONNECTED_MECHANICS_RUN_PAUSED;
            connected_mechanics_sim_viewport_end_navigation(context);
            connected_mechanics_sim_workspace_end_dynamic_drag(context);
            connected_mechanics_sim_workspace_end_splitter_drag(context);
            connected_mechanics_sim_workspace_end_dynamic_fixture_scroll_drag(context);
            (void)connected_mechanics_sim_workspace_clear_spring_property_interaction(context);
            (void)clear_toolbar_press(context);
            if(context->command_system.run_state!=CONNECTED_MECHANICS_RUN_FAULTED)
                snprintf(context->command_system.message,sizeof(context->command_system.message),"Paused; interaction ended. Experiment and draft retained.");
            outcome->redraw_requested = true;
            return true;
        }
        if (event->key.keysym.sym == SDLK_o && (event->key.keysym.mod & KMOD_GUI) != 0) {
            connected_mechanics_sim_project_open_dialog(context);
            outcome->redraw_requested = true;
        } else if (event->key.keysym.sym == SDLK_SPACE) {
            outcome->redraw_requested = route_trigger(context, "Space");
        } else if (event->key.keysym.sym == SDLK_PERIOD) {
            outcome->redraw_requested = route_trigger(context, "Period");
        } else if (event->key.keysym.sym == SDLK_f) {
            outcome->redraw_requested = route_trigger(context, "F");
        } else if (event->key.keysym.sym == SDLK_r) {
            outcome->redraw_requested = route_trigger(context, "R");
        } else if (event->key.keysym.sym == SDLK_v) {
            outcome->redraw_requested = route_trigger(context, "V");
        } else if (event->key.keysym.sym == SDLK_s &&
                   (event->key.keysym.mod & KMOD_GUI) != 0) {
            if ((event->key.keysym.mod & KMOD_SHIFT) != 0 || context->project_session.current_path[0] == '\0') {
                connected_mechanics_sim_project_save_dialog(context);
                outcome->redraw_requested = true;
            } else outcome->redraw_requested = route_trigger(context, "Cmd+S");
        }
        return true;
    }
    if (event->type == SDL_MOUSEMOTION) {
        return handle_pointer_motion(
            context,
            (float)event->motion.x,
            (float)event->motion.y,
            outcome);
    }
    if (event->type == SDL_MOUSEBUTTONDOWN &&
        (event->button.button == SDL_BUTTON_RIGHT ||
         event->button.button == SDL_BUTTON_MIDDLE)) {
        return handle_viewport_navigation_begin(
            context,
            (float)event->button.x,
            (float)event->button.y,
            event->button.button == SDL_BUTTON_RIGHT,
            outcome);
    }
    if (event->type == SDL_MOUSEBUTTONDOWN &&
        event->button.button == SDL_BUTTON_LEFT &&
        context->viewport.inspection_3d_active) {
        const CorePaneLeafRect *center = connected_mechanics_sim_workspace_pane(
            context, CONNECTED_MECHANICS_PANE_CENTER);
        /* 3D navigation owns only the viewport. Toolbar and pane clicks must
         * continue through the normal IR1/workspace routing path. */
        if (center == NULL || !point_in_rect(
                center->rect, (float)event->button.x, (float)event->button.y)) {
            return handle_pointer_down(
                context, (float)event->button.x, (float)event->button.y, outcome);
        }
        return handle_viewport_navigation_begin(
            context,
            (float)event->button.x,
            (float)event->button.y,
            (SDL_GetModState() & KMOD_ALT) != 0,
            outcome);
    }
    if (event->type == SDL_MOUSEBUTTONDOWN &&
        event->button.button == SDL_BUTTON_LEFT) {
        return handle_pointer_down(
            context,
            (float)event->button.x,
            (float)event->button.y,
            outcome);
    }
    if (event->type == SDL_MOUSEBUTTONUP &&
        event->button.button == SDL_BUTTON_LEFT) {
        if (clear_toolbar_press(context)) {
            outcome->redraw_requested = true;
        }
        if (context->workspace.dynamic_drag_active) {
            connected_mechanics_sim_workspace_end_dynamic_drag(context);
            outcome->redraw_requested = true;
        }
        if (context->workspace.dynamic_dragged_spring_property !=
            CONNECTED_MECHANICS_SPRING_PROPERTY_NONE) {
            connected_mechanics_sim_workspace_end_spring_property_drag(context);
            outcome->redraw_requested = true;
        }
        if (context->viewport.drag_active) {
            connected_mechanics_sim_viewport_end_navigation(context);
            outcome->redraw_requested = true;
        }
        if (context->workspace.splitter.drag_active != 0) {
            connected_mechanics_sim_workspace_end_splitter_drag(context);
            outcome->redraw_requested = true;
        }
        if (context->workspace.dynamic_fixture_scroll_drag_active) {
            connected_mechanics_sim_workspace_end_dynamic_fixture_scroll_drag(context);
            outcome->redraw_requested = true;
        }
        return true;
    }
    if (event->type == SDL_MOUSEBUTTONUP &&
        (event->button.button == SDL_BUTTON_RIGHT ||
         event->button.button == SDL_BUTTON_MIDDLE)) {
        connected_mechanics_sim_viewport_end_navigation(context);
        outcome->redraw_requested = true;
        return true;
    }
    if (event->type == SDL_MOUSEWHEEL && event->wheel.y != 0) {
        return handle_wheel(context, &event->wheel, outcome);
    }
    outcome->processed = false;
    return true;
}

/* A valid native event may encounter a rejected edit or stale drag. Keep the
 * project session alive, cancel transient gestures, and surface the failure.
 * Invalid lifecycle arguments remain errors for the caller. */
bool connected_mechanics_sim_interactive_handle_event(
    ConnectedMechanicsAppContext *context,
    const SDL_Event *event,
    ConnectedMechanicsInteractiveEventOutcome *outcome) {
    char message[160];
    if (context == NULL || event == NULL || outcome == NULL ||
        !context->input.initialized || !context->workspace.initialized) {
        return false;
    }
    if(cms_review_event(context,event)) {
        *outcome=(ConnectedMechanicsInteractiveEventOutcome){true,true,false};return true;
    }
    if (dispatch_interactive_event(context, event, outcome)) return true;
    (void)snprintf(message, sizeof(message),
        "Input event %u rejected; interaction cancelled. Reset or retry.",
        (unsigned int)event->type);
    (void)fprintf(stderr,
        "CMS_INPUT_REJECT event=%u fixture=%s edit=%d navigation=%d node_drag=%d\n",
        (unsigned int)event->type, context->dynamic_assembly.fixture_id,
        context->dynamic_edit_mode ? 1 : 0, context->viewport.drag_active ? 1 : 0,
        context->workspace.dynamic_drag_active ? 1 : 0);
    connected_mechanics_sim_viewport_end_navigation(context);
    connected_mechanics_sim_workspace_end_dynamic_drag(context);
    connected_mechanics_sim_workspace_end_splitter_drag(context);
    connected_mechanics_sim_workspace_end_dynamic_fixture_scroll_drag(context);
    (void)connected_mechanics_sim_workspace_clear_spring_property_interaction(context);
    (void)clear_toolbar_press(context);
    connected_mechanics_sim_command_record_frame_failure(
        context, CONNECTED_MECHANICS_FRAME_STAGE_NONE, message);
    outcome->processed = true;
    outcome->redraw_requested = true;
    outcome->close_requested = false;
    return true;
}
