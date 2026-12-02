#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/input/input.h"

#include "connected_mechanics_sim/runtime/runtime_policy.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include "connected_mechanics_sim/workspace/workspace.h"

#include <string.h>

static uint32_t focused_invalidation(
    ConnectedMechanicsInputTarget target) {
    switch (target) {
        case CONNECTED_MECHANICS_INPUT_TARGET_VIEWPORT:
            return CONNECTED_MECHANICS_INVALIDATE_INPUT |
                   CONNECTED_MECHANICS_INVALIDATE_AUTHORED_SCENE;
        case CONNECTED_MECHANICS_INPUT_TARGET_INSPECTOR:
            return CONNECTED_MECHANICS_INVALIDATE_INPUT |
                   CONNECTED_MECHANICS_INVALIDATE_PROJECT;
        case CONNECTED_MECHANICS_INPUT_TARGET_TIMELINE:
            return CONNECTED_MECHANICS_INVALIDATE_INPUT |
                   CONNECTED_MECHANICS_INVALIDATE_RUNTIME_STATE;
        case CONNECTED_MECHANICS_INPUT_TARGET_NONE:
        default:
            return CONNECTED_MECHANICS_INVALIDATE_INPUT;
    }
}

static bool route_global(
    ConnectedMechanicsAppContext *context,
    const char *action_id,
    ConnectedMechanicsRouteOutcome *outcome) {

    outcome->consumed = true;
    outcome->route = CONNECTED_MECHANICS_ROUTE_GLOBAL;
    if (strcmp(action_id, "transport.toggle") == 0) {
        if (!connected_mechanics_sim_command_enqueue_current_revision(context, CONNECTED_MECHANICS_COMMAND_PLAY_TOGGLE) ||
            !connected_mechanics_sim_command_drain(context)) return false;
        (void)connected_mechanics_sim_runtime_mode_refresh(
            context,
            false,
            false);
        outcome->invalidation_bits =
            CONNECTED_MECHANICS_INVALIDATE_RUNTIME_STATE |
            CONNECTED_MECHANICS_INVALIDATE_DIAGNOSTICS;
        return true;
    }
    if (strcmp(action_id, "transport.step") == 0) {
        if (!connected_mechanics_sim_command_enqueue_current_revision(context, CONNECTED_MECHANICS_COMMAND_STEP) ||
            !connected_mechanics_sim_command_drain(context)) return false;
        outcome->invalidation_bits =
            CONNECTED_MECHANICS_INVALIDATE_RUNTIME_STATE |
            CONNECTED_MECHANICS_INVALIDATE_DIAGNOSTICS;
        return true;
    }
    if (strcmp(action_id, "workspace.save") == 0) {
        if (!connected_mechanics_sim_command_enqueue_current_revision(context, CONNECTED_MECHANICS_COMMAND_SAVE_APPLIED) ||
            !connected_mechanics_sim_command_drain(context)) return false;
        outcome->invalidation_bits =
            CONNECTED_MECHANICS_INVALIDATE_PROJECT;
        return true;
    }
    if (strcmp(action_id, "viewport.frame") == 0) {
        const CorePaneLeafRect *pane =
            connected_mechanics_sim_workspace_pane(
                context,
                CONNECTED_MECHANICS_PANE_CENTER);
        if (pane == NULL ||
            !connected_mechanics_sim_viewport_fit(
                context,
                pane->rect.width,
                pane->rect.height)) {
            return false;
        }
        outcome->invalidation_bits =
            CONNECTED_MECHANICS_INVALIDATE_INPUT |
            CONNECTED_MECHANICS_INVALIDATE_AUTHORED_SCENE;
        return true;
    }
    if (strcmp(action_id, "viewport.reset") == 0) {
        if (!connected_mechanics_sim_viewport_reset(context)) {
            return false;
        }
        outcome->invalidation_bits =
            CONNECTED_MECHANICS_INVALIDATE_INPUT |
            CONNECTED_MECHANICS_INVALIDATE_AUTHORED_SCENE;
        return true;
    }
    if (strcmp(action_id, "viewport.toggle_3d") == 0) {
        if (!connected_mechanics_sim_viewport_toggle_3d(context)) {
            return false;
        }
        (void)connected_mechanics_sim_workspace_clear_dynamic_hover(context);
        outcome->invalidation_bits =
            CONNECTED_MECHANICS_INVALIDATE_INPUT |
            CONNECTED_MECHANICS_INVALIDATE_AUTHORED_SCENE;
        return true;
    }
    outcome->consumed = false;
    outcome->route = CONNECTED_MECHANICS_ROUTE_NONE;
    return true;
}

bool connected_mechanics_sim_input_route(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsInputState *input;
    size_t index;

    if (context == NULL || !context->input.initialized) {
        return false;
    }
    input = &context->input;
    input->outcome_count = 0U;
    for (index = 0U; index < input->normalized_count; ++index) {
        const ConnectedMechanicsNormalizedAction *action =
            &input->normalized[index];
        ConnectedMechanicsRouteOutcome outcome;

        memset(&outcome, 0, sizeof(outcome));
        if ((action->text_entry_active || action->modal_active) &&
            action->target_policy !=
                CONNECTED_MECHANICS_ACTION_TARGET_TEXT) {
            outcome.route = CONNECTED_MECHANICS_ROUTE_TEXT_CAPTURE;
        } else if (action->target_policy ==
                   CONNECTED_MECHANICS_ACTION_TARGET_TEXT) {
            outcome.consumed = true;
            outcome.route = CONNECTED_MECHANICS_ROUTE_TEXT_CAPTURE;
            outcome.invalidation_bits =
                CONNECTED_MECHANICS_INVALIDATE_INPUT;
        } else if (action->target_policy ==
                   CONNECTED_MECHANICS_ACTION_TARGET_GLOBAL) {
            if (!route_global(context, action->action_id, &outcome)) {
                return false;
            }
        } else if (action->target_policy ==
                   CONNECTED_MECHANICS_ACTION_TARGET_SPLITTER) {
            outcome.consumed = true;
            outcome.route = CONNECTED_MECHANICS_ROUTE_SPLITTER;
            outcome.invalidation_bits =
                CONNECTED_MECHANICS_INVALIDATE_INPUT |
                CONNECTED_MECHANICS_INVALIDATE_LAYOUT;
        } else if (action->target_policy ==
                   CONNECTED_MECHANICS_ACTION_TARGET_FOCUSED) {
            outcome.consumed = true;
            outcome.route = CONNECTED_MECHANICS_ROUTE_FOCUSED;
            outcome.invalidation_bits =
                focused_invalidation(action->focused_target);
        } else {
            outcome.consumed = true;
            outcome.route = CONNECTED_MECHANICS_ROUTE_FALLBACK;
            outcome.invalidation_bits =
                CONNECTED_MECHANICS_INVALIDATE_INPUT;
        }

        input->outcomes[input->outcome_count++] = outcome;
        if (outcome.consumed) {
            input->diagnostics.routed_count += 1U;
        } else {
            input->diagnostics.ignored_count += 1U;
        }
        if (outcome.invalidation_bits != 0U) {
            input->diagnostics.dirty_count += 1U;
            input->pending_invalidation_bits |=
                outcome.invalidation_bits;
        }
    }
    return true;
}
