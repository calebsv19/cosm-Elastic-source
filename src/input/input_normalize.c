#include "connected_mechanics_sim/input/input.h"

#include <string.h>

static const char *focused_action_id(ConnectedMechanicsInputTarget target) {
    switch (target) {
        case CONNECTED_MECHANICS_INPUT_TARGET_VIEWPORT:
            return "viewport.primary";
        case CONNECTED_MECHANICS_INPUT_TARGET_INSPECTOR:
            return "inspector.primary";
        case CONNECTED_MECHANICS_INPUT_TARGET_TIMELINE:
            return "timeline.primary";
        case CONNECTED_MECHANICS_INPUT_TARGET_NONE:
        default:
            return "workspace.fallback.primary";
    }
}

bool connected_mechanics_sim_input_normalize(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsInputState *input;
    size_t index;

    if (context == NULL || !context->input.initialized) {
        return false;
    }
    input = &context->input;
    input->normalized_count = 0U;
    for (index = 0U; index < input->intake_count; ++index) {
        const ConnectedMechanicsRawInput *raw = &input->intake[index];
        ConnectedMechanicsNormalizedAction action;
        const char *resolved = NULL;

        memset(&action, 0, sizeof(action));
        action.text_entry_active = raw->text_entry_active;
        action.modal_active = raw->modal_active;
        action.focused_target = raw->focused_target;
        if (raw->kind == CONNECTED_MECHANICS_INPUT_TEXT) {
            action.action_id = "text.insert";
            action.target_policy = CONNECTED_MECHANICS_ACTION_TARGET_TEXT;
        } else if (raw->kind == CONNECTED_MECHANICS_INPUT_KEY) {
            if (!core_action_resolve_trigger(
                    &input->action_registry,
                    raw->trigger,
                    &resolved)) {
                input->diagnostics.ignored_count += 1U;
                continue;
            }
            action.action_id = resolved;
            action.target_policy = CONNECTED_MECHANICS_ACTION_TARGET_GLOBAL;
        } else if (raw->kind ==
                   CONNECTED_MECHANICS_INPUT_POINTER_PRIMARY) {
            if (raw->pointer_over_splitter) {
                action.action_id = "workspace.splitter.drag";
                action.target_policy =
                    CONNECTED_MECHANICS_ACTION_TARGET_SPLITTER;
            } else {
                action.action_id = focused_action_id(raw->focused_target);
                action.target_policy =
                    raw->focused_target ==
                            CONNECTED_MECHANICS_INPUT_TARGET_NONE
                        ? CONNECTED_MECHANICS_ACTION_TARGET_FALLBACK
                        : CONNECTED_MECHANICS_ACTION_TARGET_FOCUSED;
            }
        } else {
            input->diagnostics.ignored_count += 1U;
            continue;
        }
        input->normalized[input->normalized_count++] = action;
        input->diagnostics.normalized_count += 1U;
    }
    return true;
}
