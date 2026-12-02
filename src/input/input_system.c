#include "connected_mechanics_sim/input/input.h"

#include "connected_mechanics_sim/runtime/runtime_policy.h"

#include <string.h>

static bool register_action(
    CoreActionRegistry *registry,
    const char *action_id,
    const char *label,
    const char *trigger) {
    return core_action_register(registry, action_id, label) &&
           core_action_bind_trigger(registry, trigger, action_id);
}

bool connected_mechanics_sim_input_initialize(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsInputState *input;

    if (context == NULL) {
        return false;
    }
    input = &context->input;
    memset(input, 0, sizeof(*input));
    if (!core_action_registry_init(
            &input->action_registry,
            input->action_backing,
            CONNECTED_MECHANICS_ACTION_CAPACITY,
            input->binding_backing,
            CONNECTED_MECHANICS_BINDING_CAPACITY)) {
        return false;
    }
    if (!register_action(
            &input->action_registry,
            "transport.toggle",
            "Play or pause",
            "Space") ||
        !register_action(
            &input->action_registry,
            "transport.step",
            "Single step",
            "Period") ||
        !register_action(
            &input->action_registry,
            "workspace.save",
            "Save project shell",
            "Cmd+S") ||
        !register_action(
            &input->action_registry,
            "viewport.frame",
            "Frame reference assembly",
            "F") ||
        !register_action(
            &input->action_registry,
            "viewport.reset",
            "Reset viewport camera",
            "R") ||
        !register_action(
            &input->action_registry,
            "viewport.toggle_3d",
            "Toggle 2D or 3D viewport inspection",
            "V")) {
        return false;
    }
    input->initialized = true;
    return true;
}

void connected_mechanics_sim_input_begin_frame(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL || !context->input.initialized) {
        return;
    }
    context->input.intake_count = 0U;
    context->input.normalized_count = 0U;
    context->input.outcome_count = 0U;
    context->input.pending_invalidation_bits = 0U;
    memset(
        &context->input.diagnostics,
        0,
        sizeof(context->input.diagnostics));
}

bool connected_mechanics_sim_input_intake(
    ConnectedMechanicsAppContext *context,
    const ConnectedMechanicsRawInput *raw_input) {
    ConnectedMechanicsInputState *input;

    if (context == NULL || raw_input == NULL ||
        !context->input.initialized) {
        return false;
    }
    input = &context->input;
    if (input->intake_count >= CONNECTED_MECHANICS_INPUT_CAPACITY) {
        input->diagnostics.overflow_count += 1U;
        return false;
    }
    input->intake[input->intake_count++] = *raw_input;
    input->diagnostics.intake_count += 1U;
    (void)connected_mechanics_sim_runtime_wake(context);
    return true;
}

uint32_t connected_mechanics_sim_input_invalidate(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL || !context->input.initialized) {
        return CONNECTED_MECHANICS_INVALIDATE_NONE;
    }
    return context->input.pending_invalidation_bits;
}

bool connected_mechanics_sim_input_process(
    ConnectedMechanicsAppContext *context) {
    return connected_mechanics_sim_input_normalize(context) &&
           connected_mechanics_sim_input_route(context);
}
