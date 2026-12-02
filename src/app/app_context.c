#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/app/app_resources.h"
#include "connected_mechanics_sim/app/app_result.h"
#include "connected_mechanics_sim/app/shared_foundation.h"
#include "connected_mechanics_sim/project/project.h"

#include <string.h>

void connected_mechanics_sim_app_context_init(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL) {
        return;
    }
    memset(context, 0, sizeof(*context));
    context->run_mode = CONNECTED_MECHANICS_RUN_MODE_INTERACTIVE;
    context->viewport_width = 1280u;
    context->viewport_height = 800u;
    context->viewport_review_hold_ms = 20000u;
    context->shared_foundation_id =
        connected_mechanics_sim_shared_foundation_id();
    connected_mechanics_sim_prepare_font_resources();
    (void)connected_mechanics_sim_roots_initialize(
        &context->roots,
        connected_mechanics_sim_resource_root());
}

bool connected_mechanics_sim_app_stage_completed(
    const ConnectedMechanicsAppContext *context,
    ConnectedMechanicsLifecycleStage stage) {
    if (context == NULL || stage < CONNECTED_MECHANICS_STAGE_BOOTSTRAP ||
        stage >= CONNECTED_MECHANICS_STAGE_COUNT) {
        return false;
    }
    return (context->completed_stage_mask & (UINT32_C(1) << (unsigned int)stage)) != 0U;
}

void connected_mechanics_sim_app_record_stage(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsLifecycleStage stage) {
    if (context == NULL || stage < CONNECTED_MECHANICS_STAGE_BOOTSTRAP ||
        stage >= CONNECTED_MECHANICS_STAGE_COUNT ||
        connected_mechanics_sim_app_stage_completed(context, stage)) {
        return;
    }
    context->completed_stage_mask |= UINT32_C(1) << (unsigned int)stage;
    if (context->stage_trace_count < CONNECTED_MECHANICS_STAGE_COUNT) {
        context->stage_trace[context->stage_trace_count++] = stage;
    }
}

const char *connected_mechanics_sim_lifecycle_stage_name(
    ConnectedMechanicsLifecycleStage stage) {
    static const char *const names[CONNECTED_MECHANICS_STAGE_COUNT] = {
        "bootstrap",
        "config_load",
        "state_seed",
        "subsystems_init",
        "runtime_start",
        "run_loop",
        "shutdown"
    };
    if (stage < CONNECTED_MECHANICS_STAGE_BOOTSTRAP ||
        stage >= CONNECTED_MECHANICS_STAGE_COUNT) {
        return "unknown";
    }
    return names[stage];
}

ConnectedMechanicsResult connected_mechanics_sim_result_ok(
    ConnectedMechanicsLifecycleStage stage) {
    ConnectedMechanicsResult result = {
        CONNECTED_MECHANICS_RESULT_OK,
        stage,
        "ok"
    };
    return result;
}

ConnectedMechanicsResult connected_mechanics_sim_result_error(
    ConnectedMechanicsResultCode code,
    ConnectedMechanicsLifecycleStage stage,
    const char *message) {
    ConnectedMechanicsResult result = {code, stage, message};
    return result;
}

bool connected_mechanics_sim_result_is_ok(ConnectedMechanicsResult result) {
    return result.code == CONNECTED_MECHANICS_RESULT_OK;
}
