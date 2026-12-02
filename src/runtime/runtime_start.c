#include "connected_mechanics_sim/runtime/runtime.h"

ConnectedMechanicsResult connected_mechanics_sim_runtime_start(
    ConnectedMechanicsAppContext *context) {
    if (!connected_mechanics_sim_app_stage_completed(
            context,
            CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT)) {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_STAGE_ORDER,
            CONNECTED_MECHANICS_STAGE_RUNTIME_START,
            "subsystems_init must complete before runtime_start");
    }
    context->runtime_started = true;
    connected_mechanics_sim_app_record_stage(
        context,
        CONNECTED_MECHANICS_STAGE_RUNTIME_START);
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_RUNTIME_START);
}

