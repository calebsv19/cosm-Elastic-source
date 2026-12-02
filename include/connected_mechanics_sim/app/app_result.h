#ifndef CONNECTED_MECHANICS_SIM_APP_RESULT_H
#define CONNECTED_MECHANICS_SIM_APP_RESULT_H

#include "connected_mechanics_sim/app/app_context.h"

typedef enum ConnectedMechanicsResultCode {
    CONNECTED_MECHANICS_RESULT_OK = 0,
    CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT = 1,
    CONNECTED_MECHANICS_RESULT_STAGE_ORDER = 2,
    CONNECTED_MECHANICS_RESULT_UNSUPPORTED_MODE = 3,
    CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE = 4
} ConnectedMechanicsResultCode;

typedef struct ConnectedMechanicsResult {
    ConnectedMechanicsResultCode code;
    ConnectedMechanicsLifecycleStage stage;
    const char *message;
} ConnectedMechanicsResult;

ConnectedMechanicsResult connected_mechanics_sim_result_ok(
    ConnectedMechanicsLifecycleStage stage);
ConnectedMechanicsResult connected_mechanics_sim_result_error(
    ConnectedMechanicsResultCode code,
    ConnectedMechanicsLifecycleStage stage,
    const char *message);
bool connected_mechanics_sim_result_is_ok(ConnectedMechanicsResult result);

#endif
