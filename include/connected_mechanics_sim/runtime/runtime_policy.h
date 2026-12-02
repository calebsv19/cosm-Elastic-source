#ifndef CONNECTED_MECHANICS_SIM_RUNTIME_RUNTIME_POLICY_H
#define CONNECTED_MECHANICS_SIM_RUNTIME_RUNTIME_POLICY_H

#include "connected_mechanics_sim/app/app_context.h"

bool connected_mechanics_sim_runtime_policy_initialize(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_runtime_policy_shutdown(
    ConnectedMechanicsAppContext *context);
ConnectedMechanicsRuntimeMode connected_mechanics_sim_runtime_mode_refresh(
    ConnectedMechanicsAppContext *context,
    bool interaction_active,
    bool background_work_pending);
ConnectedMechanicsWaitPolicy connected_mechanics_sim_wait_policy(
    const ConnectedMechanicsAppContext *context,
    CoreTimeNs now_ns);
bool connected_mechanics_sim_runtime_wake(
    ConnectedMechanicsAppContext *context);
CoreWakeWaitResult connected_mechanics_sim_runtime_wait(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsWaitPolicy policy);

#endif
