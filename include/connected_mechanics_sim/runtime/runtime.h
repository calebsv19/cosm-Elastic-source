#ifndef CONNECTED_MECHANICS_SIM_RUNTIME_RUNTIME_H
#define CONNECTED_MECHANICS_SIM_RUNTIME_RUNTIME_H

#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/app/app_result.h"

ConnectedMechanicsResult connected_mechanics_sim_runtime_start(
    ConnectedMechanicsAppContext *context);
ConnectedMechanicsResult connected_mechanics_sim_runtime_run_headless(
    ConnectedMechanicsAppContext *context);
ConnectedMechanicsResult connected_mechanics_sim_runtime_run_interactive(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_runtime_hold_visual_review(
    ConnectedMechanicsAppContext *context);

#endif
