#ifndef CONNECTED_MECHANICS_SIM_APP_APP_H
#define CONNECTED_MECHANICS_SIM_APP_APP_H

#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/app/app_result.h"

int connected_mechanics_sim_app_main(int argc, char **argv);

ConnectedMechanicsResult connected_mechanics_sim_app_bootstrap(
    ConnectedMechanicsAppContext *context,
    int argc,
    char **argv);
ConnectedMechanicsResult connected_mechanics_sim_app_config_load(
    ConnectedMechanicsAppContext *context);
ConnectedMechanicsResult connected_mechanics_sim_app_state_seed(
    ConnectedMechanicsAppContext *context);
ConnectedMechanicsResult connected_mechanics_sim_app_subsystems_init(
    ConnectedMechanicsAppContext *context);
ConnectedMechanicsResult connected_mechanics_sim_app_run_loop(
    ConnectedMechanicsAppContext *context);
ConnectedMechanicsResult connected_mechanics_sim_app_shutdown(
    ConnectedMechanicsAppContext *context);

#endif

