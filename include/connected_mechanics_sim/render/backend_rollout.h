#ifndef CONNECTED_MECHANICS_SIM_RENDER_BACKEND_ROLLOUT_H
#define CONNECTED_MECHANICS_SIM_RENDER_BACKEND_ROLLOUT_H

#include <stdbool.h>

#include "connected_mechanics_sim/app/app_context.h"

bool connected_mechanics_sim_vulkan_rollout_run(
    ConnectedMechanicsAppContext *context);

#endif
