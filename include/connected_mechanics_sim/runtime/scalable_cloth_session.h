#ifndef CONNECTED_MECHANICS_SIM_RUNTIME_SCALABLE_CLOTH_SESSION_H
#define CONNECTED_MECHANICS_SIM_RUNTIME_SCALABLE_CLOTH_SESSION_H

#include "connected_mechanics_sim/app/app_context.h"

bool connected_mechanics_sim_scalable_cloth_session_sync(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_scalable_cloth_session_step(
    ConnectedMechanicsAppContext *context,
    double dt_seconds);
bool connected_mechanics_sim_scalable_cloth_session_publish(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_scalable_cloth_session_shutdown(
    ConnectedMechanicsAppContext *context);

#endif
