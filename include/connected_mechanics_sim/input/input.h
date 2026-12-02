#ifndef CONNECTED_MECHANICS_SIM_INPUT_INPUT_H
#define CONNECTED_MECHANICS_SIM_INPUT_INPUT_H

#include "connected_mechanics_sim/app/app_context.h"

bool connected_mechanics_sim_input_initialize(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_input_begin_frame(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_input_intake(
    ConnectedMechanicsAppContext *context,
    const ConnectedMechanicsRawInput *input);
bool connected_mechanics_sim_input_normalize(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_input_route(
    ConnectedMechanicsAppContext *context);
uint32_t connected_mechanics_sim_input_invalidate(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_input_process(
    ConnectedMechanicsAppContext *context);

#endif
