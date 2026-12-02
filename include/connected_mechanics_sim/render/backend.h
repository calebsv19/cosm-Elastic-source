#ifndef CONNECTED_MECHANICS_SIM_RENDER_BACKEND_H
#define CONNECTED_MECHANICS_SIM_RENDER_BACKEND_H

#include "connected_mechanics_sim/app/app_context.h"

bool connected_mechanics_sim_backend_resource_root_valid(const char *root);
bool connected_mechanics_sim_backend_font_root_valid(const char *root);
bool connected_mechanics_sim_backend_result_requires_recreate(VkResult result);
const char *connected_mechanics_sim_backend_failure_name(
    ConnectedMechanicsBackendFailure failure);
bool connected_mechanics_sim_backend_initialize(
    ConnectedMechanicsAppContext *context,
    uint32_t width,
    uint32_t height,
    bool validation_required,
    bool hidden_window);
bool connected_mechanics_sim_backend_present_clear(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_backend_recreate(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_backend_shutdown(
    ConnectedMechanicsAppContext *context);

#endif
