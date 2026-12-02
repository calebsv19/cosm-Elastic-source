#ifndef CONNECTED_MECHANICS_SIM_DIAGNOSTICS_H
#define CONNECTED_MECHANICS_SIM_DIAGNOSTICS_H

#include "connected_mechanics_sim/app/app_result.h"

bool connected_mechanics_sim_diagnostics_set_path(
    char *destination,
    size_t capacity,
    const char *path);
ConnectedMechanicsResult connected_mechanics_sim_diagnostics_validate_request(
    ConnectedMechanicsAppContext *context);
ConnectedMechanicsResult connected_mechanics_sim_diagnostics_print_config(
    const ConnectedMechanicsAppContext *context);
ConnectedMechanicsResult connected_mechanics_sim_diagnostics_self_test(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_diagnostics_capture_run(
    ConnectedMechanicsAppContext *context);
ConnectedMechanicsResult connected_mechanics_sim_diagnostics_write_run_record(
    ConnectedMechanicsAppContext *context);
ConnectedMechanicsResult connected_mechanics_sim_diagnostics_export_trace(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_diagnostics_format_headless_summary(
    const ConnectedMechanicsAppContext *context,
    char *output,
    size_t output_capacity);
bool connected_mechanics_sim_diagnostics_format_run_record(
    const ConnectedMechanicsAppContext *context,
    char *output,
    size_t output_capacity,
    size_t *output_size);

#endif
