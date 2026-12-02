#ifndef CONNECTED_MECHANICS_SIM_RUNTIME_SIM_RUNTIME_H
#define CONNECTED_MECHANICS_SIM_RUNTIME_SIM_RUNTIME_H

#include "connected_mechanics_sim/app/app_result.h"
#include "connected_mechanics_sim/runtime/time_types.h"

#define CONNECTED_MECHANICS_FIXED_TICKS_PER_SECOND 120u
#define CONNECTED_MECHANICS_MAX_OFFLINE_HORIZON_TICKS UINT64_C(1000000)

typedef enum ConnectedMechanicsSimPassId {
    CONNECTED_MECHANICS_SIM_PASS_PREPARE = 10,
    CONNECTED_MECHANICS_SIM_PASS_SUBSTEPS = 20,
    CONNECTED_MECHANICS_SIM_PASS_PUBLISH = 30
} ConnectedMechanicsSimPassId;

ConnectedMechanicsResult connected_mechanics_sim_control_initialize(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_control_play(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_control_pause(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_control_request_single_step(
    ConnectedMechanicsAppContext *context);
ConnectedMechanicsResult connected_mechanics_sim_control_reset(
    ConnectedMechanicsAppContext *context);
ConnectedMechanicsResult connected_mechanics_sim_control_advance(
    ConnectedMechanicsAppContext *context,
    double frame_dt_seconds);
ConnectedMechanicsResult connected_mechanics_sim_control_run_offline_horizon(
    ConnectedMechanicsAppContext *context,
    uint64_t requested_ticks,
    ConnectedMechanicsOfflineHorizonReceipt *receipt);
ConnectedMechanicsResult connected_mechanics_sim_control_shutdown(
    ConnectedMechanicsAppContext *context);
const CoreSimPassOrder *connected_mechanics_sim_pass_order(void);

#endif
