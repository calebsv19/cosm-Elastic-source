#ifndef CONNECTED_MECHANICS_SIM_RUNTIME_TIME_TYPES_H
#define CONNECTED_MECHANICS_SIM_RUNTIME_TIME_TYPES_H

#include <stdbool.h>
#include <stdint.h>

typedef struct ConnectedMechanicsTimeDiagnostics {
    double backlog_seconds;
    double maximum_backlog_seconds;
    double dropped_physical_time_seconds;
    uint64_t backlog_whole_ticks;
    uint64_t clamp_count;
    uint64_t offline_run_count;
    uint64_t last_offline_requested_ticks;
    uint64_t last_offline_executed_ticks;
    double last_offline_horizon_seconds;
    bool backlog_preserved_on_clamp;
    bool last_offline_exact;
} ConnectedMechanicsTimeDiagnostics;

typedef struct ConnectedMechanicsOfflineHorizonReceipt {
    uint64_t start_tick;
    uint64_t end_tick;
    uint64_t requested_ticks;
    uint64_t executed_ticks;
    double fixed_dt_seconds;
    double requested_physical_time_seconds;
    double simulation_time_advanced_seconds;
    uint64_t final_state_digest;
    bool exact;
} ConnectedMechanicsOfflineHorizonReceipt;

#endif
