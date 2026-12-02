#ifndef CONNECTED_MECHANICS_SIM_RUNTIME_ADVANCE_TYPES_H
#define CONNECTED_MECHANICS_SIM_RUNTIME_ADVANCE_TYPES_H
#include <stdint.h>

typedef enum ConnectedMechanicsAdvanceStage {
    CONNECTED_MECHANICS_ADVANCE_NONE = 0,
    CONNECTED_MECHANICS_ADVANCE_CADENCE = 1,
    CONNECTED_MECHANICS_ADVANCE_PREPARE = 2,
    CONNECTED_MECHANICS_ADVANCE_SOLVE = 3,
    CONNECTED_MECHANICS_ADVANCE_PUBLISH = 4,
    CONNECTED_MECHANICS_ADVANCE_RECORD = 5,
    CONNECTED_MECHANICS_ADVANCE_TRACE = 6
} ConnectedMechanicsAdvanceStage;

typedef struct ConnectedMechanicsAdvanceDiagnostics {
    ConnectedMechanicsAdvanceStage failed_stage;
    uint32_t attempted_ticks_completed;
    uint32_t attempted_passes_completed;
    uint64_t attempted_substeps_completed;
    uint64_t rejected_frame_count;
    uint64_t accepted_tick;
    double accepted_time_seconds;
    uint64_t published_cloth_step;
    char message[128];
} ConnectedMechanicsAdvanceDiagnostics;
#endif
