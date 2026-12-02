#ifndef CONNECTED_MECHANICS_SIM_RUNTIME_RUNTIME_POLICY_TYPES_H
#define CONNECTED_MECHANICS_SIM_RUNTIME_RUNTIME_POLICY_TYPES_H

#include <stdbool.h>
#include <stdint.h>

#include "core_time.h"
#include "core_wake.h"

typedef enum ConnectedMechanicsRuntimeMode {
    CONNECTED_MECHANICS_RUNTIME_IDLE_EDITOR = 0,
    CONNECTED_MECHANICS_RUNTIME_INTERACTIVE_EDITOR = 1,
    CONNECTED_MECHANICS_RUNTIME_BACKGROUND_WORK = 2,
    CONNECTED_MECHANICS_RUNTIME_ACTIVE_SIMULATION = 3,
    CONNECTED_MECHANICS_RUNTIME_HEADLESS_VALIDATION = 4
} ConnectedMechanicsRuntimeMode;

typedef struct ConnectedMechanicsWaitPolicy {
    bool should_wait;
    uint32_t timeout_ms;
    CoreTimeNs deadline_ns;
} ConnectedMechanicsWaitPolicy;

typedef struct ConnectedMechanicsRuntimePolicyState {
    CoreWake wake;
    ConnectedMechanicsRuntimeMode mode;
    CoreTimeNs next_deadline_ns;
    bool wake_initialized;
} ConnectedMechanicsRuntimePolicyState;

#endif
