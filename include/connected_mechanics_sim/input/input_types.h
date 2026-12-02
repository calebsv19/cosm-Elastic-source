#ifndef CONNECTED_MECHANICS_SIM_INPUT_INPUT_TYPES_H
#define CONNECTED_MECHANICS_SIM_INPUT_INPUT_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "core_action.h"

#define CONNECTED_MECHANICS_INPUT_CAPACITY 32u
#define CONNECTED_MECHANICS_ACTION_CAPACITY 8u
#define CONNECTED_MECHANICS_BINDING_CAPACITY 8u

typedef enum ConnectedMechanicsInputKind {
    CONNECTED_MECHANICS_INPUT_KEY = 0,
    CONNECTED_MECHANICS_INPUT_TEXT = 1,
    CONNECTED_MECHANICS_INPUT_POINTER_PRIMARY = 2
} ConnectedMechanicsInputKind;

typedef enum ConnectedMechanicsInputTarget {
    CONNECTED_MECHANICS_INPUT_TARGET_NONE = 0,
    CONNECTED_MECHANICS_INPUT_TARGET_VIEWPORT = 1,
    CONNECTED_MECHANICS_INPUT_TARGET_INSPECTOR = 2,
    CONNECTED_MECHANICS_INPUT_TARGET_TIMELINE = 3
} ConnectedMechanicsInputTarget;

typedef enum ConnectedMechanicsActionTargetPolicy {
    CONNECTED_MECHANICS_ACTION_TARGET_GLOBAL = 0,
    CONNECTED_MECHANICS_ACTION_TARGET_TEXT = 1,
    CONNECTED_MECHANICS_ACTION_TARGET_SPLITTER = 2,
    CONNECTED_MECHANICS_ACTION_TARGET_FOCUSED = 3,
    CONNECTED_MECHANICS_ACTION_TARGET_FALLBACK = 4
} ConnectedMechanicsActionTargetPolicy;

typedef enum ConnectedMechanicsInputRoute {
    CONNECTED_MECHANICS_ROUTE_NONE = 0,
    CONNECTED_MECHANICS_ROUTE_TEXT_CAPTURE = 1,
    CONNECTED_MECHANICS_ROUTE_GLOBAL = 2,
    CONNECTED_MECHANICS_ROUTE_SPLITTER = 3,
    CONNECTED_MECHANICS_ROUTE_FOCUSED = 4,
    CONNECTED_MECHANICS_ROUTE_FALLBACK = 5
} ConnectedMechanicsInputRoute;

typedef enum ConnectedMechanicsInvalidationReason {
    CONNECTED_MECHANICS_INVALIDATE_NONE = 0U,
    CONNECTED_MECHANICS_INVALIDATE_INPUT = 1U << 0,
    CONNECTED_MECHANICS_INVALIDATE_LAYOUT = 1U << 1,
    CONNECTED_MECHANICS_INVALIDATE_THEME = 1U << 2,
    CONNECTED_MECHANICS_INVALIDATE_PROJECT = 1U << 3,
    CONNECTED_MECHANICS_INVALIDATE_AUTHORED_SCENE = 1U << 4,
    CONNECTED_MECHANICS_INVALIDATE_RUNTIME_STATE = 1U << 5,
    CONNECTED_MECHANICS_INVALIDATE_COMPARISON_RESULT = 1U << 6,
    CONNECTED_MECHANICS_INVALIDATE_DIAGNOSTICS = 1U << 7,
    CONNECTED_MECHANICS_INVALIDATE_BACKEND_RECREATE = 1U << 8
} ConnectedMechanicsInvalidationReason;

typedef struct ConnectedMechanicsRawInput {
    ConnectedMechanicsInputKind kind;
    char trigger[CORE_ACTION_MAX_TRIGGER_LENGTH + 1];
    ConnectedMechanicsInputTarget focused_target;
    bool text_entry_active;
    bool modal_active;
    bool pointer_over_splitter;
} ConnectedMechanicsRawInput;

typedef struct ConnectedMechanicsNormalizedAction {
    const char *action_id;
    ConnectedMechanicsActionTargetPolicy target_policy;
    ConnectedMechanicsInputTarget focused_target;
    bool text_entry_active;
    bool modal_active;
} ConnectedMechanicsNormalizedAction;

typedef struct ConnectedMechanicsRouteOutcome {
    bool consumed;
    ConnectedMechanicsInputRoute route;
    uint32_t invalidation_bits;
} ConnectedMechanicsRouteOutcome;

typedef struct ConnectedMechanicsInputDiagnostics {
    size_t intake_count;
    size_t normalized_count;
    size_t routed_count;
    size_t ignored_count;
    size_t dirty_count;
    size_t overflow_count;
} ConnectedMechanicsInputDiagnostics;

typedef struct ConnectedMechanicsInputState {
    CoreActionRegistry action_registry;
    CoreActionDef action_backing[CONNECTED_MECHANICS_ACTION_CAPACITY];
    CoreActionBinding binding_backing[CONNECTED_MECHANICS_BINDING_CAPACITY];
    ConnectedMechanicsRawInput intake[CONNECTED_MECHANICS_INPUT_CAPACITY];
    ConnectedMechanicsNormalizedAction normalized[CONNECTED_MECHANICS_INPUT_CAPACITY];
    ConnectedMechanicsRouteOutcome outcomes[CONNECTED_MECHANICS_INPUT_CAPACITY];
    size_t intake_count;
    size_t normalized_count;
    size_t outcome_count;
    uint32_t pending_invalidation_bits;
    ConnectedMechanicsInputDiagnostics diagnostics;
    bool initialized;
} ConnectedMechanicsInputState;

#endif
