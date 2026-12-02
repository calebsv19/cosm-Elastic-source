#include "connected_mechanics_sim/runtime/runtime_policy.h"

#include <limits.h>

#define CONNECTED_MECHANICS_BACKGROUND_WAIT_MS 50u
#define CONNECTED_MECHANICS_NS_PER_MS UINT64_C(1000000)

bool connected_mechanics_sim_runtime_policy_initialize(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL) {
        return false;
    }
    context->runtime_policy.mode =
        context->run_mode == CONNECTED_MECHANICS_RUN_MODE_HEADLESS
            ? CONNECTED_MECHANICS_RUNTIME_HEADLESS_VALIDATION
            : CONNECTED_MECHANICS_RUNTIME_IDLE_EDITOR;
    context->runtime_policy.next_deadline_ns = 0U;
    context->runtime_policy.wake_initialized =
        core_wake_init_cond(&context->runtime_policy.wake);
    return context->runtime_policy.wake_initialized;
}

void connected_mechanics_sim_runtime_policy_shutdown(
    ConnectedMechanicsAppContext *context) {
    if (context != NULL && context->runtime_policy.wake_initialized) {
        core_wake_shutdown(&context->runtime_policy.wake);
        context->runtime_policy.wake_initialized = false;
    }
}

ConnectedMechanicsRuntimeMode connected_mechanics_sim_runtime_mode_refresh(
    ConnectedMechanicsAppContext *context,
    bool interaction_active,
    bool background_work_pending) {
    if (context == NULL) {
        return CONNECTED_MECHANICS_RUNTIME_IDLE_EDITOR;
    }
    if (context->run_mode == CONNECTED_MECHANICS_RUN_MODE_HEADLESS) {
        context->runtime_policy.mode =
            CONNECTED_MECHANICS_RUNTIME_HEADLESS_VALIDATION;
    } else if (context->sim_initialized && !context->sim_loop.paused) {
        context->runtime_policy.mode =
            CONNECTED_MECHANICS_RUNTIME_ACTIVE_SIMULATION;
    } else if (interaction_active) {
        context->runtime_policy.mode =
            CONNECTED_MECHANICS_RUNTIME_INTERACTIVE_EDITOR;
    } else if (background_work_pending) {
        context->runtime_policy.mode =
            CONNECTED_MECHANICS_RUNTIME_BACKGROUND_WORK;
    } else {
        context->runtime_policy.mode =
            CONNECTED_MECHANICS_RUNTIME_IDLE_EDITOR;
    }
    return context->runtime_policy.mode;
}

static uint32_t timeout_until(
    CoreTimeNs now_ns,
    CoreTimeNs deadline_ns) {
    CoreTimeNs delta;
    CoreTimeNs milliseconds;

    if (deadline_ns == 0U) {
        return CORE_WAKE_TIMEOUT_INFINITE;
    }
    if (core_time_cmp_ns(deadline_ns, now_ns) <= 0) {
        return 0U;
    }
    delta = deadline_ns - now_ns;
    milliseconds = delta / CONNECTED_MECHANICS_NS_PER_MS;
    if ((delta % CONNECTED_MECHANICS_NS_PER_MS) != 0U) {
        milliseconds += 1U;
    }
    if (milliseconds >= (CoreTimeNs)UINT32_MAX) {
        return UINT32_MAX - 1U;
    }
    return (uint32_t)milliseconds;
}

ConnectedMechanicsWaitPolicy connected_mechanics_sim_wait_policy(
    const ConnectedMechanicsAppContext *context,
    CoreTimeNs now_ns) {
    ConnectedMechanicsWaitPolicy policy = {false, 0U, 0U};

    if (context == NULL) {
        return policy;
    }
    policy.deadline_ns = context->runtime_policy.next_deadline_ns;
    switch (context->runtime_policy.mode) {
        case CONNECTED_MECHANICS_RUNTIME_IDLE_EDITOR:
            policy.should_wait = true;
            policy.timeout_ms = timeout_until(now_ns, policy.deadline_ns);
            break;
        case CONNECTED_MECHANICS_RUNTIME_BACKGROUND_WORK:
            policy.should_wait = true;
            policy.timeout_ms = CONNECTED_MECHANICS_BACKGROUND_WAIT_MS;
            break;
        case CONNECTED_MECHANICS_RUNTIME_ACTIVE_SIMULATION:
            policy.should_wait = true;
            policy.timeout_ms = timeout_until(now_ns, policy.deadline_ns);
            break;
        case CONNECTED_MECHANICS_RUNTIME_INTERACTIVE_EDITOR:
        case CONNECTED_MECHANICS_RUNTIME_HEADLESS_VALIDATION:
        default:
            break;
    }
    return policy;
}

bool connected_mechanics_sim_runtime_wake(
    ConnectedMechanicsAppContext *context) {
    return context != NULL && context->runtime_policy.wake_initialized &&
           core_wake_signal(&context->runtime_policy.wake);
}

CoreWakeWaitResult connected_mechanics_sim_runtime_wait(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsWaitPolicy policy) {
    if (context == NULL || !context->runtime_policy.wake_initialized) {
        return CORE_WAKE_WAIT_ERROR;
    }
    if (!policy.should_wait) {
        return CORE_WAKE_WAIT_TIMEOUT;
    }
    return core_wake_wait(&context->runtime_policy.wake, policy.timeout_ms);
}
