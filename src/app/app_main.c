#include "connected_mechanics_sim/diagnostics/session_log.h"
#include "connected_mechanics_sim/app/app.h"
#include "connected_mechanics_sim/diagnostics/diagnostics.h"
#include "connected_mechanics_sim/runtime/runtime.h"

#include <stdio.h>

static void report_failure(ConnectedMechanicsResult result) {
    (void)fprintf(
        stderr,
        "connected_mechanics_sim error stage=%s code=%d message=%s\n",
        connected_mechanics_sim_lifecycle_stage_name(result.stage),
        (int)result.code,
        result.message != NULL ? result.message : "unspecified");
}

int connected_mechanics_sim_app_main(int argc, char **argv) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsResult result;
    ConnectedMechanicsResult shutdown_result;

    connected_mechanics_sim_app_context_init(&context);

    result = connected_mechanics_sim_app_bootstrap(&context, argc, argv);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        goto shutdown;
    }
    connected_mechanics_sim_session_log(&context,"start","bootstrap_complete",0);
    result = connected_mechanics_sim_app_config_load(&context);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        goto shutdown;
    }
    if (context.diagnostics.request.print_config) {
        result = connected_mechanics_sim_diagnostics_print_config(&context);
        goto shutdown;
    }
    result = connected_mechanics_sim_app_state_seed(&context);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        goto shutdown;
    }
    result = connected_mechanics_sim_app_subsystems_init(&context);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        goto shutdown;
    }
    result = connected_mechanics_sim_runtime_start(&context);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        goto shutdown;
    }
    result = connected_mechanics_sim_app_run_loop(&context);
    if (connected_mechanics_sim_result_is_ok(result) &&
        !connected_mechanics_sim_diagnostics_capture_run(&context)) {
        result = connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "deterministic run-record capture failed");
    }

shutdown:
    shutdown_result = connected_mechanics_sim_app_shutdown(&context);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        report_failure(result);
        connected_mechanics_sim_session_log(&context,"end",result.message,(int)result.code);
        return (int)result.code;
    }
    if (!connected_mechanics_sim_result_is_ok(shutdown_result)) {
        report_failure(shutdown_result);
        connected_mechanics_sim_session_log(&context,"end",shutdown_result.message,(int)shutdown_result.code);
        return (int)shutdown_result.code;
    }
    shutdown_result =
        connected_mechanics_sim_diagnostics_write_run_record(&context);
    if (!connected_mechanics_sim_result_is_ok(shutdown_result)) {
        report_failure(shutdown_result);
        connected_mechanics_sim_session_log(&context,"end",shutdown_result.message,(int)shutdown_result.code);
        return (int)shutdown_result.code;
    }
    connected_mechanics_sim_session_log(&context,"end","normal_shutdown",0);
    return 0;
}
