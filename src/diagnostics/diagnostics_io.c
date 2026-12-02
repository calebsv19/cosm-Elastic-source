#include "connected_mechanics_sim/diagnostics/diagnostics.h"

#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_cloth.h"

#include "core_io.h"

#include <stdio.h>
#include <string.h>

#ifndef CONNECTED_MECHANICS_BUILD_PROFILE
#define CONNECTED_MECHANICS_BUILD_PROFILE "unknown"
#endif

#ifndef CONNECTED_MECHANICS_PROGRAM_VERSION
#define CONNECTED_MECHANICS_PROGRAM_VERSION "0.0.0"
#endif

#ifndef CONNECTED_MECHANICS_SHARED_SOURCE_COMMIT
#define CONNECTED_MECHANICS_SHARED_SOURCE_COMMIT "unknown"
#endif

#ifndef CONNECTED_MECHANICS_SHARED_INTEGRATION_MODE
#define CONNECTED_MECHANICS_SHARED_INTEGRATION_MODE "unknown"
#endif

static ConnectedMechanicsResult diagnostics_result(
    ConnectedMechanicsResultCode code,
    ConnectedMechanicsLifecycleStage stage,
    const char *message) {
    return connected_mechanics_sim_result_error(code, stage, message);
}

static bool path_is_safe_text(const char *path) {
    return path != NULL && path[0] == '/' &&
           strchr(path, '\n') == NULL && strchr(path, '\r') == NULL;
}

static bool path_is_within(const char *path, const char *root) {
    size_t path_length;
    size_t root_length;
    if (!path_is_safe_text(path) || !path_is_safe_text(root)) {
        return false;
    }
    path_length = strlen(path);
    root_length = strlen(root);
    while (root_length > 1u && root[root_length - 1u] == '/') {
        root_length -= 1u;
    }
    if (path_length < root_length) {
        return false;
    }
    return strncmp(path, root, root_length) == 0 &&
           (path_length == root_length || path[root_length] == '/');
}

static bool output_path_valid(
    const ConnectedMechanicsAppContext *context,
    const char *path) {
    const char *output_root;
    if (context == NULL || !path_is_safe_text(path)) {
        return false;
    }
    output_root = connected_mechanics_sim_root_get(
        &context->roots,
        CONNECTED_MECHANICS_ROOT_OUTPUT);
    return output_root != NULL &&
           path_is_within(path, output_root) &&
           !path_is_within(path, context->roots.resource_root);
}

static bool config_roots_are_safe_text(
    const ConnectedMechanicsAppContext *context) {
    return context != NULL &&
           path_is_safe_text(connected_mechanics_sim_root_get(
               &context->roots, CONNECTED_MECHANICS_ROOT_RUNTIME)) &&
           path_is_safe_text(connected_mechanics_sim_root_get(
               &context->roots, CONNECTED_MECHANICS_ROOT_INPUT)) &&
           path_is_safe_text(connected_mechanics_sim_root_get(
               &context->roots, CONNECTED_MECHANICS_ROOT_OUTPUT)) &&
           path_is_safe_text(connected_mechanics_sim_root_get(
               &context->roots, CONNECTED_MECHANICS_ROOT_PROJECT)) &&
           path_is_safe_text(context->roots.resource_root);
}

bool connected_mechanics_sim_diagnostics_set_path(
    char *destination,
    size_t capacity,
    const char *path) {
    int written;
    if (destination == NULL || capacity == 0u || path == NULL) {
        return false;
    }
    written = snprintf(destination, capacity, "%s", path);
    return written >= 0 && (size_t)written < capacity;
}

ConnectedMechanicsResult connected_mechanics_sim_diagnostics_validate_request(
    ConnectedMechanicsAppContext *context) {
    const ConnectedMechanicsDiagnosticsRequest *request;
    if (context == NULL) {
        return diagnostics_result(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_CONFIG_LOAD,
            "null diagnostics request context");
    }
    request = &context->diagnostics.request;
    if (request->print_config && !config_roots_are_safe_text(context)) {
        return diagnostics_result(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_CONFIG_LOAD,
            "--print-config roots must be absolute single-line paths");
    }
    if (request->print_config &&
        (request->self_test || request->run_record_path[0] != '\0' ||
         request->trace_output_path[0] != '\0' ||
         context->project_launch.new_project ||
         context->project_launch.open_path[0] != '\0' ||
         context->project_launch.save_project ||
         context->project_launch.save_as_path[0] != '\0')) {
        return diagnostics_result(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_CONFIG_LOAD,
            "--print-config is an exclusive inspection operation");
    }
    if (!request->print_config &&
        context->run_mode ==
            CONNECTED_MECHANICS_RUN_MODE_INTERACTIVE &&
        (request->run_record_path[0] != '\0' ||
         request->trace_output_path[0] != '\0')) {
        return diagnostics_result(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_CONFIG_LOAD,
            "diagnostics artifacts require --headless or --vulkan-smoke");
    }
    if (request->run_record_path[0] != '\0' &&
        !output_path_valid(context, request->run_record_path)) {
        return diagnostics_result(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_CONFIG_LOAD,
            "run record must be inside output_root and outside resources");
    }
    if (request->trace_output_path[0] != '\0' &&
        !output_path_valid(context, request->trace_output_path)) {
        return diagnostics_result(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_CONFIG_LOAD,
            "trace output must be inside output_root and outside resources");
    }
    if (request->run_record_path[0] != '\0' &&
        strcmp(
            request->run_record_path,
            request->trace_output_path) == 0) {
        return diagnostics_result(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_CONFIG_LOAD,
            "run record and trace output paths must differ");
    }
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_CONFIG_LOAD);
}

ConnectedMechanicsResult connected_mechanics_sim_diagnostics_print_config(
    const ConnectedMechanicsAppContext *context) {
    if (context == NULL) {
        return diagnostics_result(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_CONFIG_LOAD,
            "null print-config context");
    }
    (void)printf(
        "CMS_CONFIG 1.0\n"
        "program.key=connected_mechanics_sim\n"
        "program.version=%s\n"
        "build.profile=%s\n"
        "shared.integration=%s\n"
        "shared.commit=%s\n"
        "root.runtime=%s\n"
        "root.input=%s\n"
        "root.output=%s\n"
        "root.project=%s\n"
        "resource.root=%s\n"
        "project.schema=%u.%u\n"
        "scalable_cloth.preset_count=%zu\n"
        "scalable_cloth.selected_profile=%s\n"
        "mechanics=static-frame-2d\n"
        "end=1\n",
        CONNECTED_MECHANICS_PROGRAM_VERSION,
        CONNECTED_MECHANICS_BUILD_PROFILE,
        CONNECTED_MECHANICS_SHARED_INTEGRATION_MODE,
        CONNECTED_MECHANICS_SHARED_SOURCE_COMMIT,
        connected_mechanics_sim_root_get(
            &context->roots, CONNECTED_MECHANICS_ROOT_RUNTIME),
        connected_mechanics_sim_root_get(
            &context->roots, CONNECTED_MECHANICS_ROOT_INPUT),
        connected_mechanics_sim_root_get(
            &context->roots, CONNECTED_MECHANICS_ROOT_OUTPUT),
        connected_mechanics_sim_root_get(
            &context->roots, CONNECTED_MECHANICS_ROOT_PROJECT),
        context->roots.resource_root,
        CONNECTED_MECHANICS_PROJECT_SCHEMA_MAJOR,
        CONNECTED_MECHANICS_PROJECT_SCHEMA_MINOR,
        connected_mechanics_sim_scalable_cloth_preset_count(),
        CONNECTED_MECHANICS_SCALABLE_CLOTH_SELECTED_PROFILE_ID);
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_CONFIG_LOAD);
}

ConnectedMechanicsResult connected_mechanics_sim_diagnostics_write_run_record(
    ConnectedMechanicsAppContext *context) {
    char text[CONNECTED_MECHANICS_DIAGNOSTICS_TEXT_CAPACITY];
    size_t text_size = 0u;
    const char *path;
    if (context == NULL) {
        return diagnostics_result(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_SHUTDOWN,
            "null run-record context");
    }
    path = context->diagnostics.request.run_record_path;
    if (path[0] == '\0') {
        return connected_mechanics_sim_result_ok(
            CONNECTED_MECHANICS_STAGE_SHUTDOWN);
    }
    if (!connected_mechanics_sim_diagnostics_format_run_record(
            context, text, sizeof(text), &text_size) ||
        core_io_write_all_atomic(path, text, text_size).code != CORE_OK) {
        return diagnostics_result(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_SHUTDOWN,
            "atomic run-record write failed");
    }
    context->diagnostics.run_record_written = true;
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_SHUTDOWN);
}

ConnectedMechanicsResult connected_mechanics_sim_diagnostics_export_trace(
    ConnectedMechanicsAppContext *context) {
    CoreResult result;
    const char *path;
    if (context == NULL) {
        return diagnostics_result(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_SHUTDOWN,
            "null trace-export context");
    }
    path = context->diagnostics.request.trace_output_path;
    if (path[0] == '\0') {
        return connected_mechanics_sim_result_ok(
            CONNECTED_MECHANICS_STAGE_SHUTDOWN);
    }
    result = core_trace_export_pack(&context->sim_trace, path);
    if (result.code != CORE_OK) {
        return diagnostics_result(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_SHUTDOWN,
            result.message);
    }
    context->diagnostics.trace_exported = true;
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_SHUTDOWN);
}
