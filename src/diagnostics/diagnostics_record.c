#include "connected_mechanics_sim/diagnostics/diagnostics.h"

#include "core_sim.h"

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

static const char *run_mode_name(ConnectedMechanicsRunMode mode) {
    switch (mode) {
        case CONNECTED_MECHANICS_RUN_MODE_HEADLESS:
            return "headless";
        case CONNECTED_MECHANICS_RUN_MODE_VULKAN_SMOKE:
            return "vulkan-smoke";
        case CONNECTED_MECHANICS_RUN_MODE_INTERACTIVE:
            return "interactive";
    }
    return "unknown";
}

static const char *renderer_name(ConnectedMechanicsRunMode mode) {
    return mode == CONNECTED_MECHANICS_RUN_MODE_VULKAN_SMOKE ||
                   mode == CONNECTED_MECHANICS_RUN_MODE_INTERACTIVE
               ? "vulkan"
               : "null";
}

bool connected_mechanics_sim_diagnostics_capture_run(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsRunRecord *record;
    int mode_written;
    int renderer_written;
    if (context == NULL || !context->runtime_started) {
        return false;
    }
    record = &context->diagnostics.run_record;
    memset(record, 0, sizeof(*record));
    record->schema_major = CONNECTED_MECHANICS_DIAGNOSTICS_SCHEMA_MAJOR;
    record->schema_minor = CONNECTED_MECHANICS_DIAGNOSTICS_SCHEMA_MINOR;
    mode_written = snprintf(
        record->mode,
        sizeof(record->mode),
        "%s",
        run_mode_name(context->run_mode));
    renderer_written = snprintf(
        record->renderer,
        sizeof(record->renderer),
        "%s",
        renderer_name(context->run_mode));
    if (mode_written < 0 ||
        (size_t)mode_written >= sizeof(record->mode) ||
        renderer_written < 0 ||
        (size_t)renderer_written >= sizeof(record->renderer)) {
        return false;
    }
    record->ticks = context->sim_loop.tick_index;
    record->mechanics_substeps = context->mechanics_substeps_executed;
    record->passes = context->last_sim_outcome.passes_executed;
    record->trace_samples = core_trace_sample_count(&context->sim_trace);
    record->trace_markers = core_trace_marker_count(&context->sim_trace);
    record->ui_commands =
        context->render_pipeline.diagnostics.last_command_count;
    record->project_schema_major =
        context->project_session.document.schema_major;
    record->project_schema_minor =
        context->project_session.document.schema_minor;
    record->scene_count = context->project_session.document.scene_count;
    record->experiment_count =
        context->project_session.document.experiment_count;
    record->iterations = context->headless_iterations;
    record->captured = true;
    return true;
}

bool connected_mechanics_sim_diagnostics_format_headless_summary(
    const ConnectedMechanicsAppContext *context,
    char *output,
    size_t output_capacity) {
    int written;
    if (context == NULL || output == NULL || output_capacity == 0u) {
        return false;
    }
    written = snprintf(
        output,
        output_capacity,
        "CMS_RUN_SUMMARY 1.0 status=ok mode=headless iterations=%u "
        "ticks=%llu substeps=%llu passes=%u trace_samples=%zu "
        "trace_markers=%zu mechanics=%s shared=core_sim@%s "
        "ui=rs1-null ui_commands=%zu renderer=null timing=excluded",
        context->headless_iterations,
        (unsigned long long)context->sim_loop.tick_index,
        (unsigned long long)context->mechanics_substeps_executed,
        context->last_sim_outcome.passes_executed,
        core_trace_sample_count(&context->sim_trace),
        core_trace_marker_count(&context->sim_trace),
        context->mechanics_published ? "static-frame-2d" : "unpublished",
        core_sim_version(),
        context->render_pipeline.diagnostics.last_command_count);
    return written >= 0 && (size_t)written < output_capacity;
}

bool connected_mechanics_sim_diagnostics_format_run_record(
    const ConnectedMechanicsAppContext *context,
    char *output,
    size_t output_capacity,
    size_t *output_size) {
    const ConnectedMechanicsRunRecord *record;
    int written;
    if (context == NULL || output == NULL || output_capacity == 0u ||
        output_size == NULL || !context->diagnostics.run_record.captured) {
        return false;
    }
    record = &context->diagnostics.run_record;
    written = snprintf(
        output,
        output_capacity,
        "CMS_RUN_RECORD %u.%u\n"
        "program.key=connected_mechanics_sim\n"
        "program.version=%s\n"
        "build.profile=%s\n"
        "shared.commit=%s\n"
        "status=ok\n"
        "mode=%s\n"
        "renderer=%s\n"
        "iterations=%u\n"
        "ticks=%llu\n"
        "mechanics.substeps=%llu\n"
        "passes=%u\n"
        "trace.samples=%zu\n"
        "trace.markers=%zu\n"
        "ui.commands=%zu\n"
        "project.schema=%u.%u\n"
        "scene.count=%u\n"
        "experiment.count=%u\n"
        "lifecycle.stages=%zu\n"
        "timing=excluded\n"
        "end=1\n",
        record->schema_major,
        record->schema_minor,
        CONNECTED_MECHANICS_PROGRAM_VERSION,
        CONNECTED_MECHANICS_BUILD_PROFILE,
        CONNECTED_MECHANICS_SHARED_SOURCE_COMMIT,
        record->mode,
        record->renderer,
        record->iterations,
        (unsigned long long)record->ticks,
        (unsigned long long)record->mechanics_substeps,
        record->passes,
        context->finalized_trace_samples,
        context->finalized_trace_markers,
        record->ui_commands,
        record->project_schema_major,
        record->project_schema_minor,
        record->scene_count,
        record->experiment_count,
        context->stage_trace_count);
    if (written < 0 || (size_t)written >= output_capacity) {
        return false;
    }
    *output_size = (size_t)written;
    return true;
}

ConnectedMechanicsResult connected_mechanics_sim_diagnostics_self_test(
    ConnectedMechanicsAppContext *context) {
    uint32_t checks = 0u;
    bool passed = true;
#define CMS_SELF_CHECK(condition) \
    do {                          \
        checks += 1u;             \
        passed = passed && (condition); \
    } while (0)
    if (context == NULL) {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "null self-test context");
    }
    CMS_SELF_CHECK(context->run_mode == CONNECTED_MECHANICS_RUN_MODE_HEADLESS);
    CMS_SELF_CHECK(context->runtime_started);
    CMS_SELF_CHECK(context->sim_initialized);
    CMS_SELF_CHECK(context->trace_initialized);
    CMS_SELF_CHECK(context->headless_iterations == 1u);
    CMS_SELF_CHECK(context->sim_loop.tick_index == 1u);
    CMS_SELF_CHECK(context->mechanics_substeps_executed == 4u);
    CMS_SELF_CHECK(context->last_sim_outcome.passes_executed == 3u);
    CMS_SELF_CHECK(core_trace_sample_count(&context->sim_trace) == 7u);
    CMS_SELF_CHECK(core_trace_marker_count(&context->sim_trace) == 3u);
    CMS_SELF_CHECK(
        context->render_pipeline.diagnostics.null_submits == 1u);
    CMS_SELF_CHECK(
        context->render_pipeline.diagnostics.last_command_count >= 59u);
    CMS_SELF_CHECK(context->project_session.loaded);
    CMS_SELF_CHECK(
        context->project_session.document.schema_major ==
        CONNECTED_MECHANICS_PROJECT_SCHEMA_MAJOR);
    CMS_SELF_CHECK(context->project_session.document.scene_count == 12u);
    CMS_SELF_CHECK(context->project_session.document.experiment_count == 4u);
#undef CMS_SELF_CHECK
    context->diagnostics.self_test_checks = checks;
    context->diagnostics.self_test_passed = passed;
    (void)printf(
        "CMS_SELF_TEST 1.0 status=%s checks=%u failures=%u "
        "mechanics=static-frame-2d timing=excluded\n",
        passed ? "pass" : "fail",
        checks,
        passed ? 0u : 1u);
    if (!passed) {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "built-in foundation self-test failed");
    }
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_RUN_LOOP);
}
