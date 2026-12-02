#include "connected_mechanics_sim/app/app.h"
#include "connected_mechanics_sim/diagnostics/diagnostics.h"
#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/runtime/runtime.h"
#include "test_support/test_harness.h"

#include "core_trace.h"
#include "core_sim.h"

#include <limits.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static bool run_headless_to_capture(
    ConnectedMechanicsAppContext *context,
    const char *output_root,
    const char *trace_path) {
    char program[] = "diagnostics_contract_test";
    char option[] = "--headless";
    char *argv[] = {program, option, NULL};
    ConnectedMechanicsResult result;
    connected_mechanics_sim_app_context_init(context);
    if (output_root != NULL &&
        !connected_mechanics_sim_root_set(
            &context->roots,
            CONNECTED_MECHANICS_ROOT_OUTPUT,
            output_root)) {
        return false;
    }
    if (trace_path != NULL &&
        !connected_mechanics_sim_diagnostics_set_path(
            context->diagnostics.request.trace_output_path,
            sizeof(context->diagnostics.request.trace_output_path),
            trace_path)) {
        return false;
    }
    result = connected_mechanics_sim_app_bootstrap(context, 2, argv);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        return false;
    }
    result = connected_mechanics_sim_app_config_load(context);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        return false;
    }
    result = connected_mechanics_sim_app_state_seed(context);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        return false;
    }
    result = connected_mechanics_sim_app_subsystems_init(context);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        return false;
    }
    result = connected_mechanics_sim_runtime_start(context);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        return false;
    }
    result = connected_mechanics_sim_app_run_loop(context);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        return false;
    }
    return connected_mechanics_sim_diagnostics_capture_run(context);
}

static void test_summary_self_test_and_record(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsResult result;
    char summary[1024];
    char record[4096];
    size_t record_size = 0u;
    CMS_TEST_REQUIRE(
        suite,
        run_headless_to_capture(&context, NULL, NULL));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_diagnostics_format_headless_summary(
            &context, summary, sizeof(summary)));
    CMS_TEST_CHECK_MSG(
        suite,
        strstr(summary, "CMS_RUN_SUMMARY 1.0 status=ok mode=headless") != NULL &&
            strstr(summary, "timing=excluded") != NULL,
        "headless summary is versioned and excludes unstable timing");
    {
        char shared_version[64];
        snprintf(shared_version, sizeof(shared_version),
                 "shared=core_sim@%s ", core_sim_version());
        CMS_TEST_CHECK_MSG(suite, strstr(summary, shared_version) != NULL,
                           "summary reports the linked core_sim version");
    }
    result = connected_mechanics_sim_diagnostics_self_test(&context);
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_result_is_ok(result) &&
            context.diagnostics.self_test_passed &&
            context.diagnostics.self_test_checks == 16u,
        "built-in self-test proves sixteen foundation invariants");
    result = connected_mechanics_sim_app_shutdown(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_diagnostics_format_run_record(
            &context,
            record,
            sizeof(record),
            &record_size));
    CMS_TEST_CHECK_MSG(
        suite,
        record_size > 0u &&
            strstr(record, "CMS_RUN_RECORD 1.0") != NULL &&
            strstr(record, "trace.samples=7") != NULL &&
            strstr(record, "trace.markers=3") != NULL &&
            strstr(record, "lifecycle.stages=7") != NULL &&
            strstr(record, "timing=excluded") != NULL,
        "run record preserves deterministic post-shutdown proof");
}

static void test_bounded_trace_export(CmsTestSuite *suite) {
    char template_path[4096];
    const char *temporary_root = getenv("TMPDIR");
    if (temporary_root == NULL || temporary_root[0] == '\0') temporary_root = "/tmp";
    (void)snprintf(template_path, sizeof(template_path), "%s/cms-diagnostics-test.XXXXXX", temporary_root);
    char *base = mkdtemp(template_path);
    char trace_path[PATH_MAX];
    char outside_path[PATH_MAX];
    int written;
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsResult result;
    CoreTraceSession imported;
    CMS_TEST_REQUIRE(suite, base != NULL);
    written = snprintf(
        trace_path,
        sizeof(trace_path),
        "%s/foundation.trace.pack",
        base);
    CMS_TEST_REQUIRE(
        suite,
        written > 0 && (size_t)written < sizeof(trace_path));
    written = snprintf(
        outside_path,
        sizeof(outside_path),
        "/tmp/outside-foundation.trace.pack");
    CMS_TEST_REQUIRE(
        suite,
        written > 0 && (size_t)written < sizeof(outside_path));
    CMS_TEST_REQUIRE(
        suite,
        run_headless_to_capture(&context, base, trace_path));
    result = connected_mechanics_sim_app_shutdown(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    memset(&imported, 0, sizeof(imported));
    CMS_TEST_REQUIRE(
        suite,
        core_trace_import_pack(trace_path, &imported).code == CORE_OK);
    CMS_TEST_CHECK_MSG(
        suite,
        core_trace_sample_count(&imported) == 7u &&
            core_trace_marker_count(&imported) == 3u,
        "exported trace stays inside the bounded seven-sample/three-marker proof");
    core_trace_session_reset(&imported);

    connected_mechanics_sim_app_context_init(&context);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_root_set(
            &context.roots,
            CONNECTED_MECHANICS_ROOT_OUTPUT,
            base));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_diagnostics_set_path(
            context.diagnostics.request.trace_output_path,
            sizeof(context.diagnostics.request.trace_output_path),
            outside_path));
    result = connected_mechanics_sim_diagnostics_validate_request(&context);
    CMS_TEST_CHECK_MSG(
        suite,
        result.code == CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
        "trace output outside output_root fails closed");
    (void)unlink(trace_path);
    (void)rmdir(base);
}

static void test_print_config_text_safety(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsResult result;
    connected_mechanics_sim_app_context_init(&context);
    context.diagnostics.request.print_config = true;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_root_set(
            &context.roots,
            CONNECTED_MECHANICS_ROOT_RUNTIME,
            "/tmp/cms-runtime\nforged.key=value"));
    result = connected_mechanics_sim_diagnostics_validate_request(&context);
    CMS_TEST_CHECK_MSG(
        suite,
        result.code == CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
        "print-config rejects roots that could forge structured output lines");
}

int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "CMS-F10 diagnostics contracts");
    test_summary_self_test_and_record(&suite);
    test_bounded_trace_export(&suite);
    test_print_config_text_safety(&suite);
    return cms_test_suite_finish(&suite);
}
