#include "connected_mechanics_sim/app/app.h"
#include "connected_mechanics_sim/app/shared_foundation.h"
#include "connected_mechanics_sim/runtime/runtime.h"
#include "test_support/test_harness.h"

static void test_full_headless_lifecycle(CmsTestSuite *suite) {
    char program[] = "lifecycle_contract_test";
    char option[] = "--headless";
    char *argv[] = {program, option, NULL};
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsResult result;
    size_t index;

    connected_mechanics_sim_app_context_init(&context);
    CMS_TEST_CHECK_MSG(
        suite,
        context.shared_foundation_id ==
            connected_mechanics_sim_shared_foundation_id(),
        "app context carries the linked core_base foundation identity");
    result = connected_mechanics_sim_app_bootstrap(&context, 2, argv);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    result = connected_mechanics_sim_app_config_load(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    result = connected_mechanics_sim_app_state_seed(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    result = connected_mechanics_sim_app_subsystems_init(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_CHECK_MSG(
        suite,
        context.runtime_policy.mode ==
            CONNECTED_MECHANICS_RUNTIME_HEADLESS_VALIDATION,
        "headless launch selects headless-validation runtime mode");
    CMS_TEST_CHECK_MSG(
        suite,
        context.workspace.initialized &&
            context.workspace.pane_count ==
                CONNECTED_MECHANICS_WORKSPACE_PANE_COUNT,
        "workspace initializes with five solved regions");
    result = connected_mechanics_sim_runtime_start(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    result = connected_mechanics_sim_app_run_loop(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_CHECK_MSG(
        suite,
        context.render_pipeline.diagnostics.last_command_count > 0u &&
            context.render_pipeline.diagnostics.null_submits == 1u,
        "headless lifecycle records one RS1 null submission");
    result = connected_mechanics_sim_app_shutdown(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));

    CMS_TEST_CHECK_MSG(
        suite,
        context.stage_trace_count == CONNECTED_MECHANICS_STAGE_COUNT,
        "all seven lifecycle stages must be recorded");
    for (index = 0; index < CONNECTED_MECHANICS_STAGE_COUNT; ++index) {
        CMS_TEST_CHECK_MSG(
            suite,
            context.stage_trace[index] == (ConnectedMechanicsLifecycleStage)index,
            "lifecycle stage order must match the locked contract");
    }
    CMS_TEST_CHECK_MSG(
        suite,
        context.headless_iterations == 1U,
        "one empty headless iteration");
    CMS_TEST_CHECK_MSG(suite, context.shutdown_complete, "shutdown completion flag");
    CMS_TEST_CHECK_MSG(
        suite,
        !context.runtime_started,
        "runtime released during shutdown");
    CMS_TEST_CHECK_MSG(
        suite,
        !context.subsystems_initialized,
        "subsystems released during shutdown");
    CMS_TEST_CHECK_MSG(suite, context.trace_finalized, "trace finalized on shutdown");
    CMS_TEST_CHECK_MSG(
        suite,
        context.finalized_trace_samples == 7U,
        "lifecycle preserves finalized trace sample readback");
    CMS_TEST_CHECK_MSG(
        suite,
        !context.runtime_policy.wake_initialized,
        "wake primitive released during shutdown");
    CMS_TEST_CHECK_MSG(
        suite,
        !context.workspace.initialized,
        "workspace render context released during shutdown");
}

static void test_partial_shutdown_is_idempotent(CmsTestSuite *suite) {
    char program[] = "lifecycle_contract_test";
    char option[] = "--headless";
    char *argv[] = {program, option, NULL};
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsResult result;
    size_t trace_count;

    connected_mechanics_sim_app_context_init(&context);
    result = connected_mechanics_sim_app_bootstrap(&context, 2, argv);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    result = connected_mechanics_sim_app_config_load(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    result = connected_mechanics_sim_app_shutdown(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    trace_count = context.stage_trace_count;
    result = connected_mechanics_sim_app_shutdown(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_CHECK_MSG(
        suite,
        context.stage_trace_count == trace_count,
        "idempotent shutdown must not append another stage");
    CMS_TEST_CHECK_MSG(suite, !context.config_loaded, "partial config state released");
}

static void test_stage_order_failure(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsResult result;

    connected_mechanics_sim_app_context_init(&context);
    result = connected_mechanics_sim_app_state_seed(&context);
    CMS_TEST_CHECK_MSG(
        suite,
        result.code == CONNECTED_MECHANICS_RESULT_STAGE_ORDER,
        "state_seed before config_load must fail");
    result = connected_mechanics_sim_app_shutdown(&context);
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_result_is_ok(result),
        "cleanup after order failure");
}

static void test_project_launch_arguments_fail_closed(CmsTestSuite *suite) {
    char program[] = "lifecycle_contract_test";
    char new_option[] = "--new-project";
    char open_option[] = "--open-project";
    char open_path[] = "/tmp/example.cmsproj";
    char save_option[] = "--save-project";
    char save_as_option[] = "--save-project-as";
    char save_path[] = "/tmp/other.cmsproj";
    char *ambiguous_open_argv[] = {
        program, new_option, open_option, open_path, NULL
    };
    char *ambiguous_save_argv[] = {
        program, save_option, save_as_option, save_path, NULL
    };
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsResult result;

    connected_mechanics_sim_app_context_init(&context);
    result = connected_mechanics_sim_app_bootstrap(
        &context, 4, ambiguous_open_argv);
    CMS_TEST_CHECK_MSG(
        suite,
        result.code == CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
        "new and open project requests fail closed when combined");

    connected_mechanics_sim_app_context_init(&context);
    result = connected_mechanics_sim_app_bootstrap(
        &context, 4, ambiguous_save_argv);
    CMS_TEST_CHECK_MSG(
        suite,
        result.code == CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
        "save and save-as requests fail closed when combined");
}

static void test_review_hold_is_bounded(CmsTestSuite *suite) {
    char program[] = "lifecycle_contract_test";
    char review_option[] = "--viewport-review";
    char hold_option[] = "--viewport-review-hold-ms";
    char valid_hold[] = "120000";
    char invalid_hold[] = "120001";
    char *valid_argv[] = {
        program, review_option, hold_option, valid_hold, NULL
    };
    char *invalid_argv[] = {
        program, review_option, hold_option, invalid_hold, NULL
    };
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsResult result;

    connected_mechanics_sim_app_context_init(&context);
    result = connected_mechanics_sim_app_bootstrap(&context, 4, valid_argv);
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_result_is_ok(result) &&
            context.viewport_review_hold_ms == 120000u,
        "visual review may request the bounded 120-second capture ceiling");

    connected_mechanics_sim_app_context_init(&context);
    result = connected_mechanics_sim_app_bootstrap(&context, 4, invalid_argv);
    CMS_TEST_CHECK_MSG(
        suite,
        result.code == CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
        "visual review hold above the capture ceiling fails closed");
}

static void test_frame_capture_requires_vulkan(CmsTestSuite *suite) {
    char program[] = "lifecycle_contract_test";
    char capture_option[] = "--capture-frame";
    char capture_path[] = "/tmp/cms-foundation.bmp";
    char vulkan_option[] = "--vulkan-smoke";
    char *invalid_argv[] = {
        program, capture_option, capture_path, NULL
    };
    char *valid_argv[] = {
        program, vulkan_option, capture_option, capture_path, NULL
    };
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsResult result;

    connected_mechanics_sim_app_context_init(&context);
    result = connected_mechanics_sim_app_bootstrap(
        &context,
        3,
        invalid_argv);
    CMS_TEST_CHECK_MSG(
        suite,
        result.code == CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
        "frame capture fails closed outside a Vulkan proof mode");

    connected_mechanics_sim_app_context_init(&context);
    result = connected_mechanics_sim_app_bootstrap(
        &context,
        4,
        valid_argv);
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_result_is_ok(result) &&
            context.visual_capture_requested &&
            strcmp(context.visual_capture_path, capture_path) == 0,
        "Vulkan proof accepts a bounded capture destination");
}

int main(void) {
    CmsTestSuite suite;

    cms_test_suite_init(&suite, "connected_mechanics_sim lifecycle contracts");
    test_full_headless_lifecycle(&suite);
    test_partial_shutdown_is_idempotent(&suite);
    test_stage_order_failure(&suite);
    test_project_launch_arguments_fail_closed(&suite);
    test_review_hold_is_bounded(&suite);
    test_frame_capture_requires_vulkan(&suite);
    return cms_test_suite_finish(&suite);
}
