#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "test_support/test_harness.h"

#include <float.h>
#include <math.h>
#include <string.h>
static void initialize_runtime(
    CmsTestSuite *suite,
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsResult result;

    connected_mechanics_sim_app_context_init(context);
    result = connected_mechanics_sim_control_initialize(context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_CHECK_MSG(suite, context->sim_loop.paused, "runtime starts paused");
    CMS_TEST_CHECK_MSG(
        suite,
        context->mechanics_substeps_per_tick == 4U,
        "app owns four mechanics substeps per fixed tick");
}

static void test_fixed_tick_order_and_substeps(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsResult result;
    static const uint32_t expected_order[] = {
        CONNECTED_MECHANICS_SIM_PASS_PREPARE,
        CONNECTED_MECHANICS_SIM_PASS_SUBSTEPS,
        CONNECTED_MECHANICS_SIM_PASS_PUBLISH,
        CONNECTED_MECHANICS_SIM_PASS_PREPARE,
        CONNECTED_MECHANICS_SIM_PASS_SUBSTEPS,
        CONNECTED_MECHANICS_SIM_PASS_PUBLISH
    };
    size_t index;

    initialize_runtime(suite, &context);
    connected_mechanics_sim_control_play(&context);
    result = connected_mechanics_sim_control_advance(
        &context,
        context.sim_loop.policy.fixed_dt_seconds * 2.5);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_CHECK_MSG(
        suite,
        context.last_sim_outcome.ticks_executed == 2U,
        "two fixed ticks execute deterministically");
    CMS_TEST_CHECK_MSG(
        suite,
        context.last_sim_outcome.passes_executed == 6U,
        "three passes execute for each fixed tick");
    CMS_TEST_CHECK_MSG(
        suite,
        context.mechanics_substeps_executed == 8U,
        "two ticks execute eight app-owned substeps");
    CMS_TEST_REQUIRE(
        suite,
        context.pass_trace_count ==
            sizeof(expected_order) / sizeof(expected_order[0]));
    for (index = 0U;
         index < sizeof(expected_order) / sizeof(expected_order[0]);
         ++index) {
        CMS_TEST_CHECK_MSG(
            suite,
            context.pass_trace[index] == expected_order[index],
            "pass trace preserves locked order");
    }
    result = connected_mechanics_sim_control_shutdown(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
}

static void test_pause_step_and_reset(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsResult result;

    initialize_runtime(suite, &context);
    connected_mechanics_sim_control_play(&context);
    result = connected_mechanics_sim_control_advance(
        &context,
        context.sim_loop.policy.fixed_dt_seconds);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    connected_mechanics_sim_control_pause(&context);
    result = connected_mechanics_sim_control_advance(
        &context,
        context.sim_loop.policy.fixed_dt_seconds);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_CHECK_MSG(
        suite,
        context.last_sim_outcome.ticks_executed == 0U,
        "paused frame executes no tick");

    connected_mechanics_sim_control_request_single_step(&context);
    result = connected_mechanics_sim_control_advance(&context, 0.0);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_CHECK_MSG(
        suite,
        context.last_sim_outcome.ticks_executed == 1U,
        "single step executes exactly one tick");
    CMS_TEST_CHECK_MSG(
        suite,
        context.last_sim_outcome.single_step_consumed,
        "single-step request is consumed");
    CMS_TEST_CHECK_MSG(
        suite,
        context.sim_loop.paused,
        "single step leaves runtime paused");

    result = connected_mechanics_sim_control_reset(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_CHECK_MSG(suite, context.sim_loop.tick_index == 0U, "reset tick");
    CMS_TEST_CHECK_MSG(suite, context.sim_loop.frame_index == 0U, "reset frame");
    CMS_TEST_CHECK_MSG(
        suite,
        context.mechanics_substeps_executed == 0U,
        "reset app-owned substeps");
    CMS_TEST_CHECK_MSG(
        suite,
        core_trace_sample_count(&context.sim_trace) == 0U,
        "reset trace samples");
    result = connected_mechanics_sim_control_shutdown(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
}

static void test_retained_backlog_and_exact_offline_horizon(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsAppContext replay;
    ConnectedMechanicsOfflineHorizonReceipt receipt;
    ConnectedMechanicsOfflineHorizonReceipt replay_receipt;
    ConnectedMechanicsScalableClothSource source;
    ConnectedMechanicsResult result;
    double fixed_dt;

    initialize_runtime(suite, &context);
    fixed_dt = context.sim_loop.policy.fixed_dt_seconds;
    CMS_TEST_CHECK_MSG(suite,
        !context.sim_loop.policy.drop_excess_accumulator_on_clamp &&
            context.time_diagnostics.backlog_preserved_on_clamp,
        "K17-S8.3 selects retained core_sim backlog policy");
    connected_mechanics_sim_control_play(&context);
    result = connected_mechanics_sim_control_advance(&context, fixed_dt * 11.0);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_CHECK_MSG(suite,
        context.last_sim_outcome.max_tick_clamp_hit &&
            context.last_sim_outcome.ticks_executed == 8u &&
            fabs(context.sim_loop.accumulator_seconds - fixed_dt * 3.0) < 1e-12 &&
            context.time_diagnostics.backlog_whole_ticks == 3u &&
            context.time_diagnostics.clamp_count == 1u &&
            context.time_diagnostics.dropped_physical_time_seconds == 0.0,
        "K17-S8.3 clamp retains every unexecuted fixed tick without dropped physical time");
    result = connected_mechanics_sim_control_advance(&context, 0.0);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_CHECK_MSG(suite,
        context.last_sim_outcome.ticks_executed == 3u &&
            fabs(context.sim_loop.accumulator_seconds) < 1e-12 &&
            context.sim_loop.tick_index == 11u,
        "K17-S8.3 retained backlog drains on later frames without new wall time");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_control_shutdown(&context)));

    initialize_runtime(suite, &context);
    initialize_runtime(suite, &replay);
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_scalable_cloth_preset_at(0u, &source));
    context.project_session.document.active_system =
        CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH;
    context.project_session.document.scalable_cloth_source_present = true;
    context.project_session.document.scalable_cloth_source = source;
    replay.project_session.document.active_system =
        CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH;
    replay.project_session.document.scalable_cloth_source_present = true;
    replay.project_session.document.scalable_cloth_source = source;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_reset(&context)) &&
        connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_reset(&replay)));
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_result_is_ok(
            connected_mechanics_sim_control_run_offline_horizon(&context, 0u, &receipt)) &&
            receipt.requested_ticks == 0u && context.sim_loop.tick_index == 0u &&
            context.time_diagnostics.offline_run_count == 0u,
        "K17-S8.3 rejects an empty offline horizon without advancing or publishing a receipt");
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_result_is_ok(
            connected_mechanics_sim_control_run_offline_horizon(
                &context, CONNECTED_MECHANICS_MAX_OFFLINE_HORIZON_TICKS + 1u, &receipt)) &&
            receipt.requested_ticks == 0u && context.sim_loop.tick_index == 0u,
        "K17-S8.3 rejects an offline horizon above the explicit bounded maximum");
    connected_mechanics_sim_control_play(&context);
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_result_is_ok(
            connected_mechanics_sim_control_run_offline_horizon(&context, 1u, &receipt)) &&
            receipt.requested_ticks == 0u && context.sim_loop.tick_index == 0u,
        "K17-S8.3 requires an explicit paused zero-backlog offline boundary");
    connected_mechanics_sim_control_pause(&context);
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_result_is_ok(
            connected_mechanics_sim_control_run_offline_horizon(&context, 120u, &receipt)) &&
        connected_mechanics_sim_result_is_ok(
            connected_mechanics_sim_control_run_offline_horizon(&replay, 120u, &replay_receipt)));
    CMS_TEST_CHECK_MSG(suite,
        receipt.exact && replay_receipt.exact && receipt.requested_ticks == 120u &&
            receipt.executed_ticks == 120u && receipt.end_tick == 120u &&
            receipt.requested_physical_time_seconds == 1.0 &&
            receipt.simulation_time_advanced_seconds == 1.0 &&
            context.scalable_cloth_world.step_count == 480u &&
            context.scalable_cloth_world.quality_diagnostics.physical_time_seconds > 0.999999999999 &&
            context.scalable_cloth_world.quality_diagnostics.physical_time_seconds < 1.000000000001,
        "K17-S8.3 offline scheduler reaches the exact requested physical tick horizon");
    CMS_TEST_CHECK_MSG(suite,
        receipt.final_state_digest != 0u &&
            receipt.final_state_digest == replay_receipt.final_state_digest &&
            context.time_diagnostics.last_offline_exact &&
            context.time_diagnostics.offline_run_count == 1u &&
            core_trace_sample_count(&context.sim_trace) == 0u,
        "K17-S8.3 offline horizon replays exactly and uses its dedicated receipt instead of frame trace spam");
    connected_mechanics_sim_scalable_cloth_session_shutdown(&replay);
    connected_mechanics_sim_scalable_cloth_session_shutdown(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_control_shutdown(&replay)));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_control_shutdown(&context)));
}

static void test_trace_emit_and_finalize(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsResult result;

    initialize_runtime(suite, &context);
    connected_mechanics_sim_control_play(&context);
    result = connected_mechanics_sim_control_advance(
        &context,
        context.sim_loop.policy.fixed_dt_seconds);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_CHECK_MSG(
        suite,
        core_trace_sample_count(&context.sim_trace) == 7U,
        "core_sim_trace emits seven frame samples");
    CMS_TEST_CHECK_MSG(
        suite,
        core_trace_marker_count(&context.sim_trace) == 3U,
        "frame, tick, and render markers emitted");
    result = connected_mechanics_sim_control_shutdown(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_CHECK_MSG(suite, context.trace_finalized, "trace finalized");
    CMS_TEST_CHECK_MSG(
        suite,
        context.finalized_trace_samples == 7U,
        "finalized trace sample readback");
    CMS_TEST_CHECK_MSG(
        suite,
        context.finalized_trace_markers == 3U,
        "finalized trace marker readback");
    CMS_TEST_CHECK_MSG(
        suite,
        !context.trace_initialized && !context.sim_initialized,
        "runtime and trace storage released");
}

static void test_rejected_dynamic_frame_preserves_renderable_runtime(
    CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsDynamicRuntime before;
    ConnectedMechanicsResult result;

    initialize_runtime(suite, &context);
    context.dynamic_assembly.nodes[1].mass_kg = DBL_MIN;
    context.dynamic_assembly.nodes[1].external_force_x_n = 1.0;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_dynamic_runtime_reset(
            &context.dynamic_assembly, &context.dynamic_runtime));
    before = context.dynamic_runtime;
    connected_mechanics_sim_control_play(&context);
    result = connected_mechanics_sim_control_advance(
        &context, context.sim_loop.policy.fixed_dt_seconds);
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_result_is_ok(result) && context.sim_loop.paused &&
            context.dynamic_runtime.code == CONNECTED_MECHANICS_DYNAMIC_NUMERIC_FAILURE &&
            context.dynamic_runtime.message[0] != '\0',
        "a rejected dynamic frame pauses with an observable solver message");
    CMS_TEST_CHECK_MSG(suite,
        context.dynamic_runtime.nodes[1].position_x_m == before.nodes[1].position_x_m &&
            context.dynamic_runtime.nodes[1].position_y_m == before.nodes[1].position_y_m &&
            context.dynamic_runtime.nodes[1].velocity_x_m_per_s ==
                before.nodes[1].velocity_x_m_per_s &&
            context.dynamic_runtime.nodes[1].velocity_y_m_per_s ==
                before.nodes[1].velocity_y_m_per_s,
        "a rejected frame restores the last finite runtime for the next render");
    result = connected_mechanics_sim_control_shutdown(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
}

static void test_command_payload_queue_and_fault_recovery(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsCommandPayload stale_payload;
    uint64_t first_sequence;
    size_t index;

    initialize_runtime(suite, &context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_enqueue_current_revision(
        &context, CONNECTED_MECHANICS_COMMAND_PLAY_TOGGLE));
    CMS_TEST_CHECK_MSG(suite, context.sim_loop.paused &&
            context.command_system.run_state == CONNECTED_MECHANICS_RUN_PAUSED,
        "Play remains non-mutating until the command frame boundary");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite, !context.sim_loop.paused &&
            context.command_system.run_state == CONNECTED_MECHANICS_RUN_RUNNING &&
            context.command_system.running_revision ==
                context.command_system.applied_revision,
        "Play runs exactly the applied scene revision");

    stale_payload.expected_applied_revision = context.command_system.applied_revision;
    connected_mechanics_sim_command_note_applied(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_enqueue(
        &context, CONNECTED_MECHANICS_COMMAND_STEP, stale_payload));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.command_system.last_result == CONNECTED_MECHANICS_COMMAND_RESULT_REJECTED &&
            context.command_system.rejected_count == 1u &&
            context.sim_loop.tick_index == 0u,
        "a stale payload cannot advance a newly applied scene");

    first_sequence = context.command_system.next_sequence;
    for (index = 0u; index < CONNECTED_MECHANICS_COMMAND_QUEUE_CAPACITY; ++index) {
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_enqueue_current_revision(
            &context, CONNECTED_MECHANICS_COMMAND_TOGGLE_DIAGNOSTICS));
    }
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_command_enqueue_current_revision(
            &context, CONNECTED_MECHANICS_COMMAND_TOGGLE_DIAGNOSTICS) &&
            context.command_system.next_sequence ==
                first_sequence + CONNECTED_MECHANICS_COMMAND_QUEUE_CAPACITY,
        "a full queue rejects without overwriting or consuming another sequence");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));

    connected_mechanics_sim_command_record_frame_failure(
        &context, CONNECTED_MECHANICS_FRAME_STAGE_DERIVE, "test derive failure");
    CMS_TEST_CHECK_MSG(suite,
        context.command_system.run_state == CONNECTED_MECHANICS_RUN_FAULTED &&
            context.workspace.diagnostics_visible,
        "frame failure is typed, visible, and stops the run");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_enqueue_current_revision(
        &context, CONNECTED_MECHANICS_COMMAND_PLAY_TOGGLE));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.command_system.run_state == CONNECTED_MECHANICS_RUN_FAULTED &&
            context.command_system.last_result == CONNECTED_MECHANICS_COMMAND_RESULT_REJECTED,
        "Play cannot conceal a frame fault");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_enqueue_current_revision(
        &context, CONNECTED_MECHANICS_COMMAND_RESET));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.command_system.run_state == CONNECTED_MECHANICS_RUN_PAUSED &&
            context.command_system.frame_stage == CONNECTED_MECHANICS_FRAME_STAGE_NONE,
        "Reset is the explicit recovery boundary after a fault");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_control_shutdown(&context)));
}

int main(void) {
    CmsTestSuite suite;

    cms_test_suite_init(&suite, "CMS-F3 simulation runtime contracts");
    test_fixed_tick_order_and_substeps(&suite);
    test_pause_step_and_reset(&suite);
    test_retained_backlog_and_exact_offline_horizon(&suite);
    test_trace_emit_and_finalize(&suite);
    test_rejected_dynamic_frame_preserves_renderable_runtime(&suite);
    test_command_payload_queue_and_fault_recovery(&suite);
    return cms_test_suite_finish(&suite);
}
