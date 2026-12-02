#include "connected_mechanics_sim/mechanics/mechanics_scalable_world.h"
#include "test_support/test_harness.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/runtime/sim_transaction.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid_presentation.h"
#include "connected_mechanics_sim/mechanics/mechanics_mixed_contact.h"
#include <float.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Capture all continuation-relevant buffers and scalar metadata independently
 * of the implementation's checkpoint helper. Pointer ownership is stable. */
static size_t capture_world(const ConnectedMechanicsScalableClothWorld *w, unsigned char *out) {
    size_t at = 0u;
#define CAPTURE(pointer, count) do { \
    size_t n = (count) * sizeof(*(pointer)); \
    if (out != NULL) memcpy(out + at, (pointer), n); \
    at += n; \
} while (0)
    CAPTURE(w, 1u);
    CAPTURE(w->points, w->point_count);
    CAPTURE(w->constraints, w->constraint_count);
    CAPTURE(w->inverse_masses_per_kg, w->point_count);
    CAPTURE(w->solver_delta_x_m, w->point_count);
    CAPTURE(w->solver_delta_y_m, w->point_count);
    CAPTURE(w->excluded_pair_keys, w->excluded_pair_count);
    CAPTURE(w->cell_entries, w->point_count);
    CAPTURE(w->cell_sort_scratch, w->point_count);
    CAPTURE(w->cell_runs, w->point_count);
#undef CAPTURE
    return at;
}

static void test_direct_rejection(CmsTestSuite *suite) {
    ConnectedMechanicsScalableClothSource source;
    ConnectedMechanicsScalableClothWorld world;
    unsigned char *before, *after;
    size_t n;
    connected_mechanics_sim_scalable_cloth_world_init(&world);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_preset_at(0u, &source));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_compile(&source, &world));
    world.points[34].x_m = world.points[33].x_m;
    world.points[34].y_m = world.points[33].y_m;
    world.points[34].previous_x_m = world.points[33].previous_x_m = world.points[33].x_m;
    world.points[34].previous_y_m = world.points[33].previous_y_m = world.points[33].y_m;
    n = capture_world(&world, NULL);
    before = malloc(n); after = malloc(n);
    CMS_TEST_REQUIRE(suite, before != NULL && after != NULL);
    (void)capture_world(&world, before);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_validate(&world));
    for (size_t attempt = 0u; attempt < 2u; ++attempt) {
        CMS_TEST_CHECK(suite, !connected_mechanics_sim_scalable_cloth_world_step(&world, 1.0 / 480.0));
        (void)capture_world(&world, after);
        CMS_TEST_CHECK_MSG(suite, memcmp(before, after, n) == 0,
            "coincident-endpoint rejection preserves points, prior positions, lambdas, scratch, contact, counters and time");
    }
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_reset(&world));
    CMS_TEST_CHECK(suite, connected_mechanics_sim_scalable_cloth_world_step(&world, 1.0 / 480.0));
    free(before); free(after);
    connected_mechanics_sim_scalable_cloth_world_destroy(&world);
    connected_mechanics_sim_scalable_cloth_world_destroy(&world);
}


static void initialize_cloth(CmsTestSuite *suite, ConnectedMechanicsAppContext *c, size_t preset) {
    connected_mechanics_sim_app_context_init(c);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_preset_at(preset,
        &c->project_session.document.scalable_cloth_source));
    c->project_session.document.active_system = CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH;
    c->project_session.document.scalable_cloth_source_present = true;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_initialize(c)));
}

static void shutdown_context(CmsTestSuite *suite, ConnectedMechanicsAppContext *c) {
    connected_mechanics_sim_scalable_cloth_session_shutdown(c);
    CMS_TEST_CHECK(suite, connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_shutdown(c)));
}

static void test_late_prediction_and_replay(CmsTestSuite *suite) {
    for (size_t preset = 0u; preset < 4u; ++preset) {
        ConnectedMechanicsAppContext c, replay;
        unsigned char *before, *after;
        size_t n;
        initialize_cloth(suite, &c, preset); initialize_cloth(suite, &replay, preset);
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_step(&c.scalable_cloth_world, 1.0/480.0));
        n = capture_world(&c.scalable_cloth_world, NULL); before = malloc(n); after = malloc(n);
        CMS_TEST_REQUIRE(suite, before != NULL && after != NULL);
        size_t last = c.scalable_cloth_world.point_count - 1u;
        c.scalable_cloth_world.points[last].x_m = DBL_MAX;
        c.scalable_cloth_world.points[last].previous_x_m = -DBL_MAX;
        (void)capture_world(&c.scalable_cloth_world, before);
        CMS_TEST_CHECK(suite, !connected_mechanics_sim_scalable_cloth_world_step(&c.scalable_cloth_world, 1.0/480.0));
        (void)capture_world(&c.scalable_cloth_world, after);
        CMS_TEST_CHECK_MSG(suite, memcmp(before, after, n) == 0, "late prediction failure restores all earlier point predictions and prior accepted step diagnostics");
        CMS_TEST_CHECK(suite, !connected_mechanics_sim_scalable_cloth_world_step(&c.scalable_cloth_world, NAN));
        (void)capture_world(&c.scalable_cloth_world, after);
        CMS_TEST_CHECK(suite, memcmp(before, after, n) == 0);
        free(before); free(after);
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_reset(&c)));
        ConnectedMechanicsOfflineHorizonReceipt a, b;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_run_offline_horizon(&c, 24u, &a)));
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_run_offline_horizon(&replay, 24u, &b)));
        CMS_TEST_CHECK(suite, a.exact && a.final_state_digest == b.final_state_digest && c.scalable_cloth_world.step_count == 96u);
        shutdown_context(suite, &c); shutdown_context(suite, &replay);
    }
}

/* Faults run inside core_sim through the same frame adapter as control. The
 * wrappers execute real passes and reject only after observable earlier work. */
static uint32_t rejection_tick;
static bool numeric_cloth_failure;
static bool rejecting_substeps(void *user, const CoreSimTickContext *tick, CoreSimPassOutcome *outcome) {
    ConnectedMechanicsAppContext *c = user;
    const CoreSimPassDescriptor *real = &connected_mechanics_sim_pass_order()->passes[1];
    if (tick->tick_index_in_frame < rejection_tick) return real->run(user, tick, outcome);
    if (numeric_cloth_failure) {
        core_sim_pass_outcome_init(outcome, CONNECTED_MECHANICS_SIM_PASS_SUBSTEPS);
        if (!connected_mechanics_sim_scalable_cloth_session_step(c, tick->dt_seconds/4.0)) return false;
        c->mechanics_substeps_executed += 1u;
        size_t last = c->scalable_cloth_world.point_count - 1u;
        c->scalable_cloth_world.points[last].x_m = DBL_MAX;
        c->scalable_cloth_world.points[last].previous_x_m = -DBL_MAX;
        bool accepted = connected_mechanics_sim_scalable_cloth_session_step(c, tick->dt_seconds/4.0);
        outcome->message = "test late numeric rejection";
        return accepted;
    }
    if (!real->run(user, tick, outcome)) return false;
    outcome->message = "test rejection after real solver work";
    return false;
}

static bool advance_with_late_rejection(ConnectedMechanicsAppContext *c, uint32_t tick, bool numeric) {
    CoreSimPassDescriptor passes[3];
    memcpy(passes, connected_mechanics_sim_pass_order()->passes, sizeof(passes));
    passes[1].run = rejecting_substeps;
    CoreSimPassOrder order = {passes, 3u};
    rejection_tick = tick; numeric_cloth_failure = numeric;
    return connected_mechanics_sim_frame_advance(c, c->sim_loop.policy.fixed_dt_seconds * 3.5, &order);
}

static void test_cloth_frame_boundaries(CmsTestSuite *suite) {
    for (uint32_t tick = 0u; tick < 2u; ++tick) {
        ConnectedMechanicsAppContext c;
        initialize_cloth(suite, &c, 0u);
        connected_mechanics_sim_control_play(&c);
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_advance(&c, c.sim_loop.policy.fixed_dt_seconds * 1.5)));
        CoreSimLoopState loop = c.sim_loop;
        ConnectedMechanicsTimeDiagnostics time = c.time_diagnostics;
        CoreSimFrameRecord record = c.last_sim_record;
        uint64_t substeps = c.mechanics_substeps_executed;
        size_t n = capture_world(&c.scalable_cloth_world, NULL);
        unsigned char *before = malloc(n), *after = malloc(n);
        CMS_TEST_REQUIRE(suite, before != NULL && after != NULL);
        (void)capture_world(&c.scalable_cloth_world, before);
        ConnectedMechanicsScalableClothRenderView view = *connected_mechanics_sim_scalable_cloth_render_snapshot(&c.scalable_cloth_publisher);
        size_t points_n = view.point_count * sizeof(*view.points), links_n = view.link_count * sizeof(*view.links);
        void *points = malloc(points_n), *links = malloc(links_n);
        CMS_TEST_REQUIRE(suite, points != NULL && links != NULL);
        memcpy(points, view.points, points_n); memcpy(links, view.links, links_n);
        CMS_TEST_CHECK(suite, !advance_with_late_rejection(&c, tick, true));
        (void)capture_world(&c.scalable_cloth_world, after);
        CMS_TEST_CHECK(suite, memcmp(before, after, n) == 0);
        CMS_TEST_CHECK(suite, c.sim_loop.tick_index == loop.tick_index && c.sim_loop.frame_index == loop.frame_index &&
            c.sim_loop.simulation_time_seconds == loop.simulation_time_seconds && c.sim_loop.accumulator_seconds == loop.accumulator_seconds &&
            c.sim_loop.paused && !c.sim_loop.single_step_requested && c.mechanics_substeps_executed == substeps);
        CMS_TEST_CHECK(suite, memcmp(&time, &c.time_diagnostics, sizeof(time)) == 0 && memcmp(&record, &c.last_sim_record, sizeof(record)) == 0);
        const ConnectedMechanicsScalableClothRenderView *after_view = connected_mechanics_sim_scalable_cloth_render_snapshot(&c.scalable_cloth_publisher);
        CMS_TEST_CHECK(suite, memcmp(&view, after_view, sizeof(view)) == 0 && memcmp(points, after_view->points, points_n) == 0 && memcmp(links, after_view->links, links_n) == 0);
        CMS_TEST_CHECK(suite, c.last_sim_outcome.ticks_executed == 0u && c.last_sim_outcome.simulation_time_advanced_seconds == 0.0 &&
            c.advance_diagnostics.attempted_ticks_completed == tick && c.advance_diagnostics.attempted_substeps_completed == (uint64_t)tick * 4u + 1u &&
            c.advance_diagnostics.accepted_tick == loop.tick_index && c.advance_diagnostics.failed_stage == CONNECTED_MECHANICS_ADVANCE_SOLVE);
        free(before); free(after); free(points); free(links);
        shutdown_context(suite, &c);
    }
}

static void test_publish_and_offline_rejection(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext c;
    ConnectedMechanicsOfflineHorizonReceipt receipt;
    initialize_cloth(suite, &c, 0u);
    uint64_t digest = connected_mechanics_sim_scalable_cloth_world_state_digest(&c.scalable_cloth_world);
    ConnectedMechanicsScalableClothRenderView view = *connected_mechanics_sim_scalable_cloth_render_snapshot(&c.scalable_cloth_publisher);
    size_t capacity = c.scalable_cloth_publisher.point_capacity;
    c.scalable_cloth_publisher.point_capacity = 0u;
    connected_mechanics_sim_control_request_single_step(&c);
    CMS_TEST_CHECK(suite, !connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_advance(&c, 0.0)));
    CMS_TEST_CHECK(suite, c.advance_diagnostics.failed_stage == CONNECTED_MECHANICS_ADVANCE_PUBLISH &&
        c.advance_diagnostics.attempted_ticks_completed == 1u && c.advance_diagnostics.attempted_substeps_completed == 4u &&
        c.sim_loop.tick_index == 0u && c.scalable_cloth_world.step_count == 0u &&
        connected_mechanics_sim_scalable_cloth_world_state_digest(&c.scalable_cloth_world) == digest &&
        memcmp(&view, connected_mechanics_sim_scalable_cloth_render_snapshot(&c.scalable_cloth_publisher), sizeof(view)) == 0 &&
        c.command_system.run_state == CONNECTED_MECHANICS_RUN_FAULTED);
    c.scalable_cloth_publisher.point_capacity = capacity;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_enqueue_current_revision(&c, CONNECTED_MECHANICS_COMMAND_RESET));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&c));
    CMS_TEST_CHECK(suite, c.command_system.run_state == CONNECTED_MECHANICS_RUN_PAUSED && c.advance_diagnostics.failed_stage == CONNECTED_MECHANICS_ADVANCE_NONE);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_run_offline_horizon(&c, 2u, &receipt)));
    CMS_TEST_CHECK(suite, receipt.exact && receipt.executed_ticks == 2u);
    size_t last = c.scalable_cloth_world.point_count - 1u;
    c.scalable_cloth_world.points[last].x_m = DBL_MAX; c.scalable_cloth_world.points[last].previous_x_m = -DBL_MAX;
    CMS_TEST_CHECK(suite, !connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_run_offline_horizon(&c, 3u, &receipt)));
    CMS_TEST_CHECK(suite, !receipt.exact && receipt.executed_ticks == 0u && receipt.start_tick == 2u && receipt.end_tick == 2u &&
        !c.time_diagnostics.last_offline_exact && c.time_diagnostics.last_offline_requested_ticks == 3u &&
        c.time_diagnostics.last_offline_executed_ticks == 0u && c.sim_loop.tick_index == 2u);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_enqueue_current_revision(&c, CONNECTED_MECHANICS_COMMAND_RESET));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&c));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_enqueue_current_revision(&c, CONNECTED_MECHANICS_COMMAND_STEP));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&c));
    CMS_TEST_CHECK(suite, c.sim_loop.tick_index == 1u && c.scalable_cloth_world.step_count == 4u && c.command_system.run_state == CONNECTED_MECHANICS_RUN_PAUSED);
    shutdown_context(suite, &c);
}

static void test_original_frame_boundaries(CmsTestSuite *suite) {
    const char *ids[] = {"vertical_spring_weight_v1", "rigid_pulley_counterweight_v1", "mixed_circle_patch_v1"};
    for (size_t family = 0u; family < 3u; ++family) {
        ConnectedMechanicsAppContext c;
        connected_mechanics_sim_app_context_init(&c);
        if (family > 0u) {
            const ConnectedMechanicsMechanicsPreset *preset = connected_mechanics_sim_mechanics_preset_find(ids[family]);
            CMS_TEST_REQUIRE(suite, preset != NULL && preset->rigid_seed != NULL && preset->rigid_seed(&c.rigid_world));
            if (preset->seed != NULL) {
                CMS_TEST_REQUIRE(suite, preset->seed(&c.dynamic_assembly));
            } else {
                CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_world_reset(&c.rigid_world,
                    &c.rigid_world_state, &c.rigid_world_diagnostics));
                CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_sync_visual_proxy(preset->id,
                    &c.rigid_world, &c.rigid_world_state, &c.dynamic_assembly, &c.dynamic_runtime));
            }
            c.rigid_published = true;
            if (family == 2u) {
                CMS_TEST_REQUIRE(suite, connected_mechanics_sim_mixed_scene2d_from_domains("p1_mixed", "P1 mixed",
                    &c.dynamic_assembly, &c.rigid_world, &c.project_session.document.mixed_scene));
                (void)snprintf(c.project_session.document.mixed_scene.derived_from_preset_id,
                    sizeof(c.project_session.document.mixed_scene.derived_from_preset_id), "%s", ids[family]);
                CMS_TEST_REQUIRE(suite, connected_mechanics_sim_coupling_configure_preset(&c.project_session.document.mixed_scene));
                c.project_session.document.mixed_scene_present = true;
            }
        }
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_initialize(&c)));
        connected_mechanics_sim_control_play(&c);
        ConnectedMechanicsAppContext *before = malloc(sizeof(c));
        CMS_TEST_REQUIRE(suite, before != NULL); *before = c;
        CMS_TEST_CHECK(suite, !advance_with_late_rejection(&c, 1u, false));
#define SAME(field) CMS_TEST_CHECK(suite, memcmp(&c.field, &before->field, sizeof(c.field)) == 0)
        SAME(dynamic_assembly); SAME(dynamic_runtime); SAME(dynamic_world); SAME(dynamic_world_state);
        SAME(dynamic_world_scratch); SAME(dynamic_world_diagnostics); SAME(rigid_world); SAME(rigid_world_state);
        SAME(rigid_world_diagnostics); SAME(mechanics_comparison); SAME(time_diagnostics);
#undef SAME
        CMS_TEST_CHECK(suite, c.sim_loop.tick_index == 0u && c.sim_loop.simulation_time_seconds == 0.0 &&
            c.mechanics_substeps_executed == 0u && c.advance_diagnostics.attempted_ticks_completed == 1u &&
            c.advance_diagnostics.attempted_substeps_completed == 8u && c.sim_loop.paused);
        free(before); shutdown_context(suite, &c);
    }
}

/* Independent audit checks: preparation/cadence rejection and failure after
 * physics acceptance must report different retained/accepted identities. */
static void test_non_solver_failure_stages(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext c;
    initialize_cloth(suite, &c, 0u);
    ConnectedMechanicsOfflineHorizonReceipt receipt;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_control_run_offline_horizon(&c, 2u, &receipt)));
    uint64_t digest = receipt.final_state_digest;
    CoreSimFrameRecord record = c.last_sim_record;
    connected_mechanics_sim_control_play(&c);
    c.sim_loop.accumulator_seconds = c.sim_loop.policy.fixed_dt_seconds / 2.0;
    CMS_TEST_CHECK(suite, !connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_control_advance(&c, NAN)));
    CMS_TEST_CHECK_MSG(suite, c.advance_diagnostics.failed_stage == CONNECTED_MECHANICS_ADVANCE_CADENCE &&
        c.advance_diagnostics.attempted_ticks_completed == 0u && c.sim_loop.tick_index == 2u &&
        c.sim_loop.accumulator_seconds == c.sim_loop.policy.fixed_dt_seconds / 2.0 &&
        c.command_system.run_state == CONNECTED_MECHANICS_RUN_FAULTED &&
        connected_mechanics_sim_scalable_cloth_world_state_digest(&c.scalable_cloth_world) == digest &&
        memcmp(&record, &c.last_sim_record, sizeof(record)) == 0,
        "invalid cadence input retains accepted state, prior record and backlog");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_reset(&c)));
    ConnectedMechanicsScalableClothSource source = c.project_session.document.scalable_cloth_source;
    c.project_session.document.scalable_cloth_source.tier = CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_B;
    connected_mechanics_sim_control_request_single_step(&c);
    digest = connected_mechanics_sim_scalable_cloth_world_state_digest(&c.scalable_cloth_world);
    CMS_TEST_CHECK(suite, !connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_advance(&c, 0.0)));
    CMS_TEST_CHECK_MSG(suite, c.advance_diagnostics.failed_stage == CONNECTED_MECHANICS_ADVANCE_PREPARE &&
        c.last_sim_outcome.ticks_executed == 0u && c.sim_loop.tick_index == 0u &&
        !c.sim_loop.single_step_requested && c.command_system.run_state == CONNECTED_MECHANICS_RUN_FAULTED &&
        connected_mechanics_sim_scalable_cloth_world_state_digest(&c.scalable_cloth_world) == digest,
        "unsupported source preparation retains runtime and consumes failed step without implicit retry");
    c.project_session.document.scalable_cloth_source = source;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_enqueue_current_revision(&c, CONNECTED_MECHANICS_COMMAND_RESET));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&c));
    /* Finalized trace is a real trace rejection, after a valid physics frame. */
    c.sim_trace.finalized = true;
    connected_mechanics_sim_control_request_single_step(&c);
    CMS_TEST_CHECK(suite, !connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_advance(&c, 0.0)));
    const ConnectedMechanicsScalableClothRenderView *view =
        connected_mechanics_sim_scalable_cloth_render_snapshot(&c.scalable_cloth_publisher);
    CMS_TEST_CHECK_MSG(suite, c.advance_diagnostics.failed_stage == CONNECTED_MECHANICS_ADVANCE_TRACE &&
        c.advance_diagnostics.accepted_tick == 1u && c.sim_loop.tick_index == 1u &&
        c.last_sim_outcome.ticks_executed == 1u && c.last_sim_record.tick_index_after == 1u &&
        c.advance_diagnostics.rejected_frame_count == 0u && c.scalable_cloth_world.step_count == 4u &&
        view != NULL && view->step_count == 4u &&
        view->state_digest == connected_mechanics_sim_scalable_cloth_world_state_digest(&c.scalable_cloth_world) &&
        c.command_system.run_state == CONNECTED_MECHANICS_RUN_FAULTED,
        "trace failure retains accepted physics, clock, record and published state instead of claiming rollback");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_enqueue_current_revision(&c, CONNECTED_MECHANICS_COMMAND_RESET));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&c));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_enqueue_current_revision(&c, CONNECTED_MECHANICS_COMMAND_STEP));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&c));
    CMS_TEST_CHECK(suite, c.sim_loop.tick_index == 1u && c.advance_diagnostics.failed_stage == CONNECTED_MECHANICS_ADVANCE_NONE);
    shutdown_context(suite, &c);
}

int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "CMS P1 accepted-state contracts");
    test_non_solver_failure_stages(&suite);
    test_direct_rejection(&suite);
    test_late_prediction_and_replay(&suite);
    test_cloth_frame_boundaries(&suite);
    test_publish_and_offline_rejection(&suite);
    test_original_frame_boundaries(&suite);
    return cms_test_suite_finish(&suite);
}
