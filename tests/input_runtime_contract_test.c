#include "connected_mechanics_sim/input/input.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/runtime/interactive_input.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/runtime/runtime_policy.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/ui/workspace_visual.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "test_support/test_harness.h"

#include <math.h>
#include <string.h>

static ConnectedMechanicsRawInput raw_key(
    const char *trigger,
    bool text_entry_active) {
    ConnectedMechanicsRawInput input;

    memset(&input, 0, sizeof(input));
    input.kind = CONNECTED_MECHANICS_INPUT_KEY;
    input.text_entry_active = text_entry_active;
    (void)strcpy(input.trigger, trigger);
    return input;
}

static ConnectedMechanicsRawInput raw_pointer(
    ConnectedMechanicsInputTarget target,
    bool over_splitter) {
    ConnectedMechanicsRawInput input;

    memset(&input, 0, sizeof(input));
    input.kind = CONNECTED_MECHANICS_INPUT_POINTER_PRIMARY;
    input.focused_target = target;
    input.pointer_over_splitter = over_splitter;
    return input;
}

static void initialize_system(
    CmsTestSuite *suite,
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsResult result;

    connected_mechanics_sim_app_context_init(context);
    result = connected_mechanics_sim_control_initialize(context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_runtime_policy_initialize(context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_input_initialize(context));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_initialize(context));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_viewport_initialize(context));
    connected_mechanics_sim_input_begin_frame(context);
}

static void shutdown_system(
    CmsTestSuite *suite,
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsResult result =
        connected_mechanics_sim_control_shutdown(context);
    connected_mechanics_sim_viewport_shutdown(context);
    connected_mechanics_sim_workspace_shutdown(context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    connected_mechanics_sim_runtime_policy_shutdown(context);
}

static bool project_dynamic_node(
    const ConnectedMechanicsAppContext *context,
    const CorePaneLeafRect *center,
    uint32_t index,
    double *out_x,
    double *out_y) {
    CoreViewport3DState camera = context->viewport.camera;
    double depth;
    const ConnectedMechanicsDynamicRuntime *runtime = context->dynamic_edit_mode
        ? &context->dynamic_draft_runtime : &context->dynamic_runtime;
    camera.scale_px_per_world_unit *= context->viewport.device_scale;
    return connected_mechanics_sim_viewport_project(
        &camera,
        (CoreViewport3DVec3d){runtime->nodes[index].position_x_m,
                               runtime->nodes[index].position_y_m, 0.0},
        center->rect.x + center->rect.width * 0.5,
        center->rect.y + center->rect.height * 0.52,
        out_x,
        out_y,
        &depth);
}

static double spring_property_value(
    const ConnectedMechanicsSpringDamper *connector,
    ConnectedMechanicsSpringProperty property) {
    if (connector == NULL) return NAN;
    switch (property) {
        case CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH:
            return connector->rest_length_m;
        case CONNECTED_MECHANICS_SPRING_PROPERTY_STIFFNESS:
            return connector->stiffness_n_per_m;
        case CONNECTED_MECHANICS_SPRING_PROPERTY_DAMPING:
            return connector->damping_n_s_per_m;
        default:
            return NAN;
    }
}

static void test_text_capture_blocks_global(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsRawInput input = raw_key("Space", true);

    initialize_system(suite, &context);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_input_intake(&context, &input));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_input_process(&context));
    CMS_TEST_REQUIRE(suite, context.input.outcome_count == 1U);
    CMS_TEST_CHECK_MSG(
        suite,
        context.input.outcomes[0].route ==
            CONNECTED_MECHANICS_ROUTE_TEXT_CAPTURE,
        "text capture has precedence");
    CMS_TEST_CHECK_MSG(
        suite,
        !context.input.outcomes[0].consumed,
        "blocked shortcut is not executed");
    CMS_TEST_CHECK_MSG(suite, context.sim_loop.paused, "transport remains paused");
    shutdown_system(suite, &context);
}

static void test_global_focused_fallback_precedence(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsRawInput global = raw_key("Space", false);
    ConnectedMechanicsRawInput focused = raw_pointer(
        CONNECTED_MECHANICS_INPUT_TARGET_VIEWPORT,
        false);
    ConnectedMechanicsRawInput fallback = raw_pointer(
        CONNECTED_MECHANICS_INPUT_TARGET_NONE,
        false);

    initialize_system(suite, &context);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_input_intake(&context, &global));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_input_intake(&context, &focused));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_input_intake(&context, &fallback));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_input_process(&context));
    CMS_TEST_REQUIRE(suite, context.input.outcome_count == 3U);
    CMS_TEST_CHECK_MSG(
        suite,
        context.input.outcomes[0].route ==
            CONNECTED_MECHANICS_ROUTE_GLOBAL,
        "global route first");
    CMS_TEST_CHECK_MSG(
        suite,
        context.input.outcomes[1].route ==
            CONNECTED_MECHANICS_ROUTE_FOCUSED,
        "focused route second");
    CMS_TEST_CHECK_MSG(
        suite,
        context.input.outcomes[2].route ==
            CONNECTED_MECHANICS_ROUTE_FALLBACK,
        "fallback route last");
    CMS_TEST_CHECK_MSG(
        suite,
        context.runtime_policy.mode ==
            CONNECTED_MECHANICS_RUNTIME_ACTIVE_SIMULATION,
        "global transport toggles active runtime");
    shutdown_system(suite, &context);
}

static void test_splitter_and_targeted_invalidation(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsRawInput splitter = raw_pointer(
        CONNECTED_MECHANICS_INPUT_TARGET_VIEWPORT,
        true);
    uint32_t dirty;

    initialize_system(suite, &context);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_input_intake(&context, &splitter));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_input_process(&context));
    dirty = connected_mechanics_sim_input_invalidate(&context);
    CMS_TEST_CHECK_MSG(
        suite,
        context.input.outcomes[0].route ==
            CONNECTED_MECHANICS_ROUTE_SPLITTER,
        "splitter wins over viewport");
    CMS_TEST_CHECK_MSG(
        suite,
        (dirty & CONNECTED_MECHANICS_INVALIDATE_LAYOUT) != 0U,
        "splitter dirties layout");
    CMS_TEST_CHECK_MSG(
        suite,
        (dirty & CONNECTED_MECHANICS_INVALIDATE_AUTHORED_SCENE) == 0U,
        "splitter does not dirty authored scene");
    shutdown_system(suite, &context);
}

static void test_paused_single_step_action(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsRawInput step = raw_key("Period", false);

    initialize_system(suite, &context);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_input_intake(&context, &step));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_input_process(&context));
    CMS_TEST_CHECK_MSG(suite, context.sim_loop.paused, "step remains paused");
    CMS_TEST_CHECK_MSG(
        suite,
        context.sim_loop.tick_index == 1U,
        "step routes one fixed tick");
    CMS_TEST_CHECK_MSG(
        suite,
        context.mechanics_substeps_executed == 4U,
        "step routes four app-owned substeps");
    shutdown_system(suite, &context);
}

static void test_viewport_navigation_event_adapter(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    const CorePaneLeafRect *center;
    SDL_Event event;
    ConnectedMechanicsInteractiveEventOutcome outcome;
    double azimuth_before;
    double target_x_before;
    double rendered_y_before;
    double rendered_y_after;
    double rendered_x;
    double rendered_depth;
    float two_d_pan_before;

    initialize_system(suite, &context);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_layout(&context, 1280u, 800u));
    center = connected_mechanics_sim_workspace_pane(
        &context, CONNECTED_MECHANICS_PANE_CENTER);
    CMS_TEST_REQUIRE(suite, center != NULL);
    two_d_pan_before = context.viewport.mechanics_2d.pan_x;
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_LEFT;
    event.button.x = (int)(center->rect.x + center->rect.width - 24.0f);
    event.button.y = (int)(center->rect.y + center->rect.height - 24.0f);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(
        suite,
        context.viewport.drag_active && !context.viewport.drag_orbit,
        "a blank focused 2D press starts a pan capture");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_viewport_project(
            &context.viewport.camera,
            (CoreViewport3DVec3d){0.0, 1.1, 0.0},
            center->rect.x + center->rect.width * 0.5f,
            center->rect.y + center->rect.height * 0.52f,
            &rendered_x,
            &rendered_y_before,
            &rendered_depth));
    event.type = SDL_MOUSEMOTION;
    event.motion.x += 22;
    event.motion.y += 12;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(
        suite,
        context.viewport.mechanics_2d.pan_x > two_d_pan_before &&
            outcome.redraw_requested &&
            connected_mechanics_sim_viewport_project(
                &context.viewport.camera,
                (CoreViewport3DVec3d){0.0, 1.1, 0.0},
                center->rect.x + center->rect.width * 0.5f,
                center->rect.y + center->rect.height * 0.52f,
                &rendered_x,
                &rendered_y_after,
                &rendered_depth) &&
            rendered_y_after > rendered_y_before,
        "SDL screen-down drag moves rendered 2D content down");
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONUP;
    event.button.button = SDL_BUTTON_LEFT;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
    two_d_pan_before = context.viewport.mechanics_2d.pan_x;
    memset(&event, 0, sizeof(event));
    event.type = SDL_KEYDOWN;
    event.key.keysym.sym = SDLK_v;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(
        suite,
        context.viewport.inspection_3d_active,
        "V enters movable 3D inspection mode through SDL adapter");
    azimuth_before = context.viewport.camera.orientation.azimuth_rad;
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_RIGHT;
    event.button.x = (int)(center->rect.x + center->rect.width * 0.5f);
    event.button.y = (int)(center->rect.y + center->rect.height * 0.5f);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(
        suite,
        context.viewport.drag_active && context.viewport.drag_orbit,
        "right mouse begins viewport orbit through SDL adapter");
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEMOTION;
    event.motion.x = (int)(center->rect.x + center->rect.width * 0.5f + 24.0f);
    event.motion.y = (int)(center->rect.y + center->rect.height * 0.5f + 8.0f);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(
        suite,
        context.viewport.camera.orientation.azimuth_rad != azimuth_before &&
            outcome.redraw_requested,
        "viewport drag changes shared camera and redraws");
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONUP;
    event.button.button = SDL_BUTTON_RIGHT;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(
        suite,
        !context.viewport.drag_active,
        "right mouse release ends viewport navigation");
    target_x_before = context.viewport.camera.target.x;
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_LEFT;
    event.button.x = (int)(center->rect.x + center->rect.width * 0.5f);
    event.button.y = (int)(center->rect.y + center->rect.height * 0.5f);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEMOTION;
    event.motion.x = (int)(center->rect.x + center->rect.width * 0.5f + 18.0f);
    event.motion.y = (int)(center->rect.y + center->rect.height * 0.5f + 12.0f);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(
        suite,
        context.viewport.camera.target.x != target_x_before,
        "middle drag pans the shared viewport center in 3D mode");
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONUP;
    event.button.button = SDL_BUTTON_LEFT;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
    memset(&event, 0, sizeof(event));
    event.type = SDL_KEYDOWN;
    event.key.keysym.sym = SDLK_v;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(
        suite,
        !context.viewport.inspection_3d_active &&
            fabs((double)context.viewport.mechanics_2d.pan_x -
                 (double)two_d_pan_before) < 0.0001,
        "V restores the independently panned 2D viewport after 3D inspection");
    shutdown_system(suite, &context);
}

static void test_runtime_modes_and_wait_policy(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsWaitPolicy policy;
    const CoreTimeNs now_ns = UINT64_C(1000000000);

    initialize_system(suite, &context);
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_runtime_mode_refresh(
            &context,
            false,
            false) == CONNECTED_MECHANICS_RUNTIME_IDLE_EDITOR,
        "paused quiet editor is idle");
    policy = connected_mechanics_sim_wait_policy(&context, now_ns);
    CMS_TEST_CHECK_MSG(
        suite,
        policy.should_wait &&
            policy.timeout_ms == CORE_WAKE_TIMEOUT_INFINITE,
        "idle editor blocks without deadline");

    context.runtime_policy.next_deadline_ns =
        now_ns + UINT64_C(2500000);
    policy = connected_mechanics_sim_wait_policy(&context, now_ns);
    CMS_TEST_CHECK_MSG(suite, policy.timeout_ms == 3U, "deadline rounds up");
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_runtime_mode_refresh(
            &context,
            true,
            false) == CONNECTED_MECHANICS_RUNTIME_INTERACTIVE_EDITOR,
        "interaction mode");
    policy = connected_mechanics_sim_wait_policy(&context, now_ns);
    CMS_TEST_CHECK_MSG(suite, !policy.should_wait, "interaction does not block");
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_runtime_mode_refresh(
            &context,
            false,
            true) == CONNECTED_MECHANICS_RUNTIME_BACKGROUND_WORK,
        "background mode");
    policy = connected_mechanics_sim_wait_policy(&context, now_ns);
    CMS_TEST_CHECK_MSG(
        suite,
        policy.should_wait && policy.timeout_ms == 50U,
        "background wait is bounded");

    connected_mechanics_sim_control_play(&context);
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_runtime_mode_refresh(
            &context,
            false,
            false) == CONNECTED_MECHANICS_RUNTIME_ACTIVE_SIMULATION,
        "playing simulation is active");
    shutdown_system(suite, &context);
}

static void test_input_wakes_idle_wait(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsRawInput input = raw_key("Cmd+S", false);
    ConnectedMechanicsWaitPolicy policy;
    CoreWakeWaitResult wait_result;

    initialize_system(suite, &context);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_input_intake(&context, &input));
    policy = connected_mechanics_sim_wait_policy(&context, 0U);
    wait_result = connected_mechanics_sim_runtime_wait(&context, policy);
    CMS_TEST_CHECK_MSG(
        suite,
        wait_result == CORE_WAKE_WAIT_SIGNALED,
        "input signal wakes idle wait");
    shutdown_system(suite, &context);
}

static void test_live_sdl_adapter_preserves_ir1(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsInteractiveEventOutcome outcome;
    const CorePaneLeafRect *top;
    const CorePaneLeafRect *center;
    const CorePaneSplitterHit *hit;
    KitRenderRect play_rect;
    KitRenderRect apply_rect;
    KitRenderRect revert_rect;
    SDL_Event event;
    float drag_x;
    float drag_y;
    double mass_x;
    double mass_y;
    double mass_depth;
    uint32_t repeat;

    initialize_system(suite, &context);
    top = connected_mechanics_sim_workspace_pane(
        &context,
        CONNECTED_MECHANICS_PANE_TOP);
    CMS_TEST_REQUIRE(suite, top != NULL);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_ui_control_rect(
            top,
            CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE,
            &play_rect));
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_LEFT;
    event.button.x = (Sint32)(play_rect.x + play_rect.width * 0.5f);
    event.button.y = (Sint32)(play_rect.y + play_rect.height * 0.5f);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context,
            &event,
            &outcome));
    event.type = SDL_MOUSEBUTTONUP;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite, outcome.redraw_requested, "toolbar click redraws");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite, !context.sim_loop.paused, "toolbar click plays");
    CMS_TEST_CHECK_MSG(
        suite,
        context.input.outcomes[0].route ==
            CONNECTED_MECHANICS_ROUTE_FALLBACK,
        "toolbar click crosses IR1 before control activation");

    cms_ui_controls_cancel(&context); /* Explicitly exercise the unfocused global shortcut. */
    memset(&event, 0, sizeof(event));
    event.type = SDL_KEYDOWN;
    event.key.keysym.sym = SDLK_SPACE;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context,
            &event,
            &outcome));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite, context.sim_loop.paused, "Space pauses through IR1");
    CMS_TEST_CHECK(suite, context.command_system.run_state == CONNECTED_MECHANICS_RUN_PAUSED);
    CMS_TEST_CHECK_MSG(
        suite,
        context.input.outcomes[0].route == CONNECTED_MECHANICS_ROUTE_GLOBAL,
        "Space takes global IR1 route");

    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(
        top, CONNECTED_MECHANICS_WORKSPACE_CONTROL_APPLY, &apply_rect));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(
        top, CONNECTED_MECHANICS_WORKSPACE_CONTROL_REVERT, &revert_rect));
    for (repeat = 0u; repeat < 12u; ++repeat) {
        memset(&event, 0, sizeof(event));
        event.type = SDL_MOUSEBUTTONDOWN;
        event.button.button = SDL_BUTTON_LEFT;
        event.button.x = (Sint32)(repeat & 1u
            ? revert_rect.x + revert_rect.width * 0.5f
            : apply_rect.x + apply_rect.width * 0.5f);
        event.button.y = (Sint32)(repeat & 1u
            ? revert_rect.y + revert_rect.height * 0.5f
            : apply_rect.y + apply_rect.height * 0.5f);
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
        event.type = SDL_MOUSEBUTTONUP;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome));
    }
    CMS_TEST_CHECK_MSG(suite,
        !context.dynamic_edit_mode && context.sim_loop.paused,
        "repeated inactive Apply and Revert clicks cannot terminate the input loop");

    center = connected_mechanics_sim_workspace_pane(
        &context, CONNECTED_MECHANICS_PANE_CENTER);
    CMS_TEST_REQUIRE(suite, center != NULL && context.dynamic_published);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_viewport_project(
        &context.viewport.camera,
        (CoreViewport3DVec3d){context.dynamic_runtime.nodes[1].position_x_m,
                               context.dynamic_runtime.nodes[1].position_y_m, 0.0},
        center->rect.x + center->rect.width * 0.5,
        center->rect.y + center->rect.height * 0.52,
        &mass_x, &mass_y, &mass_depth));
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_LEFT;
    event.button.x = (Sint32)mass_x;
    event.button.y = (Sint32)mass_y;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite,
        outcome.redraw_requested && context.workspace.dynamic_selected_node_index == 1u &&
            context.workspace.dynamic_selected_connector_index == UINT32_MAX,
        "Inspect-mode SDL click selects the published dynamic mass");
    CMS_TEST_CHECK_MSG(suite,
        context.input.outcomes[0].route == CONNECTED_MECHANICS_ROUTE_FOCUSED,
        "dynamic mass selection stays in the focused viewport route");
    (void)mass_depth;

    hit = &context.workspace.splitter_hits[2];
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_LEFT;
    event.button.x = (Sint32)(
        hit->splitter_bounds.x + hit->splitter_bounds.width * 0.5f);
    event.button.y = (Sint32)(
        hit->splitter_bounds.y + hit->splitter_bounds.height * 0.5f);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context,
            &event,
            &outcome));
    CMS_TEST_CHECK_MSG(
        suite,
        context.workspace.splitter.drag_active != 0,
        "splitter press begins drag after IR1");
    CMS_TEST_CHECK_MSG(
        suite,
        context.input.outcomes[0].route ==
            CONNECTED_MECHANICS_ROUTE_SPLITTER,
        "splitter route wins in live adapter");

    drag_x = context.workspace.splitter.drag_last_x;
    drag_y = context.workspace.splitter.drag_last_y;
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEMOTION;
    event.motion.x = (Sint32)drag_x;
    event.motion.y = (Sint32)drag_y;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context,
            &event,
            &outcome));
    CMS_TEST_CHECK_MSG(
        suite,
        context.workspace.splitter.drag_active != 0,
        "duplicate drag motion remains a valid active interaction");

    if (hit->axis == CORE_PANE_AXIS_HORIZONTAL) {
        drag_x += 30.0f;
    } else {
        drag_y += 30.0f;
    }
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEMOTION;
    event.motion.x = (Sint32)drag_x;
    event.motion.y = (Sint32)drag_y;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context,
            &event,
            &outcome));
    CMS_TEST_CHECK_MSG(suite, outcome.redraw_requested, "live drag redraws");

    if (hit->axis == CORE_PANE_AXIS_HORIZONTAL) {
        drag_x = -100000.0f;
    } else {
        drag_y = -100000.0f;
    }
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEMOTION;
    event.motion.x = (Sint32)drag_x;
    event.motion.y = (Sint32)drag_y;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context,
            &event,
            &outcome));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context,
            &event,
            &outcome));
    CMS_TEST_CHECK_MSG(
        suite,
        context.workspace.splitter.drag_active != 0,
        "repeated constrained drag motion remains valid");

    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONUP;
    event.button.button = SDL_BUTTON_LEFT;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_interactive_handle_event(
            &context,
            &event,
            &outcome));
    CMS_TEST_CHECK_MSG(
        suite,
        context.workspace.splitter.drag_active == 0,
        "live splitter drag ends deterministically");
    shutdown_system(suite, &context);
}

static void test_toolbar_remains_routable_during_3d_inspection(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsInteractiveEventOutcome outcome;
    const CorePaneLeafRect *top;
    KitRenderRect play_rect;
    SDL_Event event;
    initialize_system(suite, &context);
    top = connected_mechanics_sim_workspace_pane(&context, CONNECTED_MECHANICS_PANE_TOP);
    CMS_TEST_REQUIRE(suite, top != NULL);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(
        top, CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE, &play_rect));
    memset(&event, 0, sizeof(event));
    event.type = SDL_KEYDOWN;
    event.key.keysym.sym = SDLK_v;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome));
    CMS_TEST_REQUIRE(suite, context.viewport.inspection_3d_active);
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_LEFT;
    event.button.x = (Sint32)(play_rect.x + play_rect.width * 0.5f);
    event.button.y = (Sint32)(play_rect.y + play_rect.height * 0.5f);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome));
    event.type = SDL_MOUSEBUTTONUP;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite,
        !context.sim_loop.paused && !context.viewport.drag_active && outcome.redraw_requested &&
            context.input.outcomes[0].route == CONNECTED_MECHANICS_ROUTE_FALLBACK,
        "3D inspection cannot swallow toolbar clicks outside the viewport");
    shutdown_system(suite, &context);
}

static void test_selected_spring_property_slider_contract(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsInteractiveEventOutcome outcome;
    ConnectedMechanicsSpringPropertyCandidate candidate;
    const CorePaneLeafRect *center;
    SDL_Event event;
    double anchor_x;
    double anchor_y;
    double mass_x;
    double mass_y;
    double applied_values[CONNECTED_MECHANICS_SPRING_PROPERTY_COUNT];
    ConnectedMechanicsSpringProperty property;

    initialize_system(suite, &context);
    center = connected_mechanics_sim_workspace_pane(&context, CONNECTED_MECHANICS_PANE_CENTER);
    CMS_TEST_REQUIRE(suite, center != NULL && context.dynamic_published);
    CMS_TEST_REQUIRE(suite, project_dynamic_node(&context, center, 0u, &anchor_x, &anchor_y));
    CMS_TEST_REQUIRE(suite, project_dynamic_node(&context, center, 1u, &mass_x, &mass_y));
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_LEFT;
    event.button.x = (Sint32)((anchor_x + mass_x) * 0.5);
    event.button.y = (Sint32)((anchor_y + mass_y) * 0.5);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.dynamic_selected_node_index == UINT32_MAX &&
            context.workspace.dynamic_selected_connector_index == 0u,
        "a real SDL spring press reaches the selected connector before Edit");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_edit(&context));
    for (property = CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH;
         property < CONNECTED_MECHANICS_SPRING_PROPERTY_COUNT;
         property = (ConnectedMechanicsSpringProperty)(property + 1)) {
        applied_values[property] = spring_property_value(
            &context.dynamic_assembly.connectors[0], property);
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_spring_property_candidate(
            connected_mechanics_sim_workspace_pane(&context, CONNECTED_MECHANICS_PANE_RIGHT),
            property, &candidate));
        memset(&event, 0, sizeof(event));
        event.type = SDL_MOUSEMOTION;
        event.motion.x = (Sint32)(candidate.bounds.x + candidate.bounds.width * 0.8f);
        event.motion.y = (Sint32)(candidate.bounds.y + candidate.bounds.height * 0.5f);
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome));
        CMS_TEST_CHECK_MSG(suite,
            context.workspace.dynamic_hovered_spring_property == property &&
                (property != CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH ||
                 !context.dynamic_draft_dirty),
            "Inspector motion exposes a non-mutating candidate for every selected-spring field");
        memset(&event, 0, sizeof(event));
        event.type = SDL_MOUSEBUTTONDOWN;
        event.button.button = SDL_BUTTON_LEFT;
        event.button.x = (Sint32)(candidate.bounds.x + candidate.bounds.width * 0.8f);
        event.button.y = (Sint32)(candidate.bounds.y + candidate.bounds.height * 0.5f);
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome));
        CMS_TEST_CHECK_MSG(suite,
            context.workspace.dynamic_dragged_spring_property == property &&
                context.dynamic_draft_dirty &&
                fabs(spring_property_value(&context.dynamic_draft_assembly.connectors[0], property) -
                     applied_values[property]) > 1e-9 &&
                fabs(spring_property_value(&context.dynamic_assembly.connectors[0], property) -
                     applied_values[property]) < 1e-9,
            "Inspector press shares the candidate and mutates only its draft field");
        memset(&event, 0, sizeof(event));
        event.type = SDL_MOUSEMOTION;
        event.motion.x = (Sint32)(candidate.bounds.x + candidate.bounds.width * 0.55f);
        event.motion.y = (Sint32)(candidate.bounds.y - 40.0f);
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome));
        memset(&event, 0, sizeof(event));
        event.type = SDL_MOUSEBUTTONUP;
        event.button.button = SDL_BUTTON_LEFT;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome));
        CMS_TEST_CHECK_MSG(suite,
            context.workspace.dynamic_dragged_spring_property ==
                CONNECTED_MECHANICS_SPRING_PROPERTY_NONE,
            "every selected-spring slider releases its active capture deterministically");
    }
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_apply_dynamic_draft(&context));
    for (property = CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH;
         property < CONNECTED_MECHANICS_SPRING_PROPERTY_COUNT;
         property = (ConnectedMechanicsSpringProperty)(property + 1)) {
        CMS_TEST_CHECK_MSG(suite,
            fabs(spring_property_value(&context.dynamic_assembly.connectors[0], property) -
                 applied_values[property]) > 1e-9 &&
                fabs(spring_property_value(
                         &context.project_session.document.dynamic_assembly.connectors[0], property) -
                     spring_property_value(&context.dynamic_assembly.connectors[0], property)) < 1e-9,
            "every selected-spring slider persists through the existing Apply project boundary");
    }
    shutdown_system(suite, &context);
}

static void test_dynamic_hover_press_rendered_space_contract(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsInteractiveEventOutcome outcome;
    const CorePaneLeafRect *center;
    const CorePaneLeafRect *top;
    KitRenderRect play_rect;
    SDL_Event event;
    ConnectedMechanicsDynamicHit hover;
    double mass_x;
    double mass_y;
    double anchor_x;
    double anchor_y;

    initialize_system(suite, &context);
    center = connected_mechanics_sim_workspace_pane(
        &context, CONNECTED_MECHANICS_PANE_CENTER);
    top = connected_mechanics_sim_workspace_pane(
        &context, CONNECTED_MECHANICS_PANE_TOP);
    CMS_TEST_REQUIRE(suite, center != NULL && top != NULL && context.dynamic_published);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_viewport_set_device_scale(&context, 2.0));
    CMS_TEST_REQUIRE(suite, project_dynamic_node(&context, center, 0u, &anchor_x, &anchor_y));
    CMS_TEST_REQUIRE(suite, project_dynamic_node(&context, center, 1u, &mass_x, &mass_y));

    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEMOTION;
    event.motion.x = (Sint32)mass_x;
    event.motion.y = (Sint32)mass_y;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    hover = context.workspace.dynamic_hover;
    CMS_TEST_CHECK_MSG(suite,
        hover.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_NODE && hover.index == 1u &&
            context.workspace.dynamic_selected_node_index == UINT32_MAX,
        "scale-2 SDL motion exposes a non-mutating dynamic-node candidate");

    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_LEFT;
    event.button.x = (Sint32)mass_x;
    event.button.y = (Sint32)mass_y;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.dynamic_selected_node_index == hover.index &&
            context.workspace.dynamic_selected_connector_index == UINT32_MAX,
        "scale-2 press consumes the same dynamic-node candidate reported by hover");

    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEMOTION;
    event.motion.x = (Sint32)((anchor_x + mass_x) * 0.5);
    event.motion.y = (Sint32)((anchor_y + mass_y) * 0.5);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.dynamic_hover.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTOR &&
            context.workspace.dynamic_hover.index == 0u,
        "dynamic connector hover uses the same rendered-space candidate resolver");

    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_edit(&context));
    CMS_TEST_REQUIRE(suite, project_dynamic_node(&context, center, 1u, &mass_x, &mass_y));
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEMOTION;
    event.motion.x = (Sint32)mass_x;
    event.motion.y = (Sint32)(mass_y - 38.0);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.dynamic_hover.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_LOAD_HANDLE &&
            context.workspace.dynamic_hover.index == 1u,
        "Edit-mode handle hover is visible before a drag begins");
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_LEFT;
    event.button.x = (Sint32)mass_x;
    event.button.y = (Sint32)(mass_y - 38.0);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.dynamic_drag_active &&
            context.workspace.dynamic_drag_mode == CONNECTED_MECHANICS_DYNAMIC_DRAG_LOAD,
        "load-handle press starts a visible editable drag");
    event.type = SDL_MOUSEMOTION;
    event.motion.x = (Sint32)(mass_x + 20.0);
    event.motion.y = (Sint32)(mass_y - 38.0);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite,
        context.dynamic_draft_dirty &&
            context.dynamic_draft_assembly.nodes[1].external_force_x_n > 0.0,
        "load-handle drag mutates only the edit draft at rendered scale");
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONUP;
    event.button.button = SDL_BUTTON_LEFT;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite, !context.workspace.dynamic_drag_active,
        "load-handle release ends the editable drag");
    {
        float force_x;
        float force_y;
        CMS_TEST_REQUIRE(suite,
            connected_mechanics_sim_workspace_force_handle_position(
                &context, 1u, &force_x, &force_y));
        CMS_TEST_CHECK_MSG(suite,
            fabs((double)force_x - (mass_x + 20.0)) < 1.0 &&
                fabs((double)force_y - (mass_y - 38.0)) < 1.0,
            "released force handle is reconstructed from the persisted draft force");
        memset(&event, 0, sizeof(event));
        event.type = SDL_MOUSEMOTION;
        event.motion.x = (Sint32)force_x;
        event.motion.y = (Sint32)force_y;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
        CMS_TEST_CHECK_MSG(suite,
            context.workspace.dynamic_hover.kind ==
                    CONNECTED_MECHANICS_DYNAMIC_HIT_LOAD_HANDLE &&
                context.workspace.dynamic_hover.index == 1u,
            "released force endpoint remains the same SDL hover and press candidate");
    }
    {
        double before_x = context.dynamic_draft_assembly.nodes[1].authored_x_m;
        float pan_before = context.viewport.mechanics_2d.pan_x;
        memset(&event, 0, sizeof(event));
        event.type = SDL_MOUSEBUTTONDOWN;
        event.button.button = SDL_BUTTON_LEFT;
        event.button.x = (Sint32)mass_x;
        event.button.y = (Sint32)mass_y;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
        event.type = SDL_MOUSEMOTION;
        event.motion.x = (Sint32)(mass_x + 12.0);
        event.motion.y = (Sint32)mass_y;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
        CMS_TEST_CHECK_MSG(suite,
            context.workspace.dynamic_drag_mode == CONNECTED_MECHANICS_DYNAMIC_DRAG_MOVE_NODE &&
                context.dynamic_draft_assembly.nodes[1].authored_x_m > before_x &&
                fabs((double)context.viewport.mechanics_2d.pan_x -
                     (double)pan_before) < 0.0001,
            "SDL body drag retains candidate capture instead of panning the 2D viewport");
        memset(&event, 0, sizeof(event));
        event.type = SDL_MOUSEBUTTONUP;
        event.button.button = SDL_BUTTON_LEFT;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
        CMS_TEST_REQUIRE(suite, project_dynamic_node(&context, center, 1u, &mass_x, &mass_y));
    }
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEMOTION;
    event.motion.x = (Sint32)(mass_x + 38.0);
    event.motion.y = (Sint32)mass_y;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.dynamic_hover.kind ==
                CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTION_HANDLE_DISABLED &&
            context.workspace.dynamic_hover.index == 1u,
        "one-mass fixture exposes an explicitly disabled connector handle");
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_LEFT;
    event.button.x = (Sint32)(mass_x + 38.0);
    event.button.y = (Sint32)mass_y;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite, !context.workspace.dynamic_drag_active,
        "disabled one-mass connector handle never begins a no-op drag");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_revert_dynamic_draft(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.dynamic_hover.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_NONE,
        "Edit exit clears stale dynamic hover");

    {
        ConnectedMechanicsDynamicAssembly chain;
        double lower_x;
        double lower_y;
        CMS_TEST_REQUIRE(suite,
            connected_mechanics_sim_dynamic_assembly_seed_two_mass_chain(&chain));
        CMS_TEST_REQUIRE(suite,
            connected_mechanics_sim_workspace_commit_dynamic_assembly(&context, &chain));
        CMS_TEST_REQUIRE(suite,
            connected_mechanics_sim_workspace_begin_dynamic_edit(&context));
        CMS_TEST_REQUIRE(suite, project_dynamic_node(&context, center, 2u, &lower_x, &lower_y));
        memset(&event, 0, sizeof(event));
        event.type = SDL_MOUSEBUTTONDOWN;
        event.button.button = SDL_BUTTON_LEFT;
        event.button.x = (Sint32)lower_x;
        event.button.y = (Sint32)lower_y;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
        memset(&event, 0, sizeof(event));
        event.type = SDL_MOUSEMOTION;
        event.motion.x = (Sint32)(lower_x + 38.0);
        event.motion.y = (Sint32)lower_y;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
        CMS_TEST_CHECK_MSG(suite,
            context.workspace.dynamic_hover.kind ==
                    CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTION_HANDLE,
            "two-mass chain exposes an enabled connector handle for its unjoined anchor");
        memset(&event, 0, sizeof(event));
        event.type = SDL_MOUSEBUTTONDOWN;
        event.button.button = SDL_BUTTON_LEFT;
        event.button.x = (Sint32)(lower_x + 38.0);
        event.button.y = (Sint32)lower_y;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
        CMS_TEST_REQUIRE(suite, project_dynamic_node(&context, center, 0u, &anchor_x, &anchor_y));
        memset(&event, 0, sizeof(event));
        event.type = SDL_MOUSEMOTION;
        event.motion.x = (Sint32)anchor_x;
        event.motion.y = (Sint32)anchor_y;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
        CMS_TEST_CHECK_MSG(suite,
            context.workspace.dynamic_drag_active &&
                context.workspace.dynamic_connection_target_index == 0u,
            "SDL connection drag previews the same eligible anchor it will commit");
        memset(&event, 0, sizeof(event));
        event.type = SDL_MOUSEBUTTONUP;
        event.button.button = SDL_BUTTON_LEFT;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
            &context, &event, &outcome));
        CMS_TEST_CHECK_MSG(suite,
            context.dynamic_draft_dirty &&
                context.dynamic_draft_assembly.connector_count == 3u,
            "SDL release creates the previewed two-mass-chain connector");
        CMS_TEST_REQUIRE(suite,
            connected_mechanics_sim_workspace_revert_dynamic_draft(&context));
    }

    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(
        top, CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE, &play_rect));
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEMOTION;
    event.motion.x = (Sint32)(play_rect.x + play_rect.width * 0.5f);
    event.motion.y = (Sint32)(play_rect.y + play_rect.height * 0.5f);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.hovered_control == CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE,
        "toolbar motion records the shared button hover state");
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_LEFT;
    event.button.x = (Sint32)(play_rect.x + play_rect.width * 0.5f);
    event.button.y = (Sint32)(play_rect.y + play_rect.height * 0.5f);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.pressed_control == CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE,
        "toolbar press records the shared button active state");
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONUP;
    event.button.button = SDL_BUTTON_LEFT;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.pressed_control == CONNECTED_MECHANICS_WORKSPACE_CONTROL_NONE,
        "toolbar release clears the transient pressed state");

    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEMOTION;
    event.motion.x = (Sint32)mass_x;
    event.motion.y = (Sint32)mass_y;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    CMS_TEST_REQUIRE(suite, context.workspace.dynamic_hover.kind != CONNECTED_MECHANICS_DYNAMIC_HIT_NONE);
    memset(&event, 0, sizeof(event));
    event.type = SDL_KEYDOWN;
    event.key.keysym.sym = SDLK_v;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(
        &context, &event, &outcome));
    CMS_TEST_CHECK_MSG(suite,
        context.viewport.inspection_3d_active &&
            context.workspace.dynamic_hover.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_NONE,
        "3D transition clears stale 2D dynamic hover");
    shutdown_system(suite, &context);
}

static void test_right_drag_in_2d_remains_live(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsInteractiveEventOutcome outcome;
    SDL_Event event;
    const CorePaneLeafRect *center;
    initialize_system(suite, &context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_layout(&context, 1280u, 800u));
    center = connected_mechanics_sim_workspace_pane(&context, CONNECTED_MECHANICS_PANE_CENTER);
    CMS_TEST_REQUIRE(suite, center != NULL);
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEBUTTONDOWN;
    event.button.button = SDL_BUTTON_RIGHT;
    event.button.x = (Sint32)(center->rect.x + center->rect.width * 0.5f);
    event.button.y = (Sint32)(center->rect.y + center->rect.height * 0.5f);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome));
    event.type = SDL_MOUSEMOTION;
    event.motion.x = (Sint32)(center->rect.x + center->rect.width * 0.5f + 30.0f);
    event.motion.y = (Sint32)(center->rect.y + center->rect.height * 0.5f + 20.0f);
    CMS_TEST_CHECK_MSG(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome),
        "right drag in 2D must not terminate input routing");
    CMS_TEST_CHECK(suite, !context.viewport.inspection_3d_active);
    CMS_TEST_CHECK(suite, !context.viewport.drag_orbit);
    CMS_TEST_CHECK(suite, context.command_system.run_state != CONNECTED_MECHANICS_RUN_FAULTED);
    CMS_TEST_CHECK(suite, !outcome.close_requested);
    event.type = SDL_MOUSEBUTTONUP;
    event.button.button = SDL_BUTTON_RIGHT;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome));
    CMS_TEST_CHECK(suite, !context.viewport.drag_active);
    shutdown_system(suite, &context);
}

static void test_rejected_drag_preserves_session(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsInteractiveEventOutcome outcome;
    ConnectedMechanicsDynamicAssembly before;
    SDL_Event event;
    initialize_system(suite, &context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_initialize(&context));
    before = context.dynamic_assembly;
    /* A stale captured drag is invalid after its editable selection ends. */
    context.workspace.dynamic_drag_active = true;
    context.dynamic_edit_mode = false;
    memset(&event, 0, sizeof(event));
    event.type = SDL_MOUSEMOTION;
    event.motion.x = 500;
    event.motion.y = 300;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome));
    CMS_TEST_CHECK(suite, !outcome.close_requested && outcome.redraw_requested);
    CMS_TEST_CHECK(suite, context.sim_loop.paused);
    CMS_TEST_CHECK(suite, context.command_system.run_state == CONNECTED_MECHANICS_RUN_FAULTED);
    CMS_TEST_CHECK(suite, !context.workspace.dynamic_drag_active);
    CMS_TEST_CHECK(suite, strstr(context.command_system.message, "Input event") != NULL);
    CMS_TEST_CHECK(suite, memcmp(&before, &context.dynamic_assembly, sizeof(before)) == 0);
    /* A fault must still accept the explicit native close request. */
    event.type = SDL_QUIT;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_interactive_handle_event(&context, &event, &outcome));
    CMS_TEST_CHECK(suite, outcome.close_requested);
    shutdown_system(suite, &context);
}

int main(void) {
    CmsTestSuite suite;

    cms_test_suite_init(&suite, "CMS-F4 input and runtime policy contracts");
    test_rejected_drag_preserves_session(&suite);
    test_right_drag_in_2d_remains_live(&suite);
    test_text_capture_blocks_global(&suite);
    test_global_focused_fallback_precedence(&suite);
    test_splitter_and_targeted_invalidation(&suite);
    test_paused_single_step_action(&suite);
    test_viewport_navigation_event_adapter(&suite);
    test_runtime_modes_and_wait_policy(&suite);
    test_input_wakes_idle_wait(&suite);
    test_live_sdl_adapter_preserves_ir1(&suite);
    test_toolbar_remains_routable_during_3d_inspection(&suite);
    test_selected_spring_property_slider_contract(&suite);
    test_dynamic_hover_press_rendered_space_contract(&suite);
    return cms_test_suite_finish(&suite);
}
