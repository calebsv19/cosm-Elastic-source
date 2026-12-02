#include "connected_mechanics_sim/live3d/live3d.h"
#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/world2d/world2d_presets.h"
#include <math.h>
#include "connected_mechanics_sim/workspace/workspace_deformable_editor.h"
#include "connected_mechanics_sim/mechanics/mechanics_deformable.h"
#include "connected_mechanics_sim/workspace/workspace_preset_rows.h"
#include "connected_mechanics_sim/app/app.h"
#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "connected_mechanics_sim/ui/workspace_visual.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "test_support/test_harness.h"

#include <stdint.h>
#include <string.h>

static size_t preset_visible_row(size_t index) {
    size_t count = connected_mechanics_sim_preset_row_count(false, false, 0u);
    for (size_t row = 0u; row < count; ++row) {
        ConnectedMechanicsFixtureListRowKind kind;
        size_t found;
        if (connected_mechanics_sim_preset_row_at(false, false, 0u, row, &kind, &found) &&
            kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_PRESET && found == index) return row;
    }
    return count;
}

static bool click_library_row(ConnectedMechanicsAppContext *context,
    ConnectedMechanicsFixtureListRowKind wanted_kind, size_t wanted_index) {
    const CorePaneLeafRect *left = connected_mechanics_sim_workspace_pane(
        context, CONNECTED_MECHANICS_PANE_LEFT);
    const size_t count = connected_mechanics_sim_preset_row_count(
        context->workspace.dynamic_fixture_original_collapsed,
        context->workspace.dynamic_fixture_advanced_collapsed,
        context->workspace.dynamic_fixture_collapsed_groups);
    if (left == NULL) return false;
    for (size_t row = 0u; row < count; ++row) {
        ConnectedMechanicsFixtureListRowKind kind;
        size_t index;
        if (!connected_mechanics_sim_preset_row_at(
                context->workspace.dynamic_fixture_original_collapsed,
                context->workspace.dynamic_fixture_advanced_collapsed,
                context->workspace.dynamic_fixture_collapsed_groups,
                row, &kind, &index)) return false;
        if (kind != wanted_kind || index != wanted_index) continue;
        (void)connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(
            context, -context->workspace.dynamic_fixture_scroll_y);
        (void)connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(
            context, (float)row * CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX);
        const float top = left->rect.y + context->workspace.pane_style.header_height +
            CONNECTED_MECHANICS_FIXTURE_LIST_TOP_OFFSET_PX;
        const float y = top + ((float)row + 0.5f) *
            CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX - context->workspace.dynamic_fixture_scroll_y;
        if (y < top || y >= left->rect.y + left->rect.height -
                CONNECTED_MECHANICS_FIXTURE_LIST_BOTTOM_RESERVE_PX) return false;
        return connected_mechanics_sim_workspace_select_dynamic_fixture_at(
            context, left->rect.x + 24.0f, y);
    }
    return false;
}

static void initialize_workspace(
    CmsTestSuite *suite,
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsResult result;
    connected_mechanics_sim_app_context_init(context);
    result = connected_mechanics_sim_control_initialize(context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_initialize(context));
    context->workspace.dynamic_fixture_collapsed_groups = 0u;
    context->workspace.dynamic_fixture_advanced_collapsed = false;
}

static void shutdown_workspace(
    CmsTestSuite *suite,
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsResult result;
    connected_mechanics_sim_workspace_shutdown(context);
    result = connected_mechanics_sim_control_shutdown(context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(result));
}

static void test_five_region_layout_matrix(CmsTestSuite *suite) {
    static const uint32_t sizes[][2] = {
        {480u, 320u},
        {800u, 600u},
        {1280u, 800u},
        {1600u, 900u},
        {2560u, 1440u}
    };
    ConnectedMechanicsAppContext context;
    size_t size_index;

    initialize_workspace(suite, &context);
    for (size_index = 0u; size_index < 5u; ++size_index) {
        uint32_t pane_id;
        CMS_TEST_REQUIRE(
            suite,
            connected_mechanics_sim_workspace_layout(
                &context,
                sizes[size_index][0],
                sizes[size_index][1]));
        CMS_TEST_CHECK_MSG(
            suite,
            context.workspace.pane_count ==
                CONNECTED_MECHANICS_WORKSPACE_PANE_COUNT,
            "five panes at every tested size");
        for (pane_id = CONNECTED_MECHANICS_PANE_TOP;
             pane_id <= CONNECTED_MECHANICS_PANE_BOTTOM;
             ++pane_id) {
            const CorePaneLeafRect *pane =
                connected_mechanics_sim_workspace_pane(
                    &context,
                    (ConnectedMechanicsPaneId)pane_id);
            CMS_TEST_REQUIRE(suite, pane != NULL);
            CMS_TEST_CHECK_MSG(
                suite,
                pane->rect.width > 0.0f && pane->rect.height > 0.0f,
                "responsive panes stay visible");
        }
        if (sizes[size_index][0] == 1280u &&
            sizes[size_index][1] == 800u) {
            const CorePaneLeafRect *top =
                connected_mechanics_sim_workspace_pane(
                    &context,
                    CONNECTED_MECHANICS_PANE_TOP);
            const CorePaneLeafRect *bottom =
                connected_mechanics_sim_workspace_pane(
                    &context,
                    CONNECTED_MECHANICS_PANE_BOTTOM);
            CMS_TEST_REQUIRE(suite, top != NULL && bottom != NULL);
            CMS_TEST_CHECK_MSG(
                suite,
                top->rect.height <= 52.01f,
                "desktop toolbar remains compact");
            CMS_TEST_CHECK_MSG(
                suite,
                bottom->rect.height <= 44.01f,
                "desktop status strip remains compact");
        }
    }
    shutdown_workspace(suite, &context);
}

static void test_splitter_hit_and_resize(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    const CorePaneSplitterHit *hit;
    uint32_t node_index;
    float before_ratio;
    float drag_x;
    float drag_y;

    initialize_workspace(suite, &context);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_layout(&context, 1280u, 800u));
    hit = &context.workspace.splitter_hits[2];
    node_index = hit->node_index;
    before_ratio = context.workspace.nodes[node_index].ratio_01;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_hover_splitter(
            &context,
            hit->splitter_bounds.x + (hit->splitter_bounds.width * 0.5f),
            hit->splitter_bounds.y + (hit->splitter_bounds.height * 0.5f)));
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_begin_splitter_drag(
            &context,
            hit->splitter_bounds.x + (hit->splitter_bounds.width * 0.5f),
            hit->splitter_bounds.y + (hit->splitter_bounds.height * 0.5f)));
    drag_x = context.workspace.splitter.drag_last_x;
    drag_y = context.workspace.splitter.drag_last_y;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_update_splitter_drag(
            &context,
            drag_x,
            drag_y));
    CMS_TEST_CHECK_MSG(
        suite,
        context.workspace.splitter.drag_active != 0,
        "zero-delta drag update remains active");
    before_ratio = context.workspace.nodes[node_index].ratio_01;
    if (hit->axis == CORE_PANE_AXIS_HORIZONTAL) {
        drag_x += before_ratio <
                (context.workspace.splitter.drag_hit.min_ratio_01 +
                 context.workspace.splitter.drag_hit.max_ratio_01) * 0.5f
            ? 40.0f
            : -40.0f;
    } else {
        drag_y += before_ratio <
                (context.workspace.splitter.drag_hit.min_ratio_01 +
                 context.workspace.splitter.drag_hit.max_ratio_01) * 0.5f
            ? 40.0f
            : -40.0f;
    }
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_update_splitter_drag(
            &context,
            drag_x,
            drag_y));
    CMS_TEST_CHECK_MSG(
        suite,
        context.workspace.nodes[node_index].ratio_01 != before_ratio,
        "drag changes the owning split ratio");
    connected_mechanics_sim_workspace_end_splitter_drag(&context);
    CMS_TEST_CHECK_MSG(
        suite,
        !context.workspace.splitter.drag_active,
        "drag ends deterministically");
    shutdown_workspace(suite, &context);
}

static void disturb_stack(void) {
    volatile char scratch[1024];
    size_t index;
    for (index = 0u; index < sizeof(scratch); ++index) {
        scratch[index] = (char)(index & 0x7fU);
    }
}

static void test_null_commands_and_text_lifetime(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    size_t index;
    size_t text_commands = 0u;
    bool saw_empty_project = false;

    initialize_workspace(suite, &context);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_render_null(
            &context,
            1280u,
            800u));
    CMS_TEST_CHECK_MSG(
        suite,
        context.workspace.command_buffer.count > 20u,
        "null backend records a meaningful workspace frame");
    CMS_TEST_CHECK_MSG(
        suite,
        context.workspace.diagnostics.last_text_count >= 8u,
        "frame owns all dynamic UI text");
    disturb_stack();
    for (index = 0u; index < context.workspace.command_buffer.count; ++index) {
        const KitRenderCommand *command = &context.workspace.commands[index];
        if (command->kind == KIT_RENDER_CMD_TEXT) {
            const char *text = command->data.text.text;
            CMS_TEST_REQUIRE(suite, text != NULL);
            CMS_TEST_CHECK_MSG(
                suite,
                text[0] != '\0',
                "queued text remains readable after producer stack exits");
            if (strstr(text, "No project open") != NULL) {
                saw_empty_project = true;
            }
            text_commands += 1u;
        }
    }
    CMS_TEST_CHECK_MSG(suite, text_commands >= 11u, "pane and control labels emitted");
    CMS_TEST_CHECK_MSG(suite, saw_empty_project, "empty-project UX emitted");
    shutdown_workspace(suite, &context);
}

static void test_transport_and_diagnostics_controls(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;

    initialize_workspace(suite, &context);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_activate_control(
            &context,
            CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE));
    CMS_TEST_CHECK_MSG(suite, context.sim_loop.paused,
        "UI activation only queues Play for the frame boundary");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite, !context.sim_loop.paused, "play control starts runtime");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_activate_control(
            &context,
            CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite, context.sim_loop.paused, "play control pauses runtime");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_activate_control(
            &context,
            CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite, context.sim_loop.tick_index == 1u, "step advances once");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_activate_control(
            &context,
            CONNECTED_MECHANICS_WORKSPACE_CONTROL_DIAGNOSTICS));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(
        suite,
        context.workspace.diagnostics_visible &&
            context.workspace.diagnostics_overlay_mode ==
                CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_CONSTRAINTS,
        "diagnostics control starts the explicit overlay mode cycle");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_workspace_activate_control(
            &context,
            CONNECTED_MECHANICS_WORKSPACE_CONTROL_RESET));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite, context.sim_loop.tick_index == 0u, "reset clears tick");
    shutdown_workspace(suite, &context);
}

static void test_toolbar_groups_and_draft_gating(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    const CorePaneLeafRect *top;
    KitRenderRect play;
    KitRenderRect step;
    KitRenderRect reset;
    KitRenderRect edit;
    KitRenderRect apply;
    KitRenderRect revert;
    KitRenderRect save;
    KitRenderRect diagnostics;
    uint64_t tick_before;

    initialize_workspace(suite, &context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_layout(&context, 1280u, 800u));
    top = connected_mechanics_sim_workspace_pane(&context, CONNECTED_MECHANICS_PANE_TOP);
    CMS_TEST_REQUIRE(suite, top != NULL);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(
        top, CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE, &play));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(
        top, CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP, &step));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(
        top, CONNECTED_MECHANICS_WORKSPACE_CONTROL_RESET, &reset));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(
        top, CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT, &edit));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(
        top, CONNECTED_MECHANICS_WORKSPACE_CONTROL_APPLY, &apply));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(
        top, CONNECTED_MECHANICS_WORKSPACE_CONTROL_REVERT, &revert));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(
        top, CONNECTED_MECHANICS_WORKSPACE_CONTROL_SAVE, &save));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(
        top, CONNECTED_MECHANICS_WORKSPACE_CONTROL_DIAGNOSTICS, &diagnostics));
    CMS_TEST_CHECK_MSG(suite,
        play.x < step.x && step.x < reset.x && reset.x < edit.x &&
            edit.x < apply.x && apply.x < revert.x && revert.x < save.x &&
            save.x < diagnostics.x && play.width != step.width &&
            diagnostics.x - reset.x > 300.0f,
        "desktop toolbar separates compact transport and right-aligned authoring groups");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_activate_control(
        &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_activate_control(
        &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    tick_before = context.sim_loop.tick_index;
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_workspace_control_enabled(
            &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE) &&
            !connected_mechanics_sim_workspace_control_enabled(
                &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP) &&
            !connected_mechanics_sim_workspace_control_enabled(
                &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_SAVE) &&
            connected_mechanics_sim_workspace_control_enabled(
                &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_REVERT),
        "draft mode gates transport and Save while retaining Revert");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_activate_control(
        &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP));
    CMS_TEST_CHECK_MSG(suite, context.sim_loop.tick_index == tick_before,
        "disabled transport is a harmless no-op during draft editing");
    shutdown_workspace(suite, &context);
}

static void test_dynamic_selection_and_paused_drag(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    const CorePaneLeafRect *center;
    double mass_x;
    double mass_y;
    double mass_depth;
    double anchor_x;
    double anchor_y;
    double anchor_depth;
    double before_x;

    initialize_workspace(suite, &context);
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_workspace_layout(&context, 1280u, 800u));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_viewport_initialize(&context));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_workspace_activate_control(
            &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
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
    before_x = context.dynamic_assembly.nodes[1].authored_x_m;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_edit(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_drag(
        &context, (float)mass_x, (float)mass_y));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.dynamic_selected_node_index == 1u &&
            !context.workspace.dynamic_drag_active,
        "first mass press selects the editable mass without moving it");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_drag(
        &context, (float)mass_x, (float)mass_y));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_update_dynamic_drag(
        &context, (float)mass_x + 28.0f, (float)mass_y));
    connected_mechanics_sim_workspace_end_dynamic_drag(&context);
    CMS_TEST_CHECK_MSG(suite,
        context.dynamic_edit_mode && context.dynamic_draft_dirty &&
            context.dynamic_assembly.nodes[1].authored_x_m == before_x &&
            context.dynamic_draft_assembly.nodes[1].authored_x_m > before_x &&
            !context.workspace.dynamic_drag_active,
        "paused mass drag changes only a pending edit draft");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_apply_dynamic_draft(&context));
    CMS_TEST_CHECK_MSG(suite,
        !context.dynamic_edit_mode && !context.dynamic_draft_dirty &&
            context.dynamic_assembly.nodes[1].authored_x_m > before_x &&
            context.dynamic_runtime.measurements.simulation_time_s == 0.0,
        "Apply commits the draft and resets the simulation runtime");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_viewport_project(
        &context.viewport.camera,
        (CoreViewport3DVec3d){context.dynamic_runtime.nodes[1].position_x_m,
                               context.dynamic_runtime.nodes[1].position_y_m, 0.0},
        center->rect.x + center->rect.width * 0.5,
        center->rect.y + center->rect.height * 0.52,
        &mass_x, &mass_y, &mass_depth));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_workspace_select_dynamic_node_at(
            &context, (float)mass_x, (float)mass_y));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.dynamic_selected_node_index == 1u &&
            context.workspace.dynamic_selected_connector_index == UINT32_MAX,
        "Inspect selects a dynamic mass through the same viewport projection");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_edit(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.dynamic_selected_node_index == 1u,
        "entering Edit retains the inspect mass selection for immediate handles");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_activate_control(
        &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite,
        !context.dynamic_edit_mode && !context.workspace.dynamic_drag_active,
        "clean Edit mode exits safely through the Edit control");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_viewport_project(
        &context.viewport.camera,
        (CoreViewport3DVec3d){context.dynamic_runtime.nodes[0].position_x_m,
                               context.dynamic_runtime.nodes[0].position_y_m, 0.0},
        center->rect.x + center->rect.width * 0.5,
        center->rect.y + center->rect.height * 0.52,
        &anchor_x, &anchor_y, &anchor_depth));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_viewport_project(
        &context.viewport.camera,
        (CoreViewport3DVec3d){context.dynamic_runtime.nodes[1].position_x_m,
                               context.dynamic_runtime.nodes[1].position_y_m, 0.0},
        center->rect.x + center->rect.width * 0.5,
        center->rect.y + center->rect.height * 0.52,
        &mass_x, &mass_y, &mass_depth));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_workspace_select_dynamic_connector_at(
            &context, (float)((anchor_x + mass_x) * 0.5),
            (float)((anchor_y + mass_y) * 0.5)));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.dynamic_selected_connector_index == 0u,
        "connector click selects the spring for inspector detail");
    (void)mass_depth;
    (void)anchor_depth;
    connected_mechanics_sim_viewport_shutdown(&context);
    shutdown_workspace(suite, &context);
}

static void test_dynamic_fixture_selection(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    const CorePaneLeafRect *left;
    float row_y;
    initialize_workspace(suite, &context);
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_workspace_layout(&context, 480u, 320u));
    left = connected_mechanics_sim_workspace_pane(&context, CONNECTED_MECHANICS_PANE_LEFT);
    CMS_TEST_REQUIRE(suite, left != NULL);
    context.workspace.dynamic_hover = (ConnectedMechanicsDynamicHit){
        CONNECTED_MECHANICS_DYNAMIC_HIT_NODE,
        1u
    };
    row_y = left->rect.y + context.workspace.pane_style.header_height +
        CONNECTED_MECHANICS_FIXTURE_LIST_TOP_OFFSET_PX +
        CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX * 0.5f;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(
        &context, (float)preset_visible_row(1u) * CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_select_dynamic_fixture_at(
        &context, left->rect.x + 24.0f,
        row_y + (float)preset_visible_row(1u) * CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX - context.workspace.dynamic_fixture_scroll_y));
    CMS_TEST_CHECK_MSG(suite,
        strcmp(context.dynamic_assembly.fixture_id, "two_mass_chain_v1") == 0 &&
            context.dynamic_assembly.node_count == 3u &&
            context.dynamic_assembly.connector_count == 2u &&
            context.project_session.dirty &&
            context.dynamic_runtime.measurements.simulation_time_s == 0.0 &&
            context.workspace.dynamic_hover.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_NONE,
        "Assembly preset selection restores the deterministic two-mass authored runtime and clears hover");
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_workspace_activate_control(
            &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.dynamic_runtime.measurements.simulation_time_s > 0.0,
        "Two-mass assembly advances through the existing Step transport path");
    connected_mechanics_sim_control_pause(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(&context, -10000.0f));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_select_dynamic_fixture_at(
        &context, left->rect.x + left->rect.width - 18.0f,
        left->rect.y + context.workspace.pane_style.header_height +
            CONNECTED_MECHANICS_FIXTURE_LIST_TOP_OFFSET_PX + 2.0f));
    CMS_TEST_CHECK_MSG(suite, context.workspace.dynamic_fixture_scroll_drag_active,
        "shared-scrollbar thumb exposes an explicit drag hitbox");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_update_dynamic_fixture_scroll_drag(
        &context, left->rect.y + left->rect.height - 46.0f));
    connected_mechanics_sim_workspace_end_dynamic_fixture_scroll_drag(&context);
    CMS_TEST_CHECK_MSG(suite, context.workspace.dynamic_fixture_scroll_y > 0.0f &&
        !context.workspace.dynamic_fixture_scroll_drag_active,
        "thumb drag updates and releases the scroll position deterministically");
    (void)connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(&context, 10000.0f);
    CMS_TEST_CHECK_MSG(suite, context.workspace.dynamic_fixture_scroll_y > 0.0f,
        "preset list scrolls beyond the visible viewport");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_select_dynamic_fixture_at(
        &context, left->rect.x + 24.0f,
        left->rect.y + left->rect.height - 44.0f));
    CMS_TEST_CHECK_MSG(suite,
        context.project_session.document.active_system ==
            CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH &&
            context.scalable_cloth_active && context.scalable_cloth_world.point_count == 1024u,
        "scroll-to-bottom reaches the first source-backed scalable cloth system");
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_workspace_activate_control(
            &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.sim_loop.tick_index == 1u &&
            context.scalable_cloth_world.step_count == context.mechanics_substeps_per_tick &&
            connected_mechanics_sim_scalable_cloth_render_snapshot(
                &context.scalable_cloth_publisher)->step_count == context.mechanics_substeps_per_tick,
        "scalable cloth Step advances the authoritative core tick and immutable cloth readback together");
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_workspace_activate_control(
            &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_RESET));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.sim_loop.paused && context.sim_loop.tick_index == 0u &&
            context.scalable_cloth_world.step_count == 0u &&
            connected_mechanics_sim_scalable_cloth_render_snapshot(
                &context.scalable_cloth_publisher)->step_count == 0u,
        "scalable cloth Reset atomically returns both transport and cloth presentation to step zero");
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_workspace_activate_control(
            &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_REQUIRE(suite, !context.sim_loop.paused &&
        connected_mechanics_sim_result_is_ok(
            connected_mechanics_sim_control_advance(&context, 1.0 / 120.0)));
    CMS_TEST_CHECK_MSG(suite,
        context.sim_loop.tick_index == 1u &&
            context.scalable_cloth_world.step_count == context.mechanics_substeps_per_tick,
        "scalable cloth Play advances through the same fixed transport path as the other presets");
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_workspace_activate_control(
            &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite, context.sim_loop.paused,
        "scalable cloth Pause returns the shared transport to its paused state");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(
        &context, -10000.0f));
    CMS_TEST_CHECK_MSG(suite, context.workspace.dynamic_fixture_scroll_y == 0.0f,
        "preset list scroll clamps exactly at its first row");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(
        &context, 10000.0f));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_select_dynamic_fixture_at(
        &context, left->rect.x + 24.0f,
        left->rect.y + left->rect.height - 44.0f));
    CMS_TEST_CHECK_MSG(suite,
        context.project_session.document.active_system ==
            CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH && context.scalable_cloth_active,
        "scrollable catalogue retains a selectable advanced scenario");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(
        &context, -10000.0f));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_layout(&context, 1280u, 800u));
    CMS_TEST_REQUIRE(suite, click_library_row(&context,
        CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_PRESET, 1u));
    CMS_TEST_CHECK_MSG(suite,
        context.project_session.document.active_system ==
            CONNECTED_MECHANICS_ACTIVE_SYSTEM_ORIGINAL &&
            context.project_session.document.scalable_cloth_source_present &&
            !context.scalable_cloth_active &&
            strcmp(context.dynamic_assembly.fixture_id, "two_mass_chain_v1") == 0,
        "returning to an Original System preserves, but does not run, the advanced source");
    CMS_TEST_REQUIRE(suite, click_library_row(&context,CMS_PRESET_MATERIAL_HEADER,0u));
    CMS_TEST_REQUIRE(suite, click_library_row(&context,CMS_PRESET_LIVE3D_HEADER,0u));
    CMS_TEST_REQUIRE(suite, click_library_row(&context,CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_HEADER,0u));
    CMS_TEST_REQUIRE(suite, click_library_row(&context,
        CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_HEADER, 0u));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.dynamic_fixture_original_collapsed &&
            context.workspace.dynamic_fixture_scroll_y == 0.0f,
        "clicking the Original Systems group header collapses its rows and clamps the shared scroll range");
    CMS_TEST_REQUIRE(suite, click_library_row(&context,
        CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_HEADER, 0u));
    CMS_TEST_CHECK_MSG(suite,
        context.workspace.dynamic_fixture_advanced_collapsed,
        "clicking the Advanced Systems group header collapses only the advanced rows");
    CMS_TEST_REQUIRE(suite, click_library_row(&context,
        CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_HEADER, 0u));
    CMS_TEST_CHECK_MSG(suite,
        !context.workspace.dynamic_fixture_advanced_collapsed,
        "Advanced Systems group expansion restores its selectable source row");
    shutdown_workspace(suite, &context);
}

static void test_every_dynamic_fixture_is_selectable(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    const CorePaneLeafRect *left;
    size_t index;
    initialize_workspace(suite, &context);
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_workspace_layout(&context, 1280u, 800u));
    left = connected_mechanics_sim_workspace_pane(&context, CONNECTED_MECHANICS_PANE_LEFT);
    CMS_TEST_REQUIRE(suite, left != NULL);
    (void)connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(&context,10000.0f);
    CMS_TEST_CHECK_MSG(suite, context.workspace.dynamic_fixture_scroll_y>0,
        "expanded catalogue exposes overflow through the existing scrollbar");
    (void)connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(&context,-10000.0f);
    for (index = 0u; index < connected_mechanics_sim_mechanics_preset_count(); ++index) {
        const ConnectedMechanicsMechanicsPreset *preset =
            connected_mechanics_sim_mechanics_preset_at(index);
        float row_y = left->rect.y + context.workspace.pane_style.header_height +
            CONNECTED_MECHANICS_FIXTURE_LIST_TOP_OFFSET_PX +
            ((float)preset_visible_row(index) + 0.5f) * CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX;
        CMS_TEST_REQUIRE(suite, preset != NULL);
        (void)connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(&context, -10000.0f);
        if(row_y>left->rect.y+left->rect.height-60.0f)
            (void)connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(&context, row_y-(left->rect.y+left->rect.height-70.0f));
        row_y-=context.workspace.dynamic_fixture_scroll_y;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_select_dynamic_fixture_at(
            &context, left->rect.x + 24.0f, row_y));
        CMS_TEST_CHECK_MSG(suite, strcmp(context.dynamic_assembly.fixture_id, preset->id) == 0 &&
            (preset->rigid_seed == NULL || context.rigid_published),
            "each compact catalogue row selects its declared preset");
    }
    shutdown_workspace(suite, &context);
}

static void test_rigid_presets_visual_runtime(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    const CorePaneLeafRect *left;
    float row_y;
    double before_angle, first_angle, first_x;
    initialize_workspace(suite, &context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_layout(&context, 1280u, 800u));
    left = connected_mechanics_sim_workspace_pane(&context, CONNECTED_MECHANICS_PANE_LEFT);
    CMS_TEST_REQUIRE(suite, left != NULL);
    size_t rotor_index=0;
    while(rotor_index<connected_mechanics_sim_mechanics_preset_count() &&
        strcmp(connected_mechanics_sim_mechanics_preset_at(rotor_index)->id,"rigid_rotor_contact_v1")!=0)++rotor_index;
    CMS_TEST_REQUIRE(suite,rotor_index<connected_mechanics_sim_mechanics_preset_count());
    row_y = left->rect.y + context.workspace.pane_style.header_height +
        CONNECTED_MECHANICS_FIXTURE_LIST_TOP_OFFSET_PX +
        ((float)preset_visible_row(rotor_index) + 0.5f) *
            CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX;
    (void)connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(&context,
        row_y - (left->rect.y + left->rect.height - 70.0f));
    row_y -= context.workspace.dynamic_fixture_scroll_y;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_select_dynamic_fixture_at(
        &context, left->rect.x + 24.0f, row_y));
    CMS_TEST_CHECK_MSG(suite, context.rigid_published &&
        strcmp(context.dynamic_assembly.fixture_id, "rigid_rotor_contact_v1") == 0 &&
        connected_mechanics_sim_workspace_control_enabled(&context,
            CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT),
        "K13 rigid rotor opens a paused typed authoring draft");
    before_angle = context.rigid_world_state.bodies[1].angle_rad;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_activate_control(
        &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite, context.rigid_world_state.bodies[1].angle_rad != before_angle &&
        context.dynamic_runtime.nodes[1].position_x_m == context.rigid_world_state.bodies[1].position_m.x,
        "K11 Play/Step advances authoritative rigid state and refreshes its visual proxy");
    first_angle = context.rigid_world_state.bodies[1].angle_rad;
    first_x = context.rigid_world_state.bodies[1].position_m.x;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_activate_control(
        &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite, context.rigid_world_state.bodies[1].angle_rad != first_angle ||
        context.rigid_world_state.bodies[1].position_m.x != first_x,
        "K11 state accumulates across consecutive desktop ticks instead of resetting in prepare");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_control_reset(&context).code == CONNECTED_MECHANICS_RESULT_OK);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_activate_control(
        &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    {
        ConnectedMechanicsRigidBodyDefinition body = context.rigid_draft_world.bodies[1];
        body.shape = core_collision2d_shape_circle(0.11);
        body.mode = CONNECTED_MECHANICS_RIGID_BODY_KINEMATIC;
        body.angle_rad = 0.35;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_set_rigid_draft_body(&context, 1u, &body));
        CMS_TEST_CHECK_MSG(suite, context.rigid_edit_mode && context.rigid_draft_dirty &&
            context.rigid_world.bodies[1].shape.kind == CORE_COLLISION2D_SHAPE_BOX,
            "K13 rigid edits remain isolated in the paused draft");
    }
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_activate_control(
        &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_REVERT));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite, !context.rigid_edit_mode && !context.rigid_draft_dirty &&
        context.rigid_world.bodies[1].shape.kind == CORE_COLLISION2D_SHAPE_BOX,
        "K13 Revert preserves the applied authoritative rigid world");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_activate_control(
        &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    {
        ConnectedMechanicsRigidBodyDefinition body = context.rigid_draft_world.bodies[1];
        body.shape = core_collision2d_shape_box(0.11, 0.06);
        body.mode = CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC;
        body.mass_kg = 1.50;
        body.torque_nm = 0.50;
        body.angle_rad = 0.35;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_set_rigid_draft_body(&context, 1u, &body));
    }
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_activate_control(
        &context, CONNECTED_MECHANICS_WORKSPACE_CONTROL_APPLY));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_command_drain(&context));
    CMS_TEST_CHECK_MSG(suite, context.project_session.dirty && context.project_session.document.rigid_present &&
        context.rigid_world.bodies[1].mass_kg == 1.50 && context.rigid_world.bodies[1].torque_nm == 0.50 &&
        context.rigid_world.bodies[1].shape.kind == CORE_COLLISION2D_SHAPE_BOX &&
        context.rigid_world.bodies[1].angle_rad == 0.35,
        "K13 Apply atomically commits a typed rigid body draft to runtime and persistence");
    shutdown_workspace(suite, &context);
}

static void test_coupled_preset_transport(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext c;char *argv[]={(char *)"cms",(char *)"--headless"};
    connected_mechanics_sim_app_context_init(&c);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_result_is_ok(connected_mechanics_sim_app_bootstrap(&c,2,argv)) &&
        connected_mechanics_sim_result_is_ok(connected_mechanics_sim_app_config_load(&c)) &&
        connected_mechanics_sim_result_is_ok(connected_mechanics_sim_app_state_seed(&c)) &&
        connected_mechanics_sim_result_is_ok(connected_mechanics_sim_app_subsystems_init(&c)));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_layout(&c,1280u,800u));
    c.workspace.dynamic_fixture_collapsed_groups=0u;
    c.workspace.dynamic_fixture_advanced_collapsed=false;
    const CorePaneLeafRect *left=connected_mechanics_sim_workspace_pane(&c,CONNECTED_MECHANICS_PANE_LEFT);
    size_t index=0;while(index<connected_mechanics_sim_mechanics_preset_count() && strcmp(connected_mechanics_sim_mechanics_preset_at(index)->id,"rope_rigid_load_v1")!=0)++index;
    CMS_TEST_REQUIRE(suite,index<connected_mechanics_sim_mechanics_preset_count());
    (void)connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(&c,10000.0f);
    float row_y=left->rect.y+c.workspace.pane_style.header_height+CONNECTED_MECHANICS_FIXTURE_LIST_TOP_OFFSET_PX+
        ((float)preset_visible_row(index)+0.5f)*CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX-c.workspace.dynamic_fixture_scroll_y;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_select_dynamic_fixture_at(&c,left->rect.x+24,row_y));
    CMS_TEST_CHECK(suite,c.rigid_published && c.dynamic_assembly.node_count==8 && c.dynamic_world.particle_count==8);
    CMS_TEST_CHECK(suite,!connected_mechanics_sim_workspace_control_enabled(&c,CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_activate_control(&c,CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_command_drain(&c));
    CMS_TEST_CHECK(suite,c.dynamic_assembly.node_count==8 && c.dynamic_world.particle_count==8 && fabs(c.dynamic_runtime.measurements.simulation_time_s-1./120)<1e-12);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_render_update(&c,1280,800));
    CMS_TEST_CHECK(suite,c.render_pipeline.snapshot.coupled && c.render_pipeline.snapshot.dynamic_assembly.node_count==8 && c.render_pipeline.snapshot.rigid_world.body_count==1);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_control_reset(&c).code==CONNECTED_MECHANICS_RESULT_OK);
    CMS_TEST_CHECK(suite,c.rigid_world_state.bodies[0].angle_rad==0 && c.dynamic_runtime.measurements.simulation_time_s==0);
    CMS_TEST_CHECK(suite,connected_mechanics_sim_result_is_ok(connected_mechanics_sim_app_shutdown(&c)));
}

static void test_mixed_frame_rollback(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext c;char *argv[]={(char *)"cms",(char *)"--headless"};
    connected_mechanics_sim_app_context_init(&c);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_result_is_ok(connected_mechanics_sim_app_bootstrap(&c,2,argv)) &&
        connected_mechanics_sim_result_is_ok(connected_mechanics_sim_app_config_load(&c)) &&
        connected_mechanics_sim_result_is_ok(connected_mechanics_sim_app_state_seed(&c)) &&
        connected_mechanics_sim_result_is_ok(connected_mechanics_sim_app_subsystems_init(&c)));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_layout(&c,1280u,800u));
    c.workspace.dynamic_fixture_collapsed_groups=0u;
    c.workspace.dynamic_fixture_advanced_collapsed=false;
    const CorePaneLeafRect *left=connected_mechanics_sim_workspace_pane(&c,CONNECTED_MECHANICS_PANE_LEFT);
    size_t index=0;while(index<connected_mechanics_sim_mechanics_preset_count() && strcmp(connected_mechanics_sim_mechanics_preset_at(index)->id,"mixed_edge_patch_v1")!=0)++index;
    CMS_TEST_REQUIRE(suite,index<connected_mechanics_sim_mechanics_preset_count());
    (void)connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(&c,10000.0f);
    float row_y=left->rect.y+c.workspace.pane_style.header_height+CONNECTED_MECHANICS_FIXTURE_LIST_TOP_OFFSET_PX+
        ((float)preset_visible_row(index)+0.5f)*CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX-c.workspace.dynamic_fixture_scroll_y;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_select_dynamic_fixture_at(&c,left->rect.x+24,row_y));
    c.rigid_world_state.bodies[0].position_m.y=-10.0;
    const double dt=1.0/480.0;
    c.rigid_world_state.bodies[0].velocity_mps.y=-(32.0*0.5*c.dynamic_world.particle_contact_radius_m/dt-100.0*dt)/2.0+0.2;
    ConnectedMechanicsRigidWorldState rigid_before=c.rigid_world_state;
    ConnectedMechanicsWorldState particles_before=c.dynamic_world_state;
    connected_mechanics_sim_control_play(&c);
    CMS_TEST_CHECK(suite,!connected_mechanics_sim_result_is_ok(connected_mechanics_sim_control_advance(&c,0.05)));
    CMS_TEST_CHECK(suite,c.sim_loop.paused);
    CMS_TEST_CHECK(suite,c.sim_loop.tick_index==0u);
    CMS_TEST_CHECK(suite,strstr(c.dynamic_runtime.message,"Motion limit:")!=NULL);
    CMS_TEST_CHECK(suite,memcmp(&rigid_before,&c.rigid_world_state,sizeof(rigid_before))==0);
    CMS_TEST_CHECK(suite,memcmp(&particles_before,&c.dynamic_world_state,sizeof(particles_before))==0);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_result_is_ok(connected_mechanics_sim_app_shutdown(&c)));
}

static void test_library_disclosure(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext c;
    initialize_workspace(suite,&c);
    /* Exercise production defaults instead of the expanded legacy matrix. */
    connected_mechanics_sim_workspace_shutdown(&c);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_initialize(&c));
    CMS_TEST_CHECK(suite,c.workspace.dynamic_fixture_collapsed_groups==(0xffu | CMS_PRESET_MATERIAL_GROUP_BIT) && c.workspace.dynamic_fixture_advanced_collapsed);
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_layout(&c,480u,320u));
    const CorePaneLeafRect *left=connected_mechanics_sim_workspace_pane(&c,CONNECTED_MECHANICS_PANE_LEFT);
    CMS_TEST_REQUIRE(suite,left);
    ConnectedMechanicsDynamicAssembly before=c.dynamic_assembly;
    /* Disclosure is navigation even during playback; it must not reset mechanics. */
    connected_mechanics_sim_control_play(&c);
    CMS_TEST_REQUIRE(suite,click_library_row(&c,CMS_PRESET_MATERIAL_HEADER,0u));
    CMS_TEST_CHECK(suite,c.workspace.dynamic_fixture_collapsed_groups==0xffu);
    CMS_TEST_CHECK(suite,!c.sim_loop.paused && memcmp(&before,&c.dynamic_assembly,sizeof(before))==0);
    CMS_TEST_REQUIRE(suite,click_library_row(&c,CMS_PRESET_MATERIAL_HEADER,0u));
    CMS_TEST_REQUIRE(suite,click_library_row(&c,CMS_PRESET_LIVE3D_HEADER,0u));
    CMS_TEST_REQUIRE(suite,click_library_row(&c,CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_HEADER,0u));
    const uint32_t all_groups = 0xffu | CMS_PRESET_MATERIAL_GROUP_BIT |
        CMS_PRESET_LIVE3D_GROUP_BIT | CMS_PRESET_WORLD_GROUP_BIT;
    CMS_TEST_CHECK(suite,c.workspace.dynamic_fixture_collapsed_groups==all_groups);
    CMS_TEST_CHECK(suite,!c.sim_loop.paused && memcmp(&before,&c.dynamic_assembly,sizeof(before))==0);
    connected_mechanics_sim_control_pause(&c);
    /* Open each family on a compact viewport, then fold it and clamp scroll. */
    for(size_t group=0u;group<8u;++group){
        size_t count=connected_mechanics_sim_preset_row_count(false,true,c.workspace.dynamic_fixture_collapsed_groups);
        size_t header=count;
        for(size_t row=0u;row<count;++row){
            ConnectedMechanicsFixtureListRowKind kind;size_t index;
            CMS_TEST_REQUIRE(suite,connected_mechanics_sim_preset_row_at(false,true,c.workspace.dynamic_fixture_collapsed_groups,row,&kind,&index));
            CMS_TEST_CHECK(suite,kind!=CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_PRESET && kind!=CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_PRESET && kind!=CMS_PRESET_LIVE3D);
            if(kind==CONNECTED_MECHANICS_FIXTURE_LIST_ROW_GROUP_HEADER && index==group)header=row;
        }
        CMS_TEST_REQUIRE(suite,header<count);
        CMS_TEST_REQUIRE(suite,click_library_row(&c,CONNECTED_MECHANICS_FIXTURE_LIST_ROW_GROUP_HEADER,group));
        CMS_TEST_CHECK(suite,!(c.workspace.dynamic_fixture_collapsed_groups & (1u<<group)));
        CMS_TEST_CHECK(suite,connected_mechanics_sim_preset_row_count(false,true,c.workspace.dynamic_fixture_collapsed_groups)==count+connected_mechanics_sim_preset_group_count(group));
        CMS_TEST_REQUIRE(suite,click_library_row(&c,CONNECTED_MECHANICS_FIXTURE_LIST_ROW_GROUP_HEADER,group));
        CMS_TEST_CHECK(suite,c.workspace.dynamic_fixture_collapsed_groups==all_groups);
        CMS_TEST_CHECK(suite,memcmp(&before,&c.dynamic_assembly,sizeof(before))==0);
    }
    /* Folding after bottom scrolling cannot leave blank overscroll. */
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_layout(&c,1280u,800u));
    (void)connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(&c,10000.0f);
    CMS_TEST_REQUIRE(suite,click_library_row(&c,CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_HEADER,0u));
    CMS_TEST_CHECK(suite,c.workspace.dynamic_fixture_original_collapsed && c.workspace.dynamic_fixture_scroll_y==0.0f);
    CMS_TEST_CHECK(suite,connected_mechanics_sim_preset_row_count(true,true,c.workspace.dynamic_fixture_collapsed_groups)==5u);
    shutdown_workspace(suite,&c);
}

static void test_catalogue_rows_cover_groups_once(CmsTestSuite *suite) {
    bool seen[64] = {false}, live_seen[CMS_LIVE3D_PRESETS] = {false}, world_seen[64] = {false};
    size_t presets = 0u, groups = 0u, advanced = 0u, live = 0u, worlds = 0u;
    size_t headers[10] = {0};
    const size_t count = connected_mechanics_sim_preset_row_count(false, false, 0u);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_mechanics_preset_count() <= 64u);
    CMS_TEST_REQUIRE(suite, cms_world2d_preset_count() <= 64u);
    for (size_t row = 0u; row < count; ++row) {
        ConnectedMechanicsFixtureListRowKind kind;
        size_t index;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_preset_row_at(false, false, 0u, row, &kind, &index));
        if (kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_GROUP_HEADER) {
            CMS_TEST_CHECK(suite, connected_mechanics_sim_preset_group_label(index) != NULL);
            ++groups;
        } else if (kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_PRESET) {
            CMS_TEST_REQUIRE(suite, index < 64u);
            CMS_TEST_CHECK(suite, !seen[index]);
            seen[index] = true; ++presets;
        } else if (kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_PRESET) ++advanced;
        else if (kind == CMS_PRESET_LIVE3D) {
            CMS_TEST_REQUIRE(suite,index < CMS_LIVE3D_PRESETS);
            CMS_TEST_CHECK(suite,!live_seen[index]);
            live_seen[index] = true; ++live;
        } else if (kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_PRESET) {
            CMS_TEST_REQUIRE(suite,index < cms_world2d_preset_count());
            CMS_TEST_CHECK(suite,!world_seen[index]);
            world_seen[index] = true; ++worlds;
        } else {
            CMS_TEST_REQUIRE(suite,(size_t)kind < 10u);
            ++headers[kind];
        }
    }
    CMS_TEST_CHECK(suite, headers[CMS_PRESET_MATERIAL_HEADER] == 1u &&
        headers[CMS_PRESET_LIVE3D_HEADER] == 1u &&
        headers[CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_HEADER] == 1u &&
        headers[CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_HEADER] == 1u &&
        headers[CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_HEADER] == 1u);
    CMS_TEST_CHECK(suite, live == CMS_LIVE3D_PRESETS && worlds == cms_world2d_preset_count());
    CMS_TEST_CHECK(suite, groups == 8u);
    CMS_TEST_CHECK(suite, presets == connected_mechanics_sim_mechanics_preset_count());
    CMS_TEST_CHECK(suite, advanced == connected_mechanics_sim_scalable_cloth_preset_count());
    CMS_TEST_CHECK(suite, connected_mechanics_sim_preset_row_count(true, true, 0u) == 5u + CMS_LIVE3D_PRESETS + cms_world2d_preset_count());
    const uint32_t masks[] = {CMS_PRESET_MATERIAL_GROUP_BIT, CMS_PRESET_LIVE3D_GROUP_BIT};
    for (size_t group = 0u; group < 2u; ++group) {
        const size_t rows = connected_mechanics_sim_preset_row_count(true,true,masks[group] | CMS_PRESET_WORLD_GROUP_BIT);
        size_t visible_live = 0u;
        for (size_t row = 0u; row < rows; ++row) {
            ConnectedMechanicsFixtureListRowKind kind; size_t index;
            CMS_TEST_REQUIRE(suite,connected_mechanics_sim_preset_row_at(true,true,masks[group] | CMS_PRESET_WORLD_GROUP_BIT,row,&kind,&index));
            if (kind != CMS_PRESET_LIVE3D) continue;
            CMS_TEST_CHECK(suite,group == 0u ? index < CMS_LIVE3D_BASE_PRESETS :
                index >= CMS_LIVE3D_BASE_PRESETS && index < CMS_LIVE3D_PRESETS);
            ++visible_live;
        }
        CMS_TEST_CHECK(suite,visible_live == (group == 0u ? CMS_LIVE3D_BASE_PRESETS : CMS_LIVE3D_MATERIAL_PRESETS));
        CMS_TEST_CHECK(suite,rows == 5u + visible_live);
    }
    {
        ConnectedMechanicsFixtureListRowKind kind;
        size_t index;
        CMS_TEST_CHECK(suite, !connected_mechanics_sim_preset_row_at(false, false, 0u, count, &kind, &index));
    }
}

static void test_deformable_parameter_transaction(CmsTestSuite *suite) {
    bool (*seeds[])(ConnectedMechanicsDynamicAssembly *) = {
        connected_mechanics_sim_seed_tension_rope, connected_mechanics_sim_seed_bending_strand,
        connected_mechanics_sim_seed_soft_patch
    };
    for(size_t family=0u;family<3u;++family) {
        ConnectedMechanicsAppContext c;
        ConnectedMechanicsDynamicAssembly before, draft;
        ConnectedMechanicsProjectDocument reopened;
        static char text[131072];
        size_t length=0u;
        char *argv[]={"connected-mechanics-sim","--headless"};
        connected_mechanics_sim_app_context_init(&c);
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_app_bootstrap(&c,2,argv).code==CONNECTED_MECHANICS_RESULT_OK);
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_app_config_load(&c).code==CONNECTED_MECHANICS_RESULT_OK);
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_app_state_seed(&c).code==CONNECTED_MECHANICS_RESULT_OK);
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_app_subsystems_init(&c).code==CONNECTED_MECHANICS_RESULT_OK);
        CMS_TEST_REQUIRE(suite,seeds[family](&before));
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_commit_dynamic_assembly(&c,&before));
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_begin_dynamic_edit(&c));
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_GRAVITY,0.0));
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_DAMPING,0.25));
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_TOTAL_MASS,0.2));
        CMS_TEST_CHECK(suite,memcmp(&before,&c.dynamic_assembly,sizeof(before))==0);
        CMS_TEST_CHECK(suite,memcmp(before.constraints,c.dynamic_draft_assembly.constraints,sizeof(before.constraints))==0);
        for(size_t n=0u;n<before.node_count;++n) {
            CMS_TEST_CHECK(suite,fabs(c.dynamic_draft_assembly.nodes[n].mass_kg-0.2/before.node_count)<1e-14);
            CMS_TEST_CHECK(suite,c.dynamic_draft_assembly.nodes[n].authored_y_m==before.nodes[n].authored_y_m);
        }
        draft=c.dynamic_draft_assembly;
        CMS_TEST_CHECK(suite,!connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_DAMPING,-1.0));
        CMS_TEST_CHECK(suite,!connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_TOTAL_MASS,NAN));
        CMS_TEST_CHECK(suite,memcmp(&draft,&c.dynamic_draft_assembly,sizeof(draft))==0);
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_revert_dynamic_draft(&c));
        CMS_TEST_CHECK(suite,memcmp(&before,&c.dynamic_assembly,sizeof(before))==0);
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_begin_dynamic_edit(&c));
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_GRAVITY,0.0));
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_STRETCH_SCALE,0.5));
        if(family>0u)CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,
            family==1u?CONNECTED_MECHANICS_DEFORMABLE_BEND_SCALE:CONNECTED_MECHANICS_DEFORMABLE_AREA_SCALE,2.0));
        draft=c.dynamic_draft_assembly;
        CMS_TEST_CHECK(suite,!connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_STRETCH_SCALE,0.0));
        CMS_TEST_CHECK(suite,!connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_STRETCH_SCALE,NAN));
        CMS_TEST_CHECK(suite,memcmp(&draft,&c.dynamic_draft_assembly,sizeof(draft))==0);
        CMS_TEST_CHECK(suite,memcmp(&before,&c.dynamic_assembly,sizeof(before))==0);
        for(size_t i=0u;i<before.constraint_count;++i) {
            CMS_TEST_CHECK(suite,before.constraints[i].rest_length_m==draft.constraints[i].rest_length_m &&
                before.constraints[i].rest_angle_rad==draft.constraints[i].rest_angle_rad &&
                before.constraints[i].rest_area_m2==draft.constraints[i].rest_area_m2);
            if(before.constraints[i].family==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH)
                CMS_TEST_CHECK(suite,draft.constraints[i].compliance_m_per_n==before.constraints[i].compliance_m_per_n*0.5);
        }
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_MASS_DECAY,2));
        if(family==2) {
            CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_MASS_DISTRIBUTION,1));
            CMS_TEST_REQUIRE(suite,connected_mechanics_sim_deformable_set_property(&c,CONNECTED_MECHANICS_DEFORMABLE_TOTAL_MASS,1.44));
        }
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_workspace_apply_dynamic_draft(&c));
        CMS_TEST_CHECK(suite,c.dynamic_assembly.gravity_y_m_per_s2==0.0 && !c.dynamic_edit_mode);
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_serialize(&c.project_session.document,text,sizeof(text),&length).code==CONNECTED_MECHANICS_PROJECT_OK);
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_project_parse(text,length,&reopened).code==CONNECTED_MECHANICS_PROJECT_OK);
        CMS_TEST_CHECK(suite,connected_mechanics_sim_project_documents_equal(&c.project_session.document,&reopened));
        CMS_TEST_CHECK(suite,reopened.dynamic_assembly.gravity_y_m_per_s2==0.0 && reopened.dynamic_assembly.mass_decay_per_s==2);
        if(family==2) {
            CMS_TEST_CHECK(suite,fabs(reopened.dynamic_assembly.nodes[0].mass_kg-.48)<1e-14);
            for(size_t i=1;i<9;++i)CMS_TEST_CHECK(suite,fabs(reopened.dynamic_assembly.nodes[i].mass_kg-.12)<1e-14);
        }
        CMS_TEST_REQUIRE(suite,connected_mechanics_sim_app_shutdown(&c).code==CONNECTED_MECHANICS_RESULT_OK);
    }
}

static void test_toolbar_readability_at_breakpoints(CmsTestSuite *suite) {
    static const uint32_t widths[] = {480u, 600u, 719u, 720u, 800u, 899u, 900u, 1280u, 2560u};
    ConnectedMechanicsAppContext context;
    initialize_workspace(suite, &context);
    for (size_t w = 0u; w < sizeof(widths) / sizeof(widths[0]); ++w) {
        KitRenderRect buttons[CONNECTED_MECHANICS_WORKSPACE_CONTROL_COUNT];
        const CorePaneLeafRect *top;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_layout(&context, widths[w], 800u));
        top = connected_mechanics_sim_workspace_pane(&context, CONNECTED_MECHANICS_PANE_TOP);
        CMS_TEST_REQUIRE(suite, top != NULL);
        CMS_TEST_CHECK(suite, top->rect.height == (widths[w] < 720u ? 84.0f : 52.0f));
        for (uint32_t i = 0u; i < CONNECTED_MECHANICS_WORKSPACE_CONTROL_COUNT; ++i) {
            ConnectedMechanicsWorkspaceControl hit = CONNECTED_MECHANICS_WORKSPACE_CONTROL_NONE;
            KitRenderRect *r = &buttons[i];
            CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(top, (ConnectedMechanicsWorkspaceControl)i, r));
            CMS_TEST_CHECK(suite, r->width >= 52.0f && r->height == 28.0f);
            CMS_TEST_CHECK(suite, r->x >= top->rect.x && r->x + r->width <= top->rect.x + top->rect.width);
            CMS_TEST_CHECK(suite, r->y >= top->rect.y && r->y + r->height <= top->rect.y + top->rect.height);
            CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_hit_test_control(top, r->x + r->width * .5f, r->y + 14.0f, &hit));
            CMS_TEST_CHECK(suite, hit == (ConnectedMechanicsWorkspaceControl)i);
            for (uint32_t j = 0u; j < i; ++j) {
                KitRenderRect other = buttons[j];
                CMS_TEST_CHECK(suite, r->x >= other.x + other.width || other.x >= r->x + r->width ||
                    r->y >= other.y + other.height || other.y >= r->y + r->height);
            }
        }
        CMS_TEST_CHECK(suite, buttons[CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT].width >= 78.0f);
        CMS_TEST_CHECK(suite, buttons[CONNECTED_MECHANICS_WORKSPACE_CONTROL_DIAGNOSTICS].width >= 110.0f);
    }
    shutdown_workspace(suite, &context);
}

int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "workspace_ui_contract");
    test_toolbar_readability_at_breakpoints(&suite);
    test_mixed_frame_rollback(&suite);
    test_deformable_parameter_transaction(&suite);
    test_library_disclosure(&suite);
    test_catalogue_rows_cover_groups_once(&suite);
    test_five_region_layout_matrix(&suite);
    test_splitter_hit_and_resize(&suite);
    test_null_commands_and_text_lifetime(&suite);
    test_transport_and_diagnostics_controls(&suite);
    test_toolbar_groups_and_draft_gating(&suite);
    test_dynamic_selection_and_paused_drag(&suite);
    test_dynamic_fixture_selection(&suite);
    test_every_dynamic_fixture_is_selectable(&suite);
    test_rigid_presets_visual_runtime(&suite);
    test_coupled_preset_transport(&suite);
    return cms_test_suite_finish(&suite);
}
