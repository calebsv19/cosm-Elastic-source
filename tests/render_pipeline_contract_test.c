#include "connected_mechanics_sim/mechanics/mechanics_deformable.h"
#include "connected_mechanics_sim/mechanics/mechanics_mixed_contact.h"
#include "connected_mechanics_sim/render/mechanics_visual.h"
#include "connected_mechanics_sim/app/app.h"
#include "connected_mechanics_sim/mechanics/mechanics_cloth.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_strand.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid_presentation.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_world.h"
#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/render/mechanics_scalable_presentation.h"
#include "connected_mechanics_sim/render/mechanics_annotation_layout.h"
#include "connected_mechanics_sim/render/mechanics_spring_geometry.h"
#include "connected_mechanics_sim/render/mechanics_visual_style.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/ui/workspace_visual.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "test_support/test_harness.h"

#include "connected_mechanics_sim/session/session.h"
#include <math.h>
#include <float.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static bool start_headless(ConnectedMechanicsAppContext *context) {
    char *argv[] = {(char *)"connected_mechanics_sim", (char *)"--headless"};
    connected_mechanics_sim_app_context_init(context);
    return connected_mechanics_sim_result_is_ok(
               connected_mechanics_sim_app_bootstrap(context, 2, argv)) &&
           connected_mechanics_sim_result_is_ok(
               connected_mechanics_sim_app_config_load(context)) &&
           connected_mechanics_sim_result_is_ok(
               connected_mechanics_sim_app_state_seed(context)) &&
           connected_mechanics_sim_result_is_ok(
               connected_mechanics_sim_app_subsystems_init(context));
}

static bool frame_contains_audit_words(const ConnectedMechanicsRenderPipelineState *, const char *);

static bool text_pointer_is_frame_owned(
    const ConnectedMechanicsRenderPipelineState *pipeline,
    const char *text) {
    uintptr_t pointer = (uintptr_t)(const void *)text;
    uintptr_t begin = (uintptr_t)(const void *)&pipeline->frame_text[0][0];
    uintptr_t end = (uintptr_t)(const void *)
        &pipeline->frame_text[CONNECTED_MECHANICS_WORKSPACE_TEXT_CAPACITY - 1u]
                             [CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH - 1u] + 1u;
    return pointer >= begin && pointer < end;
}

static bool rect_matches(KitRenderRect a, KitRenderRect b) {
    return a.x == b.x && a.y == b.y &&
           a.width == b.width && a.height == b.height;
}

static bool color_matches(KitRenderColor a, KitRenderColor b) {
    return a.r == b.r && a.g == b.g && a.b == b.b && a.a == b.a;
}

static bool frame_contains_text(
    const ConnectedMechanicsRenderPipelineState *pipeline,
    const char *expected) {
    size_t index, used = 0;
    char joined[32768] = {0};
    for (index = 0u; index < pipeline->command_buffer.count; ++index) {
        const KitRenderCommand *command = &pipeline->commands[index];
        if (command->kind == KIT_RENDER_CMD_TEXT) {
            size_t n = strlen(command->data.text.text);
            if (used + n < sizeof(joined)) { memcpy(joined + used, command->data.text.text, n); used += n; joined[used] = '\0'; }
        }
    }
    /* Wrapped Inspector pieces remain consecutive frame-owned draw commands. */
    return strstr(joined, expected) != NULL;
}

static double spring_lateral_half_width(
    const ConnectedMechanicsSpringGeometry *geometry) {
    double half_width = 0.0;
    size_t index;
    for (index = 0u; index < geometry->segment_count; ++index) {
        half_width = fmax(half_width, fabs(geometry->segments[index].point_a.x));
        half_width = fmax(half_width, fabs(geometry->segments[index].point_b.x));
    }
    return half_width;
}

static ConnectedMechanicsScalableClothSource scalable_render_source(void) {
    ConnectedMechanicsScalableClothSource source;
    memset(&source, 0, sizeof(source));
    source.version = CONNECTED_MECHANICS_SCALABLE_CLOTH_SOURCE_VERSION;
    (void)snprintf(source.scene_id, sizeof(source.scene_id), "%s", "render_cloth");
    (void)snprintf(source.label, sizeof(source.label), "%s", "Render cloth");
    source.tier = CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A;
    source.quality = CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD;
    connected_mechanics_sim_scalable_cloth_solve_profile_selected(&source.solve_profile);
    source.rows = 32u; source.columns = 32u; source.spacing_m = 0.1;
    source.top_y_m = 1.0; source.point_mass_kg = 0.01;
    source.anchor_count = 2u;
    source.anchors[0] = (ConnectedMechanicsScalableClothAnchor){0u, 0u, -0.45, 1.0};
    source.anchors[1] = (ConnectedMechanicsScalableClothAnchor){0u, 31u, 1.55, 1.0};
    return source;
}

static void test_scalable_cloth_presentation_contract(CmsTestSuite *suite) {
    ConnectedMechanicsScalableClothSource source = scalable_render_source();
    ConnectedMechanicsScalableClothWorld world;
    ConnectedMechanicsScalableClothRenderPublisher publisher;
    const ConnectedMechanicsScalableClothRenderView *first;
    const ConnectedMechanicsScalableClothRenderView *second;
    uint64_t first_digest;
    connected_mechanics_sim_scalable_cloth_world_init(&world);
    connected_mechanics_sim_scalable_cloth_render_publisher_init(&publisher);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_compile(&source, &world));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_render_publisher_prepare(
        &publisher, world.point_count, world.constraint_count));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_render_publish(
        &publisher, &world, CONNECTED_MECHANICS_SCALABLE_CLOTH_RENDER_LOD_OVERVIEW));
    first = connected_mechanics_sim_scalable_cloth_render_snapshot(&publisher);
    CMS_TEST_REQUIRE(suite, first != NULL);
    first_digest = first->state_digest;
    CMS_TEST_CHECK_MSG(suite,
        first->source_point_count == 1024u && first->source_link_count == 5826u &&
            first->point_stride == 4u && first->link_stride == 4u &&
            first->point_count == 81u && first->link_count == 144u &&
            first->points[0].anchored && first->points[8].anchored &&
            first->points != NULL && first->links != NULL &&
            first->source_quality == CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_STANDARD &&
            first->source_anchor_count == 2u &&
            connected_mechanics_sim_scalable_cloth_solve_profile_validate(&first->solve_profile) &&
            strstr(first->hud.title, "Tier A") != NULL &&
            strstr(first->hud.title, "standard") != NULL &&
            strstr(first->hud.summary, CONNECTED_MECHANICS_SCALABLE_CLOTH_SELECTED_PROFILE_ID) != NULL,
        "K17-S8.2 publishes truthful source/profile identity with both boundary anchors visible");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_world_step(&world, 1.0 / 480.0));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_render_publish(
        &publisher, &world, CONNECTED_MECHANICS_SCALABLE_CLOTH_RENDER_LOD_BALANCED));
    second = connected_mechanics_sim_scalable_cloth_render_snapshot(&publisher);
    CMS_TEST_CHECK_MSG(suite,
        second != NULL && second != first && second->points != first->points &&
            first->state_digest == first_digest && second->state_digest != first_digest &&
            second->point_stride == 2u && second->point_count == 289u && second->link_count == 544u &&
            second->quality_diagnostics.step_count == 1u &&
            second->quality_diagnostics.physical_time_seconds == 1.0 / 480.0 &&
            second->quality_diagnostics.maximum_anchor_position_error_m == 0.0,
        "K17-S7 flips only after a complete coherent-grid batch, preserving the prior immutable view");
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_scalable_cloth_render_publish(
            &publisher, &world, (ConnectedMechanicsScalableClothRenderLod)99) &&
            connected_mechanics_sim_scalable_cloth_render_snapshot(&publisher) == second,
        "invalid presentation input rejects atomically without replacing the published view");
    connected_mechanics_sim_scalable_cloth_render_publisher_destroy(&publisher);
    connected_mechanics_sim_scalable_cloth_world_destroy(&world);
}

static void test_scalable_cloth_runtime_attachment_and_hud(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsScalableClothSource source = scalable_render_source();
    ConnectedMechanicsScalableClothSource invalid_source;
    const ConnectedMechanicsScalableClothRenderView *preserved_view;
    uint64_t preserved_state_digest;
    uint64_t source_digest = connected_mechanics_sim_scalable_cloth_source_digest(&source);
    CMS_TEST_REQUIRE(suite, start_headless(&context));
    context.project_session.document.scalable_cloth_source_present = true;
    context.project_session.document.scalable_cloth_source = source;
    context.project_session.document.active_system =
        CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_session_sync(&context));
    CMS_TEST_REQUIRE(suite, context.scalable_cloth_active &&
        context.scalable_cloth_source_digest == source_digest &&
        context.scalable_cloth_world.point_count == 1024u &&
        connected_mechanics_sim_scalable_cloth_render_snapshot(
            &context.scalable_cloth_publisher) != NULL);
    connected_mechanics_sim_control_play(&context);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_control_advance(&context, 1.0 / 120.0)));
    context.time_diagnostics.backlog_seconds = 0.025;
    context.time_diagnostics.maximum_backlog_seconds = 0.05;
    context.time_diagnostics.backlog_whole_ticks = 3u;
    context.time_diagnostics.clamp_count = 2u;
    context.time_diagnostics.offline_run_count = 1u;
    context.time_diagnostics.last_offline_requested_ticks = 120u;
    context.time_diagnostics.last_offline_executed_ticks = 120u;
    context.time_diagnostics.last_offline_horizon_seconds = 1.0;
    context.time_diagnostics.last_offline_exact = true;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.render_pipeline.snapshot.scalable_cloth_active &&
            context.render_pipeline.snapshot.scalable_cloth_view.step_count == 4u &&
            context.render_pipeline.snapshot.scalable_cloth_view.source_digest == source_digest &&
            context.render_pipeline.snapshot.time_diagnostics.backlog_seconds == 0.025 &&
            context.render_pipeline.snapshot.time_diagnostics.maximum_backlog_seconds == 0.05 &&
            context.render_pipeline.snapshot.time_diagnostics.backlog_whole_ticks == 3u &&
            context.render_pipeline.snapshot.time_diagnostics.clamp_count == 2u &&
            context.render_pipeline.diagnostics.last_command_count >= 200u &&
            frame_contains_text(&context.render_pipeline, "Tier: A · standard") &&
            frame_contains_text(&context.render_pipeline,
                CONNECTED_MECHANICS_SCALABLE_CLOTH_SELECTED_PROFILE_ID) &&
            frame_contains_text(&context.render_pipeline, "anchors") &&
            frame_contains_text(&context.render_pipeline, "retained") &&
            frame_contains_text(&context.render_pipeline, "3 ticks") &&
            frame_contains_text(&context.render_pipeline, "120/120 ticks"),
        "K17-S8.3 attaches and visibly lowers truthful profile, quality, and retained-backlog readback");
    preserved_view = connected_mechanics_sim_scalable_cloth_render_snapshot(
        &context.scalable_cloth_publisher);
    preserved_state_digest = connected_mechanics_sim_scalable_cloth_world_state_digest(
        &context.scalable_cloth_world);
    invalid_source = source;
    invalid_source.solve_profile.version += 1u;
    context.project_session.document.scalable_cloth_source = invalid_source;
    CMS_TEST_CHECK_MSG(suite,
        !connected_mechanics_sim_scalable_cloth_session_sync(&context) &&
        context.scalable_cloth_active &&
        context.scalable_cloth_source_digest == source_digest &&
        connected_mechanics_sim_scalable_cloth_world_state_digest(
            &context.scalable_cloth_world) == preserved_state_digest &&
        connected_mechanics_sim_scalable_cloth_render_snapshot(
            &context.scalable_cloth_publisher) == preserved_view,
        "K17-S8.2 stale or unsupported profile rejection preserves the live world and view");
    context.project_session.document.scalable_cloth_source = source;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_session_sync(&context));
    context.project_session.document.scalable_cloth_source_present = false;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_session_sync(&context));
    CMS_TEST_CHECK_MSG(suite, !context.scalable_cloth_active,
        "removing the source cleanly detaches only the scalable session");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_app_shutdown(&context)));
}

static void test_phase_contract(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsFrameSnapshot before;
    uint64_t tick_before;
    uint64_t layout_before;
    size_t index;
    size_t text_commands = 0u;
    size_t load_lines = 0u;
    size_t support_lines = 0u;
    size_t spring_lines = 0u;
    size_t visual_nodes = 0u;
    size_t visual_springs = 0u;
    size_t visual_loads = 0u;
    size_t visual_trails = 0u;
    bool saw_fixed_size_selected_node = false;
    bool saw_hovered_play_button = false;
    float maximum_load_length = 0.0f;
    KitRenderColor hovered_button_color;
    KitRenderRect play_button;
    CMS_TEST_REQUIRE(suite, start_headless(&context));
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_render_derive(&context),
        "derive rejects missing update snapshot");
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_render_submit(
            &context,
            CONNECTED_MECHANICS_RENDER_SUBMIT_NULL),
        "submit rejects missing derivation");
    connected_mechanics_sim_control_play(&context);
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_result_is_ok(
            connected_mechanics_sim_control_advance(&context, 1.0 / 120.0)));
    CMS_TEST_CHECK_MSG(
        suite,
        context.mechanics_published &&
            context.mechanics_comparison.result_count == 4u &&
            context.dynamic_published &&
            context.dynamic_runtime.measurements.simulation_time_s > 0.0,
        "fixed-step runtime preserves M1 and publishes the M2 dynamic assembly");
    {
        const CorePaneLeafRect *inspector =
            connected_mechanics_sim_workspace_pane(
                &context, CONNECTED_MECHANICS_PANE_RIGHT);
        CMS_TEST_REQUIRE(suite, inspector != NULL);
        CMS_TEST_CHECK_MSG(
            suite,
            connected_mechanics_sim_workspace_select_experiment_at(
                &context,
                inspector->rect.x + 8.0f,
                inspector->rect.y + context.workspace.pane_style.header_height +
                    38.0f + 54.0f + 1.0f) &&
                context.workspace.selected_experiment_index == 1u,
            "inspector comparison rows select a concrete M1 variant");
    }
    context.workspace.dynamic_hover = (ConnectedMechanicsDynamicHit){
        CONNECTED_MECHANICS_DYNAMIC_HIT_NODE,
        1u
    };
    context.workspace.dynamic_selected_node_index = 1u;
    context.workspace.hovered_control =
        CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE;
    CMS_TEST_REQUIRE(suite, cms_ui_controls_sync(&context));
    {
        KitRenderRect rect;
        const CorePaneLeafRect *top = connected_mechanics_sim_workspace_pane(&context, CONNECTED_MECHANICS_PANE_TOP);
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(top, CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE, &rect));
        KitUiInteractionEvent hover = {.type=KIT_UI_INTERACTION_POINTER_MOVE, .x=rect.x+rect.width*.5f, .y=rect.y+14.0f};
        KitUiInteractionResult routed;
        CMS_TEST_REQUIRE(suite, kit_ui_surface_route(&context.workspace.ordinary.surface, &hover, &routed).code == CORE_OK);
    }
    layout_before = context.workspace.diagnostics.layout_revision;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_render_update(&context, 1280u, 800u));
    CMS_TEST_CHECK_MSG(
        suite,
        context.workspace.diagnostics.layout_revision == layout_before + 1u,
        "update owns mutable layout work");
    before = context.render_pipeline.snapshot;
    CMS_TEST_CHECK_MSG(
        suite,
        before.mechanics_published && before.dynamic_published &&
            before.mechanics_comparison.result_count == 4u &&
            before.selected_experiment_index == 1u &&
            before.dynamic_hover.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_NODE &&
            before.dynamic_hover.index == 1u &&
            before.hovered_control == CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE,
        "render snapshot owns the published M1 comparison data");
    tick_before = context.sim_loop.tick_index;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(
        suite,
        memcmp(&before, &context.render_pipeline.snapshot, sizeof(before)) == 0,
        "derive does not mutate immutable snapshot");
    CMS_TEST_CHECK_MSG(
        suite,
        context.sim_loop.tick_index == tick_before,
        "derive does not mutate simulation state");
    CMS_TEST_CHECK_MSG(
        suite,
        context.render_pipeline.diagnostics.last_command_count >= 30u,
        "derive emits the M2 assembly overlay without the foundation grid");
    for (index = 0u;
         index < context.render_pipeline.mechanics_visual.descriptor_count;
         ++index) {
        const ConnectedMechanicsVisualDescriptor *descriptor =
            &context.render_pipeline.mechanics_visual.descriptors[index];
        if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_NODE) {
            visual_nodes += 1u;
            if (descriptor->source_index == 1u && descriptor->radius == 13.0f) {
                saw_fixed_size_selected_node = true;
            }
        } else if (descriptor->kind ==
                   CONNECTED_MECHANICS_VISUAL_SPRING_DAMPER) {
            visual_springs += 1u;
        } else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_LOAD) {
            visual_loads += 1u;
        } else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_TRAIL_SEGMENT) {
            visual_trails += 1u;
        }
    }
    CMS_TEST_CHECK_MSG(
        suite,
        visual_nodes == context.render_pipeline.snapshot.dynamic_assembly.node_count &&
            visual_springs ==
                context.render_pipeline.snapshot.dynamic_assembly.connector_count &&
            visual_loads == 0u && visual_trails == 0u,
        "the focused engineering view omits gravity and motion-history marks that could read as extra members");
    CMS_TEST_CHECK_MSG(suite, saw_fixed_size_selected_node,
        "RS1 keeps the selected mass at its normal 26px rectangle size");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_ui_control_rect(
        connected_mechanics_sim_workspace_pane(&context, CONNECTED_MECHANICS_PANE_TOP),
        CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE,
        &play_button));
    {
        KitUiButtonSpec spec; KitUiButtonStyle style;
        kit_ui_button_spec_init(&spec, "Play"); spec.variant = KIT_UI_BUTTON_VARIANT_PRIMARY; spec.state.hovered = 1;
        CMS_TEST_REQUIRE(suite, kit_ui_button_style_resolve_preset(&context.render_pipeline.derive_context.theme, &spec, &style));
        hovered_button_color = (KitRenderColor){style.fill.r, style.fill.g, style.fill.b, style.fill.a};
    }
    for (index = 0u; index < context.render_pipeline.command_buffer.count; ++index) {
        const KitRenderCommand *command = &context.render_pipeline.commands[index];
        if (command->kind == KIT_RENDER_CMD_RECT &&
            rect_matches(command->data.rect.rect, kit_ui_rect_inset(play_button, 1.0f)) &&
            color_matches(command->data.rect.color, hovered_button_color)) {
            saw_hovered_play_button = true;
        }
        if (command->kind == KIT_RENDER_CMD_LINE) {
            const KitRenderLineCommand *line = &command->data.line;
            if (line->color.r == 209u && line->color.g == 73u &&
                line->color.b == 67u) {
                float dx = line->p1.x - line->p0.x;
                float dy = line->p1.y - line->p0.y;
                float length = sqrtf(dx * dx + dy * dy);
                load_lines += 1u;
                if (length > maximum_load_length) maximum_load_length = length;
            } else if (line->color.r == 27u && line->color.g == 32u &&
                       line->color.b == 38u) {
                spring_lines += 1u;
            }
        }
        if (command->kind == KIT_RENDER_CMD_TEXT) {
            text_commands += 1u;
            CMS_TEST_CHECK_MSG(
                suite,
                text_pointer_is_frame_owned(
                    &context.render_pipeline,
                    command->data.text.text),
                "queued text remains in frame-owned storage");
        }
    }
    CMS_TEST_CHECK_MSG(suite, saw_hovered_play_button,
        "RS1 maps toolbar hover to kit_ui's theme-derived hovered button state");
    CMS_TEST_CHECK_MSG(suite,
        frame_contains_text(&context.render_pipeline, "[+] Cloth (9)"),
        "Assembly inventory exposes the collapsed cloth family and its example count");
    CMS_TEST_CHECK_MSG(suite,
        frame_contains_text(&context.render_pipeline, "[-] 2D examples (28)"),
        "Assembly inventory keeps its original-system catalogue heading above rows");
    CMS_TEST_CHECK_MSG(suite,
        !frame_contains_text(&context.render_pipeline, "Working Draft (not yet applied)"),
        "catalogue heading does not overlay a second draft-status text row");
    CMS_TEST_CHECK_MSG(
        suite,
        load_lines == 0u && maximum_load_length == 0.0f,
        "gravity alone does not lower a red load arrow into the assembly view");
    CMS_TEST_CHECK_MSG(
        suite,
        support_lines == 0u && spring_lines >= 60u,
        "M5R retains the fixed five-turn spring while point masses lower as circular rings");
    CMS_TEST_CHECK_MSG(suite, text_commands >= 9u, "workspace includes expected text commands");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_render_submit(
            &context,
            CONNECTED_MECHANICS_RENDER_SUBMIT_NULL));
    CMS_TEST_CHECK_MSG(
        suite,
        context.render_pipeline.diagnostics.null_submits == 1u,
        "null submit diagnostic increments");
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_render_submit(
            &context,
            CONNECTED_MECHANICS_RENDER_SUBMIT_NULL),
        "one derived frame cannot be submitted twice");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_render_update(&context, 800u, 600u) &&
            connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_render_submit(
            &context,
            CONNECTED_MECHANICS_RENDER_SUBMIT_VULKAN),
        "Vulkan submission requires explicit backend attachment");
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_result_is_ok(
            connected_mechanics_sim_app_shutdown(&context)),
        "pipeline shutdown participates in lifecycle cleanup");
}

static void test_fixed_turn_spring_geometry(CmsTestSuite *suite) {
    const ConnectedMechanicsMechanicsVisualStyle *style =
        connected_mechanics_sim_mechanics_visual_style(
            CONNECTED_MECHANICS_MECHANICS_STYLE_SPRING_DEFAULT);
    ConnectedMechanicsSpringGeometry compressed;
    ConnectedMechanicsSpringGeometry neutral;
    ConnectedMechanicsSpringGeometry extended;

    CMS_TEST_REQUIRE(suite, style != NULL);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_spring_geometry_build(
        &compressed, (CoreViewport3DVec3d){0.0, 0.0, 0.0},
        (CoreViewport3DVec3d){0.0, 0.35, 0.0}, style).code == CORE_OK);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_spring_geometry_build(
        &neutral, (CoreViewport3DVec3d){0.0, 0.0, 0.0},
        (CoreViewport3DVec3d){0.0, 1.10, 0.0}, style).code == CORE_OK);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_spring_geometry_build(
        &extended, (CoreViewport3DVec3d){0.0, 0.0, 0.0},
        (CoreViewport3DVec3d){0.0, 2.60, 0.0}, style).code == CORE_OK);
    CMS_TEST_CHECK_MSG(
        suite,
        style->spring_turn_count == 5u &&
            !compressed.compact && !neutral.compact && !extended.compact &&
            compressed.segment_count == 60u && neutral.segment_count == 60u &&
            extended.segment_count == 60u,
        "M5R spring topology stays fixed through compression, rest, and extension");
    CMS_TEST_CHECK_MSG(
        suite,
        fabs(spring_lateral_half_width(&compressed) -
                 spring_lateral_half_width(&neutral)) < 1e-9 &&
            fabs(spring_lateral_half_width(&neutral) -
                 spring_lateral_half_width(&extended)) < 1e-9,
        "M5R spring extension changes axial pitch only, never lateral width");
    CMS_TEST_CHECK_MSG(
        suite,
        compressed.segments[0].point_a.x == 0.0 &&
            compressed.segments[0].point_a.y == 0.0 &&
            fabs(compressed.segments[0].point_b.x) > 1e-9 &&
            fabs(compressed.segments[compressed.segment_count - 1u].point_b.x) < 1e-9 &&
            fabs(compressed.segments[compressed.segment_count - 1u].point_b.y - 0.35) < 1e-9,
        "M5R begins and ends the visible coil at the physical spring endpoints without straight leads");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_spring_geometry_build(
        &compressed, (CoreViewport3DVec3d){0.0, 0.0, 0.0},
        (CoreViewport3DVec3d){0.0, 0.10, 0.0}, style).code == CORE_OK);
    CMS_TEST_CHECK_MSG(
        suite, compressed.compact && compressed.segment_count == 1u,
        "M5R uses only the defined compact glyph below the readability threshold");
}

static void test_authored_external_load_visual_contract(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    size_t descriptor_index;
    size_t command_index;
    size_t visual_loads = 0u;
    size_t red_load_strokes = 0u;

    CMS_TEST_REQUIRE(suite, start_headless(&context));
    context.dynamic_assembly.nodes[1u].external_force_x_n = 4.0;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_dynamic_runtime_reset(
        &context.dynamic_assembly, &context.dynamic_runtime));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    for (descriptor_index = 0u;
         descriptor_index < context.render_pipeline.mechanics_visual.descriptor_count;
         ++descriptor_index) {
        if (context.render_pipeline.mechanics_visual.descriptors[descriptor_index].kind ==
            CONNECTED_MECHANICS_VISUAL_LOAD) {
            visual_loads += 1u;
        }
    }
    for (command_index = 0u;
         command_index < context.render_pipeline.command_buffer.count;
         ++command_index) {
        const KitRenderCommand *command =
            &context.render_pipeline.commands[command_index];
        if (command->kind == KIT_RENDER_CMD_LINE &&
            command->data.line.color.r == 209u &&
            command->data.line.color.g == 73u &&
            command->data.line.color.b == 67u) {
            red_load_strokes += 1u;
        }
    }
    CMS_TEST_CHECK_MSG(suite,
        visual_loads == 1u && red_load_strokes == 3u,
        "an authored external load retains its explicit red visual");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_app_shutdown(&context)));
}

static void test_strand_visual_publication(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    size_t descriptor_index;
    size_t strand_segments = 0u;
    CMS_TEST_REQUIRE(suite, start_headless(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_strand_seed_hair_wind(
        &context.dynamic_assembly));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_dynamic_runtime_reset(
        &context.dynamic_assembly, &context.dynamic_runtime));
    context.dynamic_published = true;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    for (descriptor_index = 0u;
         descriptor_index < context.render_pipeline.mechanics_visual.descriptor_count;
         ++descriptor_index) {
        if (context.render_pipeline.mechanics_visual.descriptors[descriptor_index].kind ==
            CONNECTED_MECHANICS_VISUAL_STRAND_SEGMENT) strand_segments += 1u;
    }
    CMS_TEST_CHECK_MSG(suite,
        strand_segments == context.dynamic_assembly.node_count - 1u,
        "compiled stretch topology publishes one visible segment per hair link");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_app_shutdown(&context)));
}

static void test_cloth_attachment_visual_contract(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    size_t index;
    bool saw_left_attachment = false;
    bool saw_right_attachment = false;
    CMS_TEST_REQUIRE(suite, start_headless(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_cloth_seed_hanging_patch(
        &context.dynamic_assembly));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_dynamic_runtime_reset(
        &context.dynamic_assembly, &context.dynamic_runtime));
    context.dynamic_published = true;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    for (index = 0u;
         index < context.render_pipeline.mechanics_visual.descriptor_count;
         ++index) {
        const ConnectedMechanicsVisualDescriptor *descriptor =
            &context.render_pipeline.mechanics_visual.descriptors[index];
        if (descriptor->kind != CONNECTED_MECHANICS_VISUAL_NODE || descriptor->radius != 8.0f) {
            continue;
        }
        if (descriptor->source_index == 0u) saw_left_attachment = true;
        if (descriptor->source_index == 2u) saw_right_attachment = true;
    }
    CMS_TEST_CHECK_MSG(suite, saw_left_attachment && saw_right_attachment,
        "attachment-held cloth corners publish the compact anchor visual instead of movable masses");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_app_shutdown(&context)));
}

static void test_static_collider_visual_contract(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    size_t index;
    bool saw_floor = false;
    CMS_TEST_REQUIRE(suite, start_headless(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_cloth_seed_hanging_patch_on_floor(
        &context.dynamic_assembly));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_dynamic_runtime_reset(
        &context.dynamic_assembly, &context.dynamic_runtime));
    context.dynamic_published = true;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    for (index = 0u; index < context.render_pipeline.mechanics_visual.descriptor_count; ++index) {
        const ConnectedMechanicsVisualDescriptor *descriptor =
            &context.render_pipeline.mechanics_visual.descriptors[index];
        if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_STATIC_BOX &&
            descriptor->source_index == 0u) saw_floor = true;
    }
    CMS_TEST_CHECK_MSG(suite, saw_floor,
        "K5's authored static floor lowers as an explicit collider visual, separate from the cloth edges");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_app_shutdown(&context)));
}

static void test_selected_spring_property_render_contract(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    const CorePaneLeafRect *inspector;
    ConnectedMechanicsSpringPropertyCandidate candidate;
    size_t property;
    size_t sliders = 0u;

    CMS_TEST_REQUIRE(suite, start_headless(&context));
    context.workspace.dynamic_selected_connector_index = 0u;
    context.workspace.dynamic_selected_node_index = UINT32_MAX;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_edit(&context));
    inspector = connected_mechanics_sim_workspace_pane(&context, CONNECTED_MECHANICS_PANE_RIGHT);
    CMS_TEST_REQUIRE(suite, inspector != NULL);
    context.workspace.dynamic_hovered_spring_property = CONNECTED_MECHANICS_SPRING_PROPERTY_STIFFNESS;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_update(&context, 1280u, 800u));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_derive(&context));
    for (property = CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH;
         property < CONNECTED_MECHANICS_SPRING_PROPERTY_COUNT; ++property) {
        size_t command;
        CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_spring_property_candidate(
            inspector, (ConnectedMechanicsSpringProperty)property, &candidate));
        for (command = 0u; command < context.render_pipeline.command_buffer.count; ++command) {
            const KitRenderCommand *item = &context.render_pipeline.commands[command];
            if (item->kind == KIT_RENDER_CMD_RECT &&
                item->data.rect.rect.y == candidate.bounds.y &&
                item->data.rect.rect.height == candidate.bounds.height) {
                sliders += 1u;
                break;
            }
        }
    }
    CMS_TEST_CHECK_MSG(suite,
        sliders == CONNECTED_MECHANICS_SPRING_PROPERTY_COUNT &&
            context.render_pipeline.snapshot.dynamic_hovered_spring_property ==
                CONNECTED_MECHANICS_SPRING_PROPERTY_STIFFNESS,
        "RS1 renders all selected-spring kit_ui sliders from immutable hover state");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_submit(
        &context, CONNECTED_MECHANICS_RENDER_SUBMIT_NULL));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_app_shutdown(&context)));
}

static void test_rejected_dynamic_frame_remains_renderable(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsResult result;

    CMS_TEST_REQUIRE(suite, start_headless(&context));
    context.dynamic_assembly.nodes[1u].mass_kg = DBL_MIN;
    context.dynamic_assembly.nodes[1u].external_force_x_n = 1.0;
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_dynamic_runtime_reset(
            &context.dynamic_assembly,
            &context.dynamic_runtime));
    connected_mechanics_sim_control_play(&context);
    result = connected_mechanics_sim_control_advance(&context, 1.0 / 120.0);
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_result_is_ok(result) &&
            context.sim_loop.paused,
        "rejected dynamic frame pauses before publication");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_render_update(&context, 1280u, 800u));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(
        suite,
        connected_mechanics_sim_render_submit(
            &context,
            CONNECTED_MECHANICS_RENDER_SUBMIT_NULL),
        "the last finite runtime remains drawable after a rejected frame");
    CMS_TEST_REQUIRE(
        suite,
        connected_mechanics_sim_result_is_ok(
            connected_mechanics_sim_app_shutdown(&context)));
}

static void test_high_density_dynamic_frame_recovery(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    size_t default_capacity;
    uint32_t index;

    CMS_TEST_REQUIRE(suite, start_headless(&context));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_viewport_set_device_scale(&context, 2.0));
    connected_mechanics_sim_control_play(&context);
    for (index = 0u; index < CONNECTED_MECHANICS_DYNAMIC_TRAIL_CAPACITY + 4u;
         ++index) {
        CMS_TEST_REQUIRE(suite,
            connected_mechanics_sim_result_is_ok(
                connected_mechanics_sim_control_advance(&context, 1.0 / 120.0)));
    }
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 2560u, 1440u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(
        suite,
        context.render_pipeline.diagnostics.last_derive_code == CORE_OK &&
            context.render_pipeline.diagnostics.last_command_count <
                CONNECTED_MECHANICS_WORKSPACE_COMMAND_CAPACITY &&
            context.render_pipeline.diagnostics.last_text_count <
                CONNECTED_MECHANICS_WORKSPACE_TEXT_CAPACITY,
        "retina-scale dynamic trail remains within RS1 frame capacity");

    default_capacity = context.render_pipeline.command_buffer.capacity;
    context.render_pipeline.command_buffer.capacity = 1u;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 2560u, 1440u));
    CMS_TEST_CHECK_MSG(
        suite,
        !connected_mechanics_sim_render_derive(&context) &&
            context.render_pipeline.diagnostics.last_derive_code ==
                CORE_ERR_INVALID_ARG &&
            strcmp(context.render_pipeline.diagnostics.last_derive_message,
                   "command buffer full") == 0,
        "RS1 retains the concrete derive failure instead of a generic pause");

    context.render_pipeline.command_buffer.capacity = default_capacity;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 2560u, 1440u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(
        suite,
        context.render_pipeline.diagnostics.last_derive_code == CORE_OK,
        "a recovered derive frame is not blocked by the prior partial frame");
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_result_is_ok(
            connected_mechanics_sim_app_shutdown(&context)));
}

static void test_r3a_measurement_overlay(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    size_t command;
    size_t construction_lines = 0u;
    size_t spring_key_count = 0u;
    size_t gravity_key_count = 0u;
    size_t net_key_count = 0u;
    bool has_equation_strip = false;
    bool saw_left_dimension_label = false;
    bool annotation_clip_active = false;
    KitRenderRect annotation_clip = {0};

    CMS_TEST_REQUIRE(suite, start_headless(&context));
    context.workspace.dynamic_selected_connector_index = UINT32_MAX;
    context.workspace.dynamic_selected_node_index = UINT32_MAX;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.render_pipeline.measurements.dynamic_visible &&
            context.render_pipeline.measurements.summary_spring_count == 1u &&
            context.render_pipeline.measurements.summary_springs[0].connector_index == 0u &&
            context.render_pipeline.measurements.summary_springs[0].length_m > 0.0 &&
            context.render_pipeline.measurements.summary_springs[0].authored_length_m > 0.0 &&
            context.render_pipeline.measurements.summary_springs[0].supports_complete_net_force &&
            !context.render_pipeline.measurements.has_selected_spring &&
            !context.render_pipeline.measurements.spring_detail_visible &&
            !context.render_pipeline.measurement_layout.equation_visible &&
            context.render_pipeline.measurement_layout.summary_springs[0].visible,
        "R3A.2 defaults the sole published spring to explanatory geometry without selection-only detail");
    {
        const ConnectedMechanicsSpringMeasurementLayout *spring =
            &context.render_pipeline.measurement_layout.summary_springs[0];
        const float dimension_rail_x = (spring->dimension_a.x + spring->dimension_b.x) * 0.5f;
        const float spring_x = (spring->endpoint_a.x + spring->endpoint_b.x) * 0.5f;
        const float physical_left = fminf(spring->endpoint_a.x, spring->endpoint_b.x);
        const float physical_right = fmaxf(spring->endpoint_a.x, spring->endpoint_b.x);
        const float physical_top = fminf(spring->endpoint_a.y, spring->endpoint_b.y);
        const float physical_bottom = fmaxf(spring->endpoint_a.y, spring->endpoint_b.y);
        CMS_TEST_CHECK_MSG(suite,
            spring->rail_rows[0].x <= physical_left ||
                spring->rail_rows[0].x >= physical_right,
            "R3A.3D keeps the running spring label anchor outside the physical span");
        CMS_TEST_CHECK_MSG(suite,
            spring->rail_rows[0].y > physical_top + 20.0f &&
                spring->rail_rows[0].y < physical_bottom - 20.0f,
            "R3A.3D keeps the running spring label clear of both endpoint glyphs");
        for (command = 0u; command < context.render_pipeline.command_buffer.count; ++command) {
            const KitRenderCommand *item = &context.render_pipeline.commands[command];
            if (item->kind == KIT_RENDER_CMD_SET_CLIP) {
                annotation_clip_active = true;
                annotation_clip = item->data.clip.rect;
            } else if (item->kind == KIT_RENDER_CMD_CLEAR_CLIP) {
                annotation_clip_active = false;
            }
            if (item->kind == KIT_RENDER_CMD_TEXT &&
                strncmp(item->data.text.text, "dL  ", 4u) == 0) {
                const CorePaneLeafRect *center = connected_mechanics_sim_workspace_pane(
                    &context, CONNECTED_MECHANICS_PANE_CENTER);
                CMS_TEST_REQUIRE(suite, center != NULL);
                CMS_TEST_CHECK_MSG(suite, annotation_clip_active &&
                    annotation_clip.y >= center->rect.y + context.workspace.pane_style.header_height &&
                    annotation_clip.y + annotation_clip.height <= center->rect.y + center->rect.height,
                    "measurement labels stay clipped below viewport chrome");
            }
            if (item->kind == KIT_RENDER_CMD_TEXT &&
                strncmp(item->data.text.text, "dL  ", 4u) == 0 && dimension_rail_x < spring_x) {
                KitRenderTextMetrics metrics;
                saw_left_dimension_label = true;
                CMS_TEST_REQUIRE(suite, kit_render_measure_text(
                    &context.render_pipeline.derive_context, item->data.text.font_role,
                    item->data.text.text_tier, item->data.text.text, &metrics).code == CORE_OK);
                CMS_TEST_CHECK_MSG(suite,
                    fabsf((item->data.text.origin.x + metrics.width_px) - dimension_rail_x + 10.0f) < 0.01f,
                    "R3A.3D right-aligns each left-side dimension label to the fixed rail gap");
            }
        }
        CMS_TEST_CHECK_MSG(suite, dimension_rail_x >= spring_x || saw_left_dimension_label,
            "R3A.3D emits a measurable left-side dimension label when the rail is left of the spring");
    }
    for (command = 0u; command < context.render_pipeline.command_buffer.count; ++command) {
        const KitRenderCommand *item = &context.render_pipeline.commands[command];
        if (item->kind == KIT_RENDER_CMD_LINE &&
            item->data.line.color.r == 112u && item->data.line.color.g == 124u &&
            item->data.line.color.b == 136u && item->data.line.thickness == 1.0f) {
            construction_lines += 1u;
        }
        if (item->kind == KIT_RENDER_CMD_RECT &&
            item->data.rect.rect.height == 64.0f) {
            has_equation_strip = true;
        }
        if (item->kind == KIT_RENDER_CMD_TEXT) {
            if (strcmp(item->data.text.text, "Spring") == 0) spring_key_count += 1u;
            if (strcmp(item->data.text.text, "Gravity") == 0) gravity_key_count += 1u;
            if (strcmp(item->data.text.text, "Net") == 0) net_key_count += 1u;
        }
    }
    CMS_TEST_CHECK_MSG(suite,
        construction_lines >= 5u && !has_equation_strip &&
            spring_key_count == 1u && gravity_key_count == 1u && net_key_count == 1u,
        "R3A.3 keeps unselected running view to thin construction geometry with one bottom force key");
    context.workspace.dynamic_selected_connector_index = 0u;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.render_pipeline.measurements.spring_detail_visible &&
            context.render_pipeline.measurement_layout.equation_visible,
        "R3A.2 restores full dimension and calculation detail for an explicitly selected spring");
    context.workspace.dynamic_selected_connector_index = UINT32_MAX;
    context.workspace.dynamic_selected_node_index = 1u;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.render_pipeline.measurements.mass_detail_visible &&
            context.render_pipeline.measurements.has_selected_mass &&
            context.render_pipeline.measurement_layout.mass_detail_visible,
        "R3A.2 exposes the mass inspector only for an explicitly selected movable mass");
    context.dynamic_edit_mode = true;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(suite, !context.render_pipeline.measurements.dynamic_visible,
        "R3A suppresses result callouts while the assembly is an unpublished draft");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_app_shutdown(&context)));
}

static void test_r3a_multispring_measurement_overlay(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;

    CMS_TEST_REQUIRE(suite, start_headless(&context));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_dynamic_assembly_seed_two_mass_chain(
            &context.dynamic_assembly) &&
        connected_mechanics_sim_dynamic_runtime_reset(
            &context.dynamic_assembly, &context.dynamic_runtime));
    context.workspace.dynamic_selected_connector_index = UINT32_MAX;
    context.workspace.dynamic_selected_node_index = UINT32_MAX;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.render_pipeline.measurements.summary_spring_count == 2u &&
            context.render_pipeline.annotation_facts.connector_count == 2u &&
            context.render_pipeline.annotation_facts.movable_mass_count == 2u &&
            context.render_pipeline.annotation_records.relation_count == 2u &&
            context.render_pipeline.annotation_records.body_count == 2u &&
            context.render_pipeline.annotation_records.bodies[0].incident_relation_count == 2u &&
            !context.render_pipeline.annotation_policy.has_selected_connector &&
            context.render_pipeline.annotation_policy.visible_summary_relation_count == 2u &&
            context.render_pipeline.measurement_layout.summary_spring_count == 2u &&
            context.render_pipeline.measurement_layout.summary_springs[0].visible &&
            context.render_pipeline.measurement_layout.summary_springs[1].visible &&
            !context.render_pipeline.measurements.has_selected_spring,
        "R3A.2 renders calm per-spring scene summaries for the unselected two-mass chain");
    context.workspace.dynamic_selected_connector_index = 1u;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.render_pipeline.measurements.has_selected_spring &&
            context.render_pipeline.annotation_policy.has_selected_connector &&
            context.render_pipeline.annotation_policy.selected_connector_index == 1u &&
            context.render_pipeline.measurements.spring_detail_visible &&
            context.render_pipeline.measurements.selected_spring.connector_index == 1u &&
            context.render_pipeline.measurement_layout.selected_spring.visible,
        "R3A.2 promotes only the selected chain spring to detailed inspection");
    context.workspace.dynamic_selected_connector_index = UINT32_MAX;
    context.workspace.dynamic_selected_node_index = 1u;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.render_pipeline.measurements.mass_detail_visible &&
            context.render_pipeline.annotation_policy.has_selected_mass &&
            context.render_pipeline.annotation_policy.selected_mass_index == 1u &&
            context.render_pipeline.measurements.has_selected_mass &&
            context.render_pipeline.measurements.selected_mass.incident_connector_count == 2u &&
            context.render_pipeline.measurements.selected_mass.net_force_y_n ==
                context.render_pipeline.measurements.selected_mass.connector_force_y_n +
                context.render_pipeline.measurements.selected_mass.external_force_y_n +
                context.render_pipeline.measurements.selected_mass.gravity_force_y_n &&
            context.render_pipeline.measurement_layout.selected_mass.visible &&
            context.render_pipeline.annotation_policy.visible_summary_relation_count == 0u &&
            !context.render_pipeline.measurements.summary_springs[0].summary_visible &&
            !context.render_pipeline.measurements.summary_springs[1].summary_visible &&
            !context.render_pipeline.measurements.has_selected_spring,
        "R3A.3C promotes typed selected-body graph detail while culling redundant incident summaries");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_app_shutdown(&context)));
}

static void test_r3a_annotation_layout_priority(CmsTestSuite *suite) {
    ConnectedMechanicsAnnotationLayout layout;
    KitRenderRect placed;
    const KitRenderRect viewport = {0.0f, 0.0f, 320.0f, 240.0f};
    const KitRenderRect hud = {0.0f, 186.0f, 320.0f, 54.0f};
    connected_mechanics_sim_mechanics_annotation_layout_init(&layout);
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_mechanics_annotation_layout_reserve(
            &layout, hud, CONNECTED_MECHANICS_ANNOTATION_PRIORITY_HUD));
    CMS_TEST_CHECK_MSG(suite,
        connected_mechanics_sim_mechanics_annotation_layout_place(&layout,
            (KitRenderRect){16.0f, 186.0f, 116.0f, 20.0f}, viewport,
            CONNECTED_MECHANICS_ANNOTATION_PRIORITY_SUMMARY, &placed) &&
            placed.y < hud.y,
        "R3A.3B moves a low-priority summary away from a reserved HUD region");
    CMS_TEST_CHECK_MSG(suite,
        connected_mechanics_sim_mechanics_annotation_layout_place(&layout,
            (KitRenderRect){16.0f, 32.0f, 176.0f, 80.0f}, viewport,
            CONNECTED_MECHANICS_ANNOTATION_PRIORITY_SELECTION, &placed) &&
            placed.x == 16.0f && placed.y == 32.0f,
        "R3A.3B grants an unobstructed selection its stable preferred annotation slot");
}

static void test_rigid_shape_faithful_visual_contract(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsRigidWorldDiagnostics diagnostics;
    const ConnectedMechanicsMechanicsVisualFrame *visual;
    size_t index;
    size_t circles = 0u;
    size_t boxes = 0u;
    size_t pivots = 0u;
    size_t wheels = 0u;
    size_t spans = 0u;
    size_t proxy_nodes = 0u;
    bool rotor_dimensions_match = false;
    bool rigid_symbols_black = true;

    CMS_TEST_REQUIRE(suite, start_headless(&context));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_rigid_seed_rotor_contact(&context.rigid_world) &&
        connected_mechanics_sim_rigid_world_reset(
            &context.rigid_world, &context.rigid_world_state, &diagnostics) &&
        connected_mechanics_sim_rigid_sync_visual_proxy("rigid_rotor_contact_v1",
            &context.rigid_world, &context.rigid_world_state,
            &context.dynamic_assembly, &context.dynamic_runtime));
    context.rigid_published = true;
    context.dynamic_published = true;
    context.workspace.dynamic_selected_node_index = 1u;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    visual = &context.render_pipeline.mechanics_visual;
    for (index = 0u; index < visual->descriptor_count; ++index) {
        const ConnectedMechanicsVisualDescriptor *descriptor = &visual->descriptors[index];
        if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_RIGID_BOX) {
            boxes += 1u;
            rotor_dimensions_match = fabs(descriptor->point_b.x - 0.18) < 1e-9 &&
                fabs(descriptor->point_b.y - 0.055) < 1e-9 &&
                fabs(descriptor->angle_rad - context.rigid_world_state.bodies[1].angle_rad) < 1e-9;
            rigid_symbols_black = rigid_symbols_black &&
                color_matches(descriptor->color, (KitRenderColor){27u, 32u, 38u, 255u});
        } else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_RIGID_PIVOT) {
            pivots += 1u;
        } else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_NODE) {
            proxy_nodes += 1u;
        }
    }
    CMS_TEST_CHECK_MSG(suite,
        boxes == 1u && pivots == 1u && proxy_nodes == 0u && rotor_dimensions_match &&
            rigid_symbols_black,
        "R1 preserves authoritative rigid box dimensions, angle, and black engineering symbol without proxy-square lowering");

    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_rigid_seed_pulley_counterweight(&context.rigid_world) &&
        connected_mechanics_sim_rigid_world_reset(
            &context.rigid_world, &context.rigid_world_state, &diagnostics) &&
        connected_mechanics_sim_rigid_sync_visual_proxy("rigid_pulley_counterweight_v1",
            &context.rigid_world, &context.rigid_world_state,
            &context.dynamic_assembly, &context.dynamic_runtime));
    context.workspace.dynamic_selected_node_index = UINT32_MAX;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    visual = &context.render_pipeline.mechanics_visual;
    circles = boxes = pivots = wheels = spans = proxy_nodes = 0u;
    for (index = 0u; index < visual->descriptor_count; ++index) {
        const ConnectedMechanicsVisualDescriptor *descriptor = &visual->descriptors[index];
        if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_RIGID_CIRCLE) circles += 1u;
        else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_RIGID_BOX) boxes += 1u;
        else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_RIGID_PIVOT) pivots += 1u;
        else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_PULLEY_WHEEL) {
            wheels += 1u;
            rigid_symbols_black = rigid_symbols_black &&
                color_matches(descriptor->color, (KitRenderColor){27u, 32u, 38u, 255u});
            CMS_TEST_CHECK_MSG(suite, fabs(descriptor->radius - 0.14f) < 1e-6f,
                "R1 pulley wheel descriptor preserves the authored finite radius");
        } else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_PULLEY_SPAN) spans += 1u;
        else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_NODE) proxy_nodes += 1u;
    }
    CMS_TEST_CHECK_MSG(suite,
        circles == 2u && boxes == 0u && pivots == 1u && wheels == 1u &&
            spans == 2u && proxy_nodes == 0u &&
            context.render_pipeline.command_buffer.count > 40u && rigid_symbols_black,
        "R2 lowers black circular counterweights and finite pulley hardware with tangent rope spans");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_app_shutdown(&context)));
}

static void test_rigid_inspector_absent_k14_source_readback(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsRigidWorldDiagnostics diagnostics;

    CMS_TEST_REQUIRE(suite, start_headless(&context));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_rigid_seed_pulley_counterweight(&context.rigid_world) &&
        connected_mechanics_sim_rigid_world_reset(
            &context.rigid_world, &context.rigid_world_state, &diagnostics) &&
        connected_mechanics_sim_rigid_sync_visual_proxy("rigid_pulley_counterweight_v1",
            &context.rigid_world, &context.rigid_world_state,
            &context.dynamic_assembly, &context.dynamic_runtime));
    context.rigid_published = true;
    context.dynamic_published = true;
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(suite,
        frame_contains_text(&context.render_pipeline, "not attached") &&
            !frame_contains_text(&context.render_pipeline, "none0000000000000000"),
        "K15 renders an absent K14 source as not attached without a synthetic zero digest");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_app_shutdown(&context)));
}

static void test_k16_composable_inspector_readback(CmsTestSuite *suite) {
    static const char request[] =
        "CMS_COMPOSABLE_2D_PRESET_REQUEST 1.0\n"
        "family,cloth_grid\n"
        "scene_id,ai_cloth_grid_3x3_v1\n"
        "label,AI cloth grid 3x3\n"
        "grid,3,3,0.20,1.20,0.075\n"
        "anchor,0,0,-0.20,1.20\n"
        "anchor,0,2,0.20,1.20\n";
    ConnectedMechanicsAppContext context;
    ConnectedMechanicsComposablePresetResult result;
    CMS_TEST_REQUIRE(suite, start_headless(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_begin_dynamic_edit(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_apply_composable_cloth_request(
        &context, request, &result));
    CMS_TEST_REQUIRE(suite,
        connected_mechanics_sim_render_update(&context, 1280u, 800u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(suite,
        context.render_pipeline.snapshot.mixed_scene_readback.candidate &&
            context.render_pipeline.snapshot.mixed_scene_readback.source_valid &&
            context.render_pipeline.snapshot.mixed_scene_readback.point_count == 9u &&
            context.render_pipeline.snapshot.mixed_scene_readback.attachment_count == 2u &&
            context.render_pipeline.snapshot.mixed_scene_readback.source_digest == result.candidate_digest &&
            frame_contains_text(&context.render_pipeline, "K16 source: CANDIDATE") &&
            frame_contains_text(&context.render_pipeline, "Graph: 9/16 points") &&
            frame_contains_text(&context.render_pipeline, "Attachments: 2") &&
            frame_contains_audit_words(&context.render_pipeline, "Provenance: ai_cloth_grid_3x3_v1") &&
            frame_contains_text(&context.render_pipeline, "Digest:"),
        "K16-S3 Inspector renders immutable candidate validity, graph, attachment, provenance, and digest readback");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_workspace_revert_dynamic_draft(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(
        connected_mechanics_sim_app_shutdown(&context)));
}

static void test_mixed_floor_geometry(CmsTestSuite *suite) {
    ConnectedMechanicsFrameSnapshot snapshot={0};ConnectedMechanicsMechanicsVisualFrame frame;
    ConnectedMechanicsRigidWorldDiagnostics d;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_seed_contact_rope(&snapshot.dynamic_assembly));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_seed_contact_load_floor(&snapshot.rigid_world));
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_rigid_world_reset(&snapshot.rigid_world,&snapshot.rigid_world_state,&d));
    snapshot.dynamic_published=true;snapshot.rigid_published=true;snapshot.coupled=true;snapshot.mixed_contact_mode=1;
    CMS_TEST_REQUIRE(suite,connected_mechanics_sim_mechanics_visual_build(&frame,&snapshot).code==CORE_OK);
    bool floor=false;
    for(size_t i=0;i<frame.descriptor_count;++i)if(frame.descriptors[i].kind==CONNECTED_MECHANICS_VISUAL_RIGID_BOX && frame.descriptors[i].source_index==1) {
        floor=true;CMS_TEST_CHECK(suite,fabs(frame.descriptors[i].point_b.x-1.2)<1e-12 && fabs(frame.descriptors[i].point_b.y-.1)<1e-12);
    }
    CMS_TEST_CHECK(suite,floor);
}

static void test_energy_publication(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    CMS_TEST_REQUIRE(suite, start_headless(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_seed_soft_patch(&context.dynamic_assembly));
    context.dynamic_assembly.gravity_y_m_per_s2=0;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_dynamic_runtime_reset(&context.dynamic_assembly,&context.dynamic_runtime));
    context.dynamic_runtime.nodes[0].position_x_m+=.02;
    context.dynamic_published=true;context.rigid_published=false;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_update(&context,1280,1000) && connected_mechanics_sim_render_derive(&context));
    ConnectedMechanicsEnergyReadback e=context.render_pipeline.snapshot.particle_energy;
    CMS_TEST_CHECK(suite, e.valid && e.complete && e.elastic_j>0 && e.kinetic_j==0 && e.total_j==e.elastic_j);
    CMS_TEST_CHECK(suite, frame_contains_text(&context.render_pipeline,"Kinetic:") && frame_contains_text(&context.render_pipeline,"Elastic:") && frame_contains_text(&context.render_pipeline,"Total mechanical:"));
    context.dynamic_draft_assembly=context.dynamic_assembly;
    context.dynamic_draft_runtime=context.dynamic_runtime;
    context.dynamic_draft_runtime.nodes[0].position_x_m+=.02;
    context.dynamic_edit_mode=true;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_update(&context,1280,1000));
    CMS_TEST_CHECK(suite, context.render_pipeline.snapshot.particle_energy.elastic_j>e.elastic_j && context.dynamic_runtime.nodes[0].position_x_m!=context.dynamic_draft_runtime.nodes[0].position_x_m);
    context.dynamic_edit_mode=false;context.dynamic_assembly.constraints[0].compliance_m_per_n=0;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_update(&context,1280,1000) && connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK(suite, !context.render_pipeline.snapshot.particle_energy.complete && frame_contains_text(&context.render_pipeline,"Total unavailable:") && frame_contains_text(&context.render_pipeline,"Elastic (partial):"));
    context.rigid_published=true;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_update(&context,1280,1000));
    CMS_TEST_CHECK(suite, !context.render_pipeline.snapshot.particle_energy.valid);
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(connected_mechanics_sim_app_shutdown(&context)));
}

/* Inspector lines wrap at word boundaries; concatenated draw text drops the
 * inter-line whitespace. Match the words across that presentation boundary. */
static bool frame_contains_audit_words(const ConnectedMechanicsRenderPipelineState *pipeline,
    const char *expected) {
    char actual[32768] = {0}, needle[512] = {0};
    size_t used = 0u, n = 0u;
    for (size_t i = 0u; i < pipeline->command_buffer.count; ++i) {
        const KitRenderCommand *command = &pipeline->commands[i];
        if (command->kind != KIT_RENDER_CMD_TEXT) continue;
        for (const char *p = command->data.text.text; *p != '\0' && used + 1u < sizeof(actual); ++p)
            if (*p != ' ' && *p != '\n' && *p != '\t') actual[used++] = *p;
    }
    for (const char *p = expected; *p != '\0' && n + 1u < sizeof(needle); ++p)
        if (*p != ' ' && *p != '\n' && *p != '\t') needle[n++] = *p;
    return strstr(actual, needle) != NULL;
}

static void test_p1_audit_time_and_failure_readback(CmsTestSuite *suite) {
    ConnectedMechanicsAppContext context;
    CMS_TEST_REQUIRE(suite, start_headless(&context));
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_rigid_seed_pulley_counterweight(&context.rigid_world) &&
        connected_mechanics_sim_rigid_world_reset(&context.rigid_world, &context.rigid_world_state,
            &context.rigid_world_diagnostics) &&
        connected_mechanics_sim_rigid_sync_visual_proxy("rigid_pulley_counterweight_v1",
            &context.rigid_world, &context.rigid_world_state, &context.dynamic_assembly,
            &context.dynamic_runtime));
    context.rigid_published = true;
    context.sim_loop.simulation_time_seconds = 0.375;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_update(&context, 1280u, 1000u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(suite, frame_contains_audit_words(&context.render_pipeline, "Time: 0.3750 s"),
        "ordinary rigid Inspector shows authoritative application time rather than zeroed visual-proxy measurements");
    context.rigid_published = false;
    context.project_session.document.active_system = CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH;
    context.project_session.document.scalable_cloth_source_present = true;
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_scalable_cloth_preset_at(0u,
        &context.project_session.document.scalable_cloth_source) &&
        connected_mechanics_sim_scalable_cloth_session_sync(&context));
    context.command_system.run_state = CONNECTED_MECHANICS_RUN_FAULTED;
    context.advance_diagnostics.failed_stage = CONNECTED_MECHANICS_ADVANCE_TRACE;
    context.advance_diagnostics.accepted_tick = 45u;
    context.advance_diagnostics.accepted_time_seconds = 0.375;
    snprintf(context.advance_diagnostics.message, sizeof(context.advance_diagnostics.message), "%s", "trace is finalized");
    snprintf(context.command_system.message, sizeof(context.command_system.message), "%s", "diagnostic overlay mode changed");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_update(&context, 1280u, 1000u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(suite, frame_contains_audit_words(&context.render_pipeline, "Physics accepted:") &&
        frame_contains_audit_words(&context.render_pipeline, "trace is finalized") &&
        !frame_contains_audit_words(&context.render_pipeline, "Rejected attempt:"),
        "post-acceptance trace failure preserves its cause and never labels accepted physics as rejected");
    context.advance_diagnostics.failed_stage = CONNECTED_MECHANICS_ADVANCE_SOLVE;
    snprintf(context.advance_diagnostics.message, sizeof(context.advance_diagnostics.message), "%s", "small-world substep rejected");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_render_update(&context, 1280u, 1000u) &&
        connected_mechanics_sim_render_derive(&context));
    CMS_TEST_CHECK_MSG(suite, frame_contains_audit_words(&context.render_pipeline, "Rejected attempt:") &&
        frame_contains_audit_words(&context.render_pipeline, "small-world substep rejected"),
        "solver rejection remains distinguished from a trace failure after acceptance");
    CMS_TEST_REQUIRE(suite, connected_mechanics_sim_result_is_ok(connected_mechanics_sim_app_shutdown(&context)));
}

static void test_p7_cloth_snapshot_capacity(CmsTestSuite *suite){
 ConnectedMechanicsAppContext context;CMS_TEST_REQUIRE(suite,start_headless(&context));ConnectedMechanicsProjectDocument d=context.project_session.document;CMS_TEST_REQUIRE(suite,cms_experiment_example(3,&d));ConnectedMechanicsSessionRequest q={CMS_SESSION_APPLY_SOURCE,connected_mechanics_sim_session_identity(&context),0,&d};CMS_TEST_REQUIRE(suite,connected_mechanics_sim_session_execute(&context,&q).code==CMS_SESSION_OK);context.experiment_ui.visible=true;
 CMS_TEST_REQUIRE(suite,connected_mechanics_sim_render_update(&context,2560,1656)&&connected_mechanics_sim_render_derive(&context));const ConnectedMechanicsFrameSnapshot *s=&context.render_pipeline.snapshot;CMS_TEST_CHECK(suite,s->experiment_field_count==16&&s->experiment_fields[15].value==.32&&strcmp(s->experiment_capacity,"Local experiment control unavailable")==0);CMS_TEST_CHECK(suite,frame_contains_text(&context.render_pipeline,"Physical cloth")&&frame_contains_text(&context.render_pipeline,"Reset + run 5s")&&!frame_contains_text(&context.render_pipeline,"Preset Library"));
 CMS_TEST_REQUIRE(suite,connected_mechanics_sim_result_is_ok(connected_mechanics_sim_app_shutdown(&context)));
}
int main(void) {
    CmsTestSuite suite;
    cms_test_suite_init(&suite, "render_pipeline_contract");
    test_p7_cloth_snapshot_capacity(&suite);
    test_p1_audit_time_and_failure_readback(&suite);
    test_energy_publication(&suite);
    test_phase_contract(&suite);
    test_fixed_turn_spring_geometry(&suite);
    test_authored_external_load_visual_contract(&suite);
    test_strand_visual_publication(&suite);
    test_cloth_attachment_visual_contract(&suite);
    test_static_collider_visual_contract(&suite);
    test_selected_spring_property_render_contract(&suite);
    test_rejected_dynamic_frame_remains_renderable(&suite);
    test_high_density_dynamic_frame_recovery(&suite);
    test_r3a_measurement_overlay(&suite);
    test_r3a_multispring_measurement_overlay(&suite);
    test_r3a_annotation_layout_priority(&suite);
    test_rigid_shape_faithful_visual_contract(&suite);
    test_scalable_cloth_presentation_contract(&suite);
    test_scalable_cloth_runtime_attachment_and_hud(&suite);
    test_rigid_inspector_absent_k14_source_readback(&suite);
    test_k16_composable_inspector_readback(&suite);
    test_mixed_floor_geometry(&suite);
    return cms_test_suite_finish(&suite);
}
