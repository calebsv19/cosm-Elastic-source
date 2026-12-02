#include "connected_mechanics_sim/live3d/live3d.h"
#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/ui/workspace_visual.h"
#include "connected_mechanics_sim/workspace/workspace_preset_rows.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_cloth.h"
#include "connected_mechanics_sim/world2d/world2d_presets.h"
#include <stdio.h>
#include <string.h>
static char *store_text(ConnectedMechanicsRenderPipelineState *p, const char *text) {
    return connected_mechanics_sim_render_store_frame_text(p, text);
}

CoreResult cms_render_toolbar(ConnectedMechanicsRenderPipelineState *pipeline,
    KitRenderFrame *frame, const CorePaneLeafRect *pane) {
    const ConnectedMechanicsFrameSnapshot *snapshot = &pipeline->snapshot;
    char *text;

        uint32_t index;
        text = connected_mechanics_sim_render_store_frame_text(
            pipeline, "Elastic");
        if (text == NULL) {
            return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "frame text capacity"};
        }
        {
            KitRenderTextCommand brand = {
                {pane->rect.x + 14.0f, pane->rect.y +
                    (pane->rect.width < 720.0f ? 26.0f : pane->rect.height * 0.5f)},
                text,
                CORE_FONT_ROLE_UI_MEDIUM,
                CORE_FONT_TEXT_SIZE_PARAGRAPH,
                CORE_THEME_COLOR_TEXT_PRIMARY,
                kit_render_identity_transform()
            };
            CoreResult result = kit_render_push_text(frame, &brand);
            if (result.code != CORE_OK) {
                return result;
            }
        }
        for (index = 0u; index < CONNECTED_MECHANICS_WORKSPACE_CONTROL_COUNT; ++index) {
            KitRenderRect button;
            const char *label = connected_mechanics_sim_ui_control_label(
                (ConnectedMechanicsWorkspaceControl)index,
                snapshot->paused,
                snapshot->dynamic_edit_mode,
                snapshot->dynamic_draft_dirty);
            if (!connected_mechanics_sim_ui_control_rect(
                    pane,
                    (ConnectedMechanicsWorkspaceControl)index,
                    &button)) {
                return (CoreResult){
                    CORE_ERR_INVALID_ARG,
                    "invalid workspace control geometry"
                };
            }
            text = store_text(pipeline, label);
            if (text == NULL) {
                return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "frame text capacity"};
            }
            {
                KitUiButtonSpec spec;
                kit_ui_button_spec_init(&spec, text);
                spec.state = cms_ui_control_state(&snapshot->ordinary, cms_ui_toolbar_key(index),
                    snapshot->control_enabled[index], index == CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT && snapshot->dynamic_edit_mode);
                if (index == CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE && snapshot->paused)
                    spec.variant = KIT_UI_BUTTON_VARIANT_PRIMARY;
                if (index == CONNECTED_MECHANICS_WORKSPACE_CONTROL_APPLY)
                    spec.variant = KIT_UI_BUTTON_VARIANT_POSITIVE;
                KitUiButtonAppearance appearance;
                KitUiButtonLayout layout;
                (void)kit_ui_button_appearance_preset(KIT_UI_BUTTON_APPEARANCE_COMPACT_ROUNDED, &appearance);
                kit_ui_button_layout_from_appearance(&appearance, &layout);
                layout.text_offset_y = button.height * .5f;
                CoreResult result = kit_ui_draw_button_spec_appearance(&pipeline->derive_ui, frame, button, &spec, &layout, &appearance);
                if (result.code != CORE_OK) {
                    return result;
                }
            }
        }
        return core_result_ok();

}

CoreResult cms_render_preset_browser(ConnectedMechanicsRenderPipelineState *pipeline,
    KitRenderFrame *frame, const CorePaneLeafRect *pane, KitRenderRect content) {
    const ConnectedMechanicsFrameSnapshot *snapshot = &pipeline->snapshot;
    char dynamic[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    char *text;
    KitUiContext measured = pipeline->derive_ui;
    if (pipeline->vulkan_attached) measured.render_ctx = &pipeline->vulkan_context;

            KitRenderRect viewport;
            KitRenderRect title_bounds;
            size_t index;
            size_t preset_count = connected_mechanics_sim_mechanics_preset_count();
            size_t scalable_count = connected_mechanics_sim_scalable_cloth_preset_count();
            size_t row_count = connected_mechanics_sim_preset_row_count(
                snapshot->dynamic_fixture_original_collapsed, snapshot->dynamic_fixture_advanced_collapsed, snapshot->dynamic_fixture_collapsed_groups);
            float content_height = (float)row_count *
                CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX;
            (void)snprintf(dynamic, sizeof(dynamic), "Preset Library%s",
                snapshot->dynamic_edit_mode ? " - Draft" : "");
            text = store_text(pipeline, dynamic);
            title_bounds = content;
            if (text == NULL || kit_ui_draw_label_custom(&pipeline->derive_ui, frame, title_bounds,
                    text, CORE_THEME_COLOR_TEXT_PRIMARY, CORE_FONT_ROLE_UI_REGULAR,
                    CORE_FONT_TEXT_SIZE_PARAGRAPH).code != CORE_OK) {
                return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "preset catalogue header draw failed"};
            }
            CoreResult review_result=cms_review_open_button(pipeline,frame,(KitRenderRect){pane->rect.x+12,
                pane->rect.y+snapshot->pane_style.header_height+34,pane->rect.width-24,26});
            if(review_result.code!=CORE_OK)return review_result;
            viewport = cms_ui_browser_viewport(pane, snapshot->pane_style.header_height);
            if (kit_render_push_set_clip(frame, viewport).code != CORE_OK) {
                return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "preset list clip failed"};
            }
            content.x = viewport.x;
            content.y = viewport.y - snapshot->dynamic_fixture_scroll_y;
            for (index = 0u; index < row_count; ++index) {
                ConnectedMechanicsFixtureListRowKind kind;
                size_t preset_index;
                bool selected = false;
                bool header;
                char label[256];
                KitRenderRect row_bounds = content;
                KitUiTextFitResult fit;
                static const CoreFontTextSizeTier tiers[] = {
                    CORE_FONT_TEXT_SIZE_BASIC, CORE_FONT_TEXT_SIZE_CAPTION
                };
                if (!connected_mechanics_sim_preset_row_at(
                        snapshot->dynamic_fixture_original_collapsed,
                        snapshot->dynamic_fixture_advanced_collapsed, snapshot->dynamic_fixture_collapsed_groups,
                        index, &kind, &preset_index)) {
                    return (CoreResult){CORE_ERR_INVALID_ARG, "preset row mapping failed"};
                }
                header = kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_HEADER ||
                    kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_HEADER ||
                    kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_GROUP_HEADER || kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_HEADER || kind == CMS_PRESET_LIVE3D_HEADER || kind == CMS_PRESET_MATERIAL_HEADER;
                if(kind==CMS_PRESET_MATERIAL_HEADER){snprintf(label,sizeof(label),"[%c] Material lab (%u)",(snapshot->dynamic_fixture_collapsed_groups & CMS_PRESET_MATERIAL_GROUP_BIT)?'+':'-',CMS_LIVE3D_MATERIAL_PRESETS);
                }else if(kind==CMS_PRESET_LIVE3D_HEADER){
                    snprintf(label,sizeof(label),"[%c] Live 3D (%u)",(snapshot->dynamic_fixture_collapsed_groups & CMS_PRESET_LIVE3D_GROUP_BIT)?'+':'-',CMS_LIVE3D_BASE_PRESETS);
                }else if(kind==CMS_PRESET_LIVE3D){
                    snprintf(label,sizeof(label),"%s",cms_live3d_label(preset_index));selected=snapshot->live3d.active&&snapshot->live3d.preset==preset_index;
                }else if(kind==CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_HEADER){
                    snprintf(label,sizeof(label),"[%c] World examples (%zu)", (snapshot->dynamic_fixture_collapsed_groups & CMS_PRESET_WORLD_GROUP_BIT) ? '+' : '-', cms_world2d_preset_count());
                }else if(kind==CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_PRESET){
                    const CmsWorld2DPreset *preset=cms_world2d_preset_at(preset_index);
                    if(!preset)return (CoreResult){CORE_ERR_INVALID_ARG,"world preset index"};
                    snprintf(label,sizeof(label),"%s",preset->label);
                    selected=snapshot->world2d.active&&strcmp(snapshot->world2d.preset_id,preset->id)==0;
                }else if (kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_GROUP_HEADER) {
                    (void)snprintf(label, sizeof(label), "  [%c] %s (%zu)", (snapshot->dynamic_fixture_collapsed_groups & (1u << preset_index)) ? '+' : '-', connected_mechanics_sim_preset_group_label(preset_index), connected_mechanics_sim_preset_group_count(preset_index));
                } else if (kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_HEADER) {
                    (void)snprintf(label, sizeof(label), "[%c] 2D examples (%zu)",
                        snapshot->dynamic_fixture_original_collapsed ? '+' : '-', preset_count);
                } else if (kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_HEADER) {
                    (void)snprintf(label, sizeof(label), "[%c] Cloth sizes (%zu)",
                        snapshot->dynamic_fixture_advanced_collapsed ? '+' : '-', scalable_count);
                } else if (kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_PRESET) {
                    const ConnectedMechanicsMechanicsPreset *preset =
                        connected_mechanics_sim_mechanics_preset_at(preset_index);
                    if (preset == NULL) return (CoreResult){CORE_ERR_INVALID_ARG, "preset catalogue index"};
                    (void)snprintf(label, sizeof(label), "%s", preset->label);
                    selected = !snapshot->world2d.active && !snapshot->scalable_cloth_active &&
                        strcmp(snapshot->dynamic_assembly.fixture_id, preset->id) == 0;
                } else {
                    ConnectedMechanicsScalableClothSource source;
                    if (!connected_mechanics_sim_scalable_cloth_preset_at(preset_index, &source))
                        return (CoreResult){CORE_ERR_INVALID_ARG, "advanced catalogue index"};
                    (void)snprintf(label, sizeof(label), "%s", source.label);
                    selected = snapshot->scalable_cloth_active &&
                        snapshot->scalable_cloth_view.source_digest ==
                        connected_mechanics_sim_scalable_cloth_source_digest(&source);
                }
                KitUiButtonSpec row_spec;
                kit_ui_button_spec_init(&row_spec, "");
                row_spec.state = cms_ui_control_state(&snapshot->ordinary,
                    cms_ui_preset_key((uint32_t)kind, preset_index), header || snapshot->ordinary.presets_enabled, selected);
                if (row_spec.state.hovered || row_spec.state.pressed || row_spec.state.focused || selected) {
                    KitUiButtonStyle style;
                    KitRenderRect background = {viewport.x, content.y + 1.0f, viewport.width - 10.0f, content.height - 2.0f};
                    if (!kit_ui_button_style_resolve_preset(&pipeline->derive_context.theme, &row_spec, &style))
                        return (CoreResult){CORE_ERR_INVALID_ARG, "preset row style"};
                    KitRenderRectCommand fill = {background, 3.0f,
                        {style.outline.r, style.outline.g, style.outline.b, style.outline.a}, kit_render_identity_transform()};
                    if (kit_render_push_rect(frame, &fill).code != CORE_OK) return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"preset outline"};
                    fill.rect = kit_ui_rect_inset(background, row_spec.state.focused ? 1.0f : 0.0f);
                    fill.color = (KitRenderColor){style.fill.r, style.fill.g, style.fill.b, style.fill.a};
                    if (kit_render_push_rect(frame, &fill).code != CORE_OK) return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"preset fill"};
                }
                row_bounds.x += header ? 0.0f : 12.0f;
                row_bounds.x += selected ? 6.0f : 0.0f;
                row_bounds.width -= header ? 10.0f : (selected ? 28.0f : 22.0f);
                if (row_bounds.width < 9.0f) row_bounds.width = 9.0f;
                if (kit_ui_fit_text_to_rect(&measured, label,
                        header ? CORE_FONT_ROLE_UI_MEDIUM : CORE_FONT_ROLE_UI_REGULAR,
                        tiers, (uint32_t)(sizeof(tiers) / sizeof(tiers[0])),
                        row_bounds.width - 8.0f, row_bounds.height, dynamic,
                        sizeof(dynamic), &fit).code != CORE_OK)
                    return (CoreResult){CORE_ERR_INVALID_ARG, "preset label fit failed"};
                text = store_text(pipeline, dynamic);
                if (text == NULL || kit_ui_draw_label_custom(&pipeline->derive_ui, frame, row_bounds,
                        text, row_spec.state.disabled ? CORE_THEME_COLOR_TEXT_MUTED : header ? CORE_THEME_COLOR_ACCENT_PRIMARY :
                            selected ? CORE_THEME_COLOR_TEXT_PRIMARY : CORE_THEME_COLOR_TEXT_MUTED,
                        header ? CORE_FONT_ROLE_UI_MEDIUM : CORE_FONT_ROLE_UI_REGULAR,
                        fit.text_tier).code != CORE_OK)
                    return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "preset row draw failed"};
                if (selected && connected_mechanics_sim_ui_draw_hairline(
                        &pipeline->derive_context, frame,
                        (KitRenderRect){content.x, content.y + 4.0f, 2.0f, content.height - 8.0f},
                        CORE_THEME_COLOR_ACCENT_PRIMARY).code != CORE_OK)
                    return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "preset selection marker draw failed"};
                content.y += CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX;
            }
            if (kit_render_push_clear_clip(frame).code != CORE_OK ||
                kit_ui_draw_scrollbar(&pipeline->derive_ui, frame, viewport,
                    snapshot->dynamic_fixture_scroll_y, content_height).code != CORE_OK) {
                return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "preset list scrollbar draw failed"};
            }
            if (kit_render_push_set_clip(frame, (KitRenderRect){pane->rect.x + 1.0f,
                    pane->rect.y + snapshot->pane_style.header_height, pane->rect.width - 2.0f,
                    pane->rect.height - snapshot->pane_style.header_height - 1.0f}).code != CORE_OK)
                return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"preset footer clip"};
            content.x = viewport.x;
            content.y = viewport.y + viewport.height + 6.0f;
            if(snapshot->live3d.active){
                snprintf(dynamic,sizeof(dynamic),"25 cloth nodes · %s",snapshot->live3d.params.cloth_only?"live material":"live sphere");
            }else if(snapshot->world2d.active){
                snprintf(dynamic,sizeof(dynamic),"%zu objects · %zu points · SI metres",snapshot->world2d.object_count,snapshot->world2d.point_count);
            } else if (snapshot->scalable_cloth_active) {
                (void)snprintf(dynamic, sizeof(dynamic), "%zu points · %zu links · %s",
                    snapshot->scalable_cloth_view.source_point_count,
                    snapshot->scalable_cloth_view.source_link_count,
                    connected_mechanics_sim_scalable_cloth_quality_name(snapshot->scalable_cloth_view.source_quality));
            } else if (snapshot->coupled) {
                (void)snprintf(dynamic,sizeof(dynamic),"%zu particles · %zu rigid bodies · coupled",snapshot->dynamic_assembly.node_count,snapshot->rigid_world.body_count);
            } else if (snapshot->rigid_published) {
                (void)snprintf(dynamic, sizeof(dynamic), "%zu bodies · %zu joints",
                    snapshot->rigid_world.body_count, snapshot->rigid_world.joint_count);
            } else {
                (void)snprintf(dynamic, sizeof(dynamic), "%zu nodes · %zu %s",
                    snapshot->dynamic_assembly.node_count,
                    snapshot->dynamic_assembly.constraint_count > 0u
                        ? snapshot->dynamic_assembly.constraint_count
                        : snapshot->dynamic_assembly.connector_count,
                    snapshot->dynamic_assembly.constraint_count > 0u ? "constraints" : "springs");
            }
            text = store_text(pipeline, dynamic);
            if (text == NULL) return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "dynamic fixture summary draw failed"};
            return kit_ui_draw_label(&pipeline->derive_ui, frame, content, text,
                CORE_THEME_COLOR_TEXT_MUTED);

}
