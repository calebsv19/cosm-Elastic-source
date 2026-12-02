#include "connected_mechanics_sim/render/render_pipeline.h"
#include <math.h>
#include <stdio.h>
static char *store_text(ConnectedMechanicsRenderPipelineState *p, const char *s) {
    return connected_mechanics_sim_render_store_frame_text(p, s);
}
static char *fit_text(ConnectedMechanicsRenderPipelineState *p, const char *s, float width,
    CoreFontRoleId role, CoreFontTextSizeTier tier) {
    char fitted[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH]; KitUiTextFitResult fit;
    KitUiContext measured = p->derive_ui;
    if (p->vulkan_attached) measured.render_ctx = &p->vulkan_context;
    if (kit_ui_fit_text_to_rect(&measured, s, role, &tier, 1u, width, 24.0f,
            fitted, sizeof(fitted), &fit).code != CORE_OK) return NULL;
    return store_text(p, fitted);
}
CoreResult cms_render_status(ConnectedMechanicsRenderPipelineState *p,
    KitRenderFrame *frame, const CorePaneLeafRect *pane) {
    const ConnectedMechanicsFrameSnapshot *s = &p->snapshot;
    const char *state = s->run_state == CONNECTED_MECHANICS_RUN_FAULTED ? "Fault" :
        s->dynamic_edit_mode || s->rigid_edit_mode ? "Draft" : s->paused ? "Paused" : "Running";
    KitRenderRect row = {pane->rect.x + 12.0f, pane->rect.y + (pane->rect.height - 24.0f) * .5f, 72.0f, 24.0f};
    char timing[128];
    (void)snprintf(timing, sizeof(timing), "t %.3f s · tick %llu", s->simulation_time_seconds, (unsigned long long)s->tick_index);
    float timing_width = pane->rect.width >= 900.0f ? 210.0f : 0.0f;
    float message_width = pane->rect.width - 112.0f - timing_width;
    CoreResult result = kit_ui_draw_label(&p->derive_ui, frame, row, store_text(p, state), CORE_THEME_COLOR_ACCENT_PRIMARY);
    if (result.code != CORE_OK) return result;
    row.x += 84.0f; row.width = message_width;
    char *message = fit_text(p, s->command_message[0] ? s->command_message : "Ready", message_width, CORE_FONT_ROLE_UI_REGULAR, CORE_FONT_TEXT_SIZE_BASIC);
    if (!message) return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"status text fit"};
    result = kit_ui_draw_label(&p->derive_ui, frame, row, message, CORE_THEME_COLOR_TEXT_MUTED);
    if (result.code != CORE_OK || timing_width == 0.0f) return result;
    row.x = pane->rect.x + pane->rect.width - timing_width - 12.0f; row.width = timing_width;
    return kit_ui_draw_label(&p->derive_ui, frame, row, store_text(p, timing), CORE_THEME_COLOR_TEXT_MUTED);
}

CoreResult cms_render_scalable_hud(
    ConnectedMechanicsRenderPipelineState *pipeline,
    KitRenderFrame *frame,
    const CorePaneLeafRect *pane) {
    const ConnectedMechanicsFrameSnapshot *snapshot = &pipeline->snapshot;
    const ConnectedMechanicsScalableClothRenderView *view = &snapshot->scalable_cloth_view;
    KitRenderRect rect;
    KitRenderRectCommand background;
    KitRenderTextCommand title;
    KitRenderTextCommand summary;
    char *title_text;
    char *summary_text;
    char summary_value[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    CoreResult result;
    if (!snapshot->scalable_cloth_active) return core_result_ok();
    title_text = store_text(pipeline, view->hud.title);
    (void)snprintf(summary_value, sizeof(summary_value),
        "t %.3fs | lag %.3fs (%llut) | retained",
        snapshot->session.accepted_time_seconds,
        snapshot->time_diagnostics.backlog_seconds,
        (unsigned long long)snapshot->time_diagnostics.backlog_whole_ticks);
    summary_text = store_text(pipeline, summary_value);
    if (title_text == NULL || summary_text == NULL) {
        return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "scalable cloth HUD text capacity"};
    }
    float width = fminf(280.0f, pane->rect.width - 24.0f);
    if (width < 32.0f) return core_result_ok();
    rect = (KitRenderRect){pane->rect.x + pane->rect.width - width - 12.0f,
        pane->rect.y + snapshot->pane_style.header_height + 14.0f, width, 54.0f};
    if (width < 240.0f) (void)snprintf(summary_value, sizeof(summary_value),
        "t %.3fs · lag %.3fs", snapshot->session.accepted_time_seconds,
        snapshot->time_diagnostics.backlog_seconds);
    title_text = fit_text(pipeline, view->hud.title, width - 20.0f, CORE_FONT_ROLE_UI_MEDIUM, CORE_FONT_TEXT_SIZE_CAPTION);
    summary_text = fit_text(pipeline, summary_value, width - 20.0f, CORE_FONT_ROLE_UI_REGULAR, CORE_FONT_TEXT_SIZE_CAPTION);
    if (!title_text || !summary_text) return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"HUD fit"};
    background = (KitRenderRectCommand){rect, 4.0f, {20u, 27u, 38u, 232u},
        kit_render_identity_transform()};
    result = kit_render_push_rect(frame, &background);
    if (result.code != CORE_OK) return result;
    title = (KitRenderTextCommand){{rect.x + 10.0f, rect.y + 16.0f}, title_text,
        CORE_FONT_ROLE_UI_MEDIUM, CORE_FONT_TEXT_SIZE_CAPTION,
        CORE_THEME_COLOR_TEXT_PRIMARY, kit_render_identity_transform()};
    result = kit_render_push_text(frame, &title);
    if (result.code != CORE_OK) return result;
    summary = (KitRenderTextCommand){{rect.x + 10.0f, rect.y + 36.0f}, summary_text,
        CORE_FONT_ROLE_UI_REGULAR, CORE_FONT_TEXT_SIZE_CAPTION,
        CORE_THEME_COLOR_TEXT_MUTED, kit_render_identity_transform()};
    return kit_render_push_text(frame, &summary);
}
