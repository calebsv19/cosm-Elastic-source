#include "connected_mechanics_sim/ui/workspace_visual.h"

static bool rect_contains(KitRenderRect rect, float x, float y) {
    return x >= rect.x && y >= rect.y &&
           x < rect.x + rect.width && y < rect.y + rect.height;
}

const char *connected_mechanics_sim_ui_control_label(
    ConnectedMechanicsWorkspaceControl control,
    bool paused,
    bool dynamic_edit_mode,
    bool dynamic_draft_dirty) {
    switch (control) {
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE:
            return paused ? "Play" : "Pause";
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP: return "Step";
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_RESET: return "Reset";
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT:
            return dynamic_edit_mode ? (dynamic_draft_dirty ? "Editing*" : "Exit Edit") : "Edit";
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_APPLY: return "Apply";
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_REVERT: return "Revert";
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_SAVE: return "Save";
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_DIAGNOSTICS: return "Diagnostics";
        default: return "";
    }
}

bool connected_mechanics_sim_ui_control_rect(
    const CorePaneLeafRect *top_pane,
    ConnectedMechanicsWorkspaceControl control,
    KitRenderRect *out_rect) {
    static const float widths[CONNECTED_MECHANICS_WORKSPACE_CONTROL_COUNT] = {
        68.0f, 54.0f, 64.0f, 78.0f, 60.0f, 66.0f, 52.0f, 110.0f
    };
    const uint32_t first_edit = CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT;
    const uint32_t diagnostics = CONNECTED_MECHANICS_WORKSPACE_CONTROL_DIAGNOSTICS;
    uint32_t first = 0u;
    float x;
    float y;
    uint32_t index;
    if (top_pane == NULL || out_rect == NULL ||
        control < CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE ||
        control > CONNECTED_MECHANICS_WORKSPACE_CONTROL_DIAGNOSTICS ||
        top_pane->rect.width < 480.0f || top_pane->rect.height < 1.0f) {
        return false;
    }
    y = top_pane->rect.y + (top_pane->rect.height - 28.0f) * 0.5f;
    if (top_pane->rect.width < 720.0f) {
        /* Two natural-size rows preserve readable labels at the supported
         * minimum width. The compact CMS title shares the transport row. */
        y = top_pane->rect.y + 12.0f;
        x = top_pane->rect.x + 94.0f;
        if ((uint32_t)control >= first_edit) {
            first = first_edit;
            x = top_pane->rect.x + 12.0f;
            y += 34.0f;
        }
    } else if (top_pane->rect.width < 900.0f) {
        /* One row with the compact title; never shrink the button text. */
        x = top_pane->rect.x + 94.0f;
    } else if ((uint32_t)control < first_edit) {
        x = top_pane->rect.x + 224.0f;
    } else {
        first = first_edit;
        x = top_pane->rect.x + top_pane->rect.width - 16.0f;
        for (index = first_edit; index <= diagnostics; ++index) {
            x -= widths[index];
            if (index != diagnostics) x -= index + 1u == diagnostics ? 16.0f : 6.0f;
        }
    }
    for (index = first; index < (uint32_t)control; ++index) {
        x += widths[index] +
            (top_pane->rect.width >= 900.0f && index + 1u == diagnostics ? 16.0f : 6.0f);
    }
    *out_rect = (KitRenderRect){x, y, widths[control], 28.0f};
    return true;
}

bool connected_mechanics_sim_ui_hit_test_control(
    const CorePaneLeafRect *top_pane,
    float x,
    float y,
    ConnectedMechanicsWorkspaceControl *out_control) {
    ConnectedMechanicsWorkspaceControl control;
    if (top_pane == NULL || out_control == NULL) {
        return false;
    }
    for (control = CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE;
         control <= CONNECTED_MECHANICS_WORKSPACE_CONTROL_DIAGNOSTICS;
         control = (ConnectedMechanicsWorkspaceControl)((int)control + 1)) {
        KitRenderRect rect;
        if (connected_mechanics_sim_ui_control_rect(
                top_pane,
                control,
                &rect) &&
            rect_contains(rect, x, y)) {
            *out_control = control;
            return true;
        }
    }
    return false;
}

static CoreResult push_theme_rect(
    KitRenderContext *render_context,
    KitRenderFrame *frame,
    KitRenderRect rect,
    float corner_radius,
    CoreThemeColorToken token) {
    KitRenderColor color;
    KitRenderRectCommand command;
    CoreResult result = kit_render_resolve_theme_color(
        render_context,
        token,
        &color);
    if (result.code != CORE_OK) {
        return result;
    }
    command = (KitRenderRectCommand){
        rect,
        corner_radius,
        color,
        kit_render_identity_transform()
    };
    return kit_render_push_rect(frame, &command);
}

CoreResult connected_mechanics_sim_ui_draw_hairline(
    KitRenderContext *render_context,
    KitRenderFrame *frame,
    KitRenderRect rect,
    CoreThemeColorToken token) {
    if (render_context == NULL || frame == NULL ||
        rect.width <= 0.0f || rect.height <= 0.0f) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "invalid UI hairline"};
    }
    return push_theme_rect(render_context, frame, rect, 0.0f, token);
}

CoreResult connected_mechanics_sim_ui_draw_pane(
    KitRenderContext *render_context,
    KitRenderFrame *frame,
    const CorePaneLeafRect *pane,
    const KitPaneStyle *style,
    const char *title,
    bool show_header,
    bool emphasized_surface) {
    KitRenderRect bounds;
    KitRenderRect inner;
    KitRenderRect header;
    KitRenderTextCommand text;
    CoreResult result;
    float border;
    float header_height;

    if (render_context == NULL || frame == NULL || pane == NULL ||
        style == NULL || pane->rect.width <= 0.0f ||
        pane->rect.height <= 0.0f) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "invalid UI pane"};
    }
    bounds = (KitRenderRect){
        pane->rect.x,
        pane->rect.y,
        pane->rect.width,
        pane->rect.height
    };
    border = style->border_thickness < 1.0f
                 ? 1.0f
                 : style->border_thickness;
    result = push_theme_rect(
        render_context,
        frame,
        bounds,
        0.0f,
        CORE_THEME_COLOR_SURFACE_2);
    if (result.code != CORE_OK) {
        return result;
    }
    inner = (KitRenderRect){
        bounds.x + border,
        bounds.y + border,
        bounds.width - (border * 2.0f),
        bounds.height - (border * 2.0f)
    };
    if (inner.width <= 0.0f || inner.height <= 0.0f) {
        return core_result_ok();
    }
    result = push_theme_rect(
        render_context,
        frame,
        inner,
        0.0f,
        emphasized_surface
            ? CORE_THEME_COLOR_SURFACE_1
            : CORE_THEME_COLOR_SURFACE_0);
    if (result.code != CORE_OK || !show_header) {
        return result;
    }
    header_height = style->header_height;
    if (header_height < 22.0f) {
        header_height = 22.0f;
    }
    if (header_height > inner.height) {
        header_height = inner.height;
    }
    header = inner;
    header.height = header_height;
    result = push_theme_rect(
        render_context,
        frame,
        header,
        0.0f,
        CORE_THEME_COLOR_SURFACE_1);
    if (result.code != CORE_OK) {
        return result;
    }
    result = connected_mechanics_sim_ui_draw_hairline(
        render_context,
        frame,
        (KitRenderRect){
            header.x,
            header.y + header.height - 1.0f,
            header.width,
            1.0f
        },
        CORE_THEME_COLOR_SURFACE_2);
    if (result.code != CORE_OK || title == NULL || title[0] == '\0') {
        return result;
    }
    text = (KitRenderTextCommand){
        {
            header.x + style->title_padding,
            header.y + (header.height * 0.5f)
        },
        title,
        CORE_FONT_ROLE_UI_MEDIUM,
        CORE_FONT_TEXT_SIZE_CAPTION,
        CORE_THEME_COLOR_TEXT_PRIMARY,
        kit_render_identity_transform()
    };
    return kit_render_push_text(frame, &text);
}

CoreResult connected_mechanics_sim_ui_draw_splitter(
    KitRenderContext *render_context,
    KitRenderFrame *frame,
    const CorePaneSplitterHit *hit,
    bool hovered,
    bool active) {
    KitRenderRect line;
    float visual_thickness = active ? 3.0f : (hovered ? 2.0f : 1.0f);
    CoreThemeColorToken token =
        active || hovered
            ? CORE_THEME_COLOR_ACCENT_PRIMARY
            : CORE_THEME_COLOR_SURFACE_2;

    if (render_context == NULL || frame == NULL || hit == NULL ||
        !hit->active) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "invalid UI splitter"};
    }
    line = (KitRenderRect){
        hit->splitter_bounds.x,
        hit->splitter_bounds.y,
        hit->splitter_bounds.width,
        hit->splitter_bounds.height
    };
    if (hit->axis == CORE_PANE_AXIS_HORIZONTAL) {
        line.x += (line.width - visual_thickness) * 0.5f;
        line.width = visual_thickness;
    } else {
        line.y += (line.height - visual_thickness) * 0.5f;
        line.height = visual_thickness;
    }
    return connected_mechanics_sim_ui_draw_hairline(
        render_context,
        frame,
        line,
        token);
}
