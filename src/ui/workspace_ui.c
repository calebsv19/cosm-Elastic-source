#include "connected_mechanics_sim/workspace/workspace.h"
#include "connected_mechanics_sim/ui/workspace_visual.h"

#include <stdio.h>
#include <string.h>

static const char *pane_title(CorePaneId id) {
    switch ((ConnectedMechanicsPaneId)id) {
        case CONNECTED_MECHANICS_PANE_TOP: return "Elastic";
        case CONNECTED_MECHANICS_PANE_LEFT: return "Assembly";
        case CONNECTED_MECHANICS_PANE_CENTER: return "Mechanics View";
        case CONNECTED_MECHANICS_PANE_RIGHT: return "Inspector";
        case CONNECTED_MECHANICS_PANE_BOTTOM: return "Status";
        default: return "Pane";
    }
}

static char *frame_text(
    ConnectedMechanicsWorkspaceState *workspace,
    const char *text) {
    char *slot;
    if (workspace->frame_text_count >= CONNECTED_MECHANICS_WORKSPACE_TEXT_CAPACITY) {
        return NULL;
    }
    slot = workspace->frame_text[workspace->frame_text_count++];
    (void)snprintf(slot, CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH, "%s", text);
    return slot;
}

static CoreResult draw_pane_content(
    ConnectedMechanicsAppContext *context,
    KitRenderFrame *frame,
    const CorePaneLeafRect *pane) {
    ConnectedMechanicsWorkspaceState *workspace = &context->workspace;
    KitRenderRect content = {
        pane->rect.x + 10.0f,
        pane->rect.y + workspace->pane_style.header_height + 8.0f,
        pane->rect.width - 20.0f,
        32.0f
    };
    CoreResult result;
    char *text;

    if (pane->id == CONNECTED_MECHANICS_PANE_TOP) {
        uint32_t index;
        for (index = 0u; index < CONNECTED_MECHANICS_WORKSPACE_CONTROL_COUNT; ++index) {
            KitRenderRect button;
            ConnectedMechanicsWorkspaceControl control =
                (ConnectedMechanicsWorkspaceControl)index;
            if (!connected_mechanics_sim_ui_control_rect(pane, control, &button)) {
                return (CoreResult){CORE_ERR_INVALID_ARG, "invalid workspace control geometry"};
            }
            text = frame_text(workspace, connected_mechanics_sim_ui_control_label(
                control, context->sim_loop.paused, context->dynamic_edit_mode,
                context->dynamic_draft_dirty));
            if (text == NULL) {
                return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "frame text capacity"};
            }
            result = kit_ui_draw_button(
                &workspace->ui_context,
                frame,
                button,
                text,
                connected_mechanics_sim_workspace_control_enabled(context, control)
                    ? KIT_UI_STATE_NORMAL : KIT_UI_STATE_DISABLED);
            if (result.code != CORE_OK) {
                return result;
            }
        }
        return core_result_ok();
    }

    if (pane->id == CONNECTED_MECHANICS_PANE_CENTER && workspace->empty_project) {
        text = frame_text(workspace, "No project open - create or open a mechanics project");
    } else if (pane->id == CONNECTED_MECHANICS_PANE_LEFT) {
        text = frame_text(workspace, "Bodies, members, connectors, and supports");
    } else if (pane->id == CONNECTED_MECHANICS_PANE_RIGHT) {
        text = frame_text(workspace, "Select an item to inspect its properties");
    } else {
        char diagnostics[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
        (void)snprintf(
            diagnostics,
            sizeof(diagnostics),
            "Paused: %s | Tick: %llu | Layout: %llu",
            context->sim_loop.paused ? "yes" : "no",
            (unsigned long long)context->sim_loop.tick_index,
            (unsigned long long)workspace->diagnostics.layout_revision);
        text = frame_text(workspace, diagnostics);
    }
    if (text == NULL) {
        return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "frame text capacity"};
    }
    return kit_ui_draw_label(
        &workspace->ui_context,
        frame,
        content,
        text,
        CORE_THEME_COLOR_TEXT_MUTED);
}

bool connected_mechanics_sim_workspace_render_null(
    ConnectedMechanicsAppContext *context,
    uint32_t width,
    uint32_t height) {
    ConnectedMechanicsWorkspaceState *workspace;
    KitRenderFrame frame;
    CoreResult result;
    uint32_t index;

    if (context == NULL || !context->workspace.initialized ||
        !connected_mechanics_sim_workspace_layout(context, width, height)) {
        return false;
    }
    workspace = &context->workspace;
    workspace->command_buffer.count = 0u;
    workspace->frame_text_count = 0u;
    result = kit_render_begin_frame(
        &workspace->render_context,
        width,
        height,
        &workspace->command_buffer,
        &frame);
    if (result.code != CORE_OK) {
        return false;
    }
    for (index = 0u; index < workspace->pane_count; ++index) {
        const CorePaneLeafRect *pane = &workspace->panes[index];
        result = connected_mechanics_sim_ui_draw_pane(
            &workspace->render_context,
            &frame,
            pane,
            &workspace->pane_style,
            pane_title(pane->id),
            pane->id != CONNECTED_MECHANICS_PANE_TOP &&
                pane->id != CONNECTED_MECHANICS_PANE_BOTTOM,
            pane->id == CONNECTED_MECHANICS_PANE_CENTER);
        if (result.code == CORE_OK) {
            result = draw_pane_content(context, &frame, pane);
        }
        if (result.code != CORE_OK) {
            (void)kit_render_end_frame(&workspace->render_context, &frame);
            return false;
        }
    }
    for (index = 0u; index < workspace->splitter_count; ++index) {
        const CorePaneSplitterHit *hit = &workspace->splitter_hits[index];
        result = connected_mechanics_sim_ui_draw_splitter(
            &workspace->render_context,
            &frame,
            hit,
            workspace->splitter.hover_active &&
                workspace->splitter.hover_hit.node_index == hit->node_index,
            workspace->splitter.drag_active &&
                workspace->splitter.drag_hit.node_index == hit->node_index);
        if (result.code != CORE_OK) {
            (void)kit_render_end_frame(&workspace->render_context, &frame);
            return false;
        }
    }
    result = kit_render_end_frame(&workspace->render_context, &frame);
    if (result.code != CORE_OK) {
        return false;
    }
    workspace->diagnostics.rendered_frames += 1u;
    workspace->diagnostics.last_command_count = workspace->command_buffer.count;
    workspace->diagnostics.last_text_count = workspace->frame_text_count;
    return true;
}
