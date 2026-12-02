#ifndef CONNECTED_MECHANICS_SIM_UI_WORKSPACE_VISUAL_H
#define CONNECTED_MECHANICS_SIM_UI_WORKSPACE_VISUAL_H

#include <stdbool.h>

#include "kit_pane.h"
#include "connected_mechanics_sim/workspace/workspace_types.h"

bool connected_mechanics_sim_ui_control_rect(
    const CorePaneLeafRect *top_pane,
    ConnectedMechanicsWorkspaceControl control,
    KitRenderRect *out_rect);

bool connected_mechanics_sim_ui_hit_test_control(
    const CorePaneLeafRect *top_pane,
    float x,
    float y,
    ConnectedMechanicsWorkspaceControl *out_control);

const char *connected_mechanics_sim_ui_control_label(
    ConnectedMechanicsWorkspaceControl control,
    bool paused,
    bool dynamic_edit_mode,
    bool dynamic_draft_dirty);

CoreResult connected_mechanics_sim_ui_draw_pane(
    KitRenderContext *render_context,
    KitRenderFrame *frame,
    const CorePaneLeafRect *pane,
    const KitPaneStyle *style,
    const char *title,
    bool show_header,
    bool emphasized_surface);

CoreResult connected_mechanics_sim_ui_draw_splitter(
    KitRenderContext *render_context,
    KitRenderFrame *frame,
    const CorePaneSplitterHit *hit,
    bool hovered,
    bool active);

CoreResult connected_mechanics_sim_ui_draw_hairline(
    KitRenderContext *render_context,
    KitRenderFrame *frame,
    KitRenderRect rect,
    CoreThemeColorToken token);

#endif
