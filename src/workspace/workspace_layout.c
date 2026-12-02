#include "connected_mechanics_sim/workspace/workspace.h"

#include "kit_workspace_authoring.h"

#include <string.h>

static CorePaneNode leaf(CorePaneId id) {
    CorePaneNode node;
    memset(&node, 0, sizeof(node));
    node.type = CORE_PANE_NODE_LEAF;
    node.id = id;
    return node;
}

static CorePaneNode split(
    CorePaneAxis axis,
    float ratio,
    uint32_t child_a,
    uint32_t child_b,
    float min_a,
    float min_b) {
    CorePaneNode node;
    memset(&node, 0, sizeof(node));
    node.type = CORE_PANE_NODE_SPLIT;
    node.axis = axis;
    node.ratio_01 = ratio;
    node.child_a = child_a;
    node.child_b = child_b;
    node.constraints.min_size_a = min_a;
    node.constraints.min_size_b = min_b;
    return node;
}

bool connected_mechanics_sim_workspace_initialize(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsWorkspaceState *workspace;
    CoreResult result;

    if (context == NULL) {
        return false;
    }
    workspace = &context->workspace;
    memset(workspace, 0, sizeof(*workspace));
    workspace->dynamic_fixture_collapsed_groups = 0x4ffu;
    workspace->dynamic_fixture_advanced_collapsed = true;
    workspace->dynamic_selected_node_index = UINT32_MAX;
    workspace->dynamic_selected_connector_index = UINT32_MAX;
    workspace->dynamic_connection_target_index = UINT32_MAX;
    workspace->dynamic_hover = (ConnectedMechanicsDynamicHit){
        CONNECTED_MECHANICS_DYNAMIC_HIT_NONE,
        UINT32_MAX
    };
    workspace->dynamic_hovered_spring_property = CONNECTED_MECHANICS_SPRING_PROPERTY_NONE;
    workspace->dynamic_dragged_spring_property = CONNECTED_MECHANICS_SPRING_PROPERTY_NONE;
    workspace->hovered_control = CONNECTED_MECHANICS_WORKSPACE_CONTROL_NONE;
    workspace->pressed_control = CONNECTED_MECHANICS_WORKSPACE_CONTROL_NONE;
    workspace->nodes[0] = split(CORE_PANE_AXIS_VERTICAL, 0.05f, 1u, 2u, 52.0f, 268.0f);
    workspace->nodes[1] = leaf(CONNECTED_MECHANICS_PANE_TOP);
    workspace->nodes[2] = split(CORE_PANE_AXIS_VERTICAL, 0.96f, 3u, 8u, 224.0f, 44.0f);
    workspace->nodes[3] = split(CORE_PANE_AXIS_HORIZONTAL, 0.18f, 4u, 5u, 180.0f, 300.0f);
    workspace->nodes[4] = leaf(CONNECTED_MECHANICS_PANE_LEFT);
    workspace->nodes[5] = split(CORE_PANE_AXIS_HORIZONTAL, 0.78f, 6u, 7u, 320.0f, 220.0f);
    workspace->nodes[6] = leaf(CONNECTED_MECHANICS_PANE_CENTER);
    workspace->nodes[7] = leaf(CONNECTED_MECHANICS_PANE_RIGHT);
    workspace->nodes[8] = leaf(CONNECTED_MECHANICS_PANE_BOTTOM);
    kit_pane_style_default(&workspace->pane_style);
    workspace->pane_style.border_thickness = 1.0f;
    workspace->pane_style.header_height = 28.0f;
    workspace->pane_style.corner_radius = 0.0f;
    workspace->pane_style.title_padding = 10.0f;
    /*
     * Keep the shared 8px hit target for usable resizing while the visual
     * adapter renders only a centered 1px hairline at rest.
     */
    workspace->pane_style.splitter_thickness = 8.0f;
    kit_pane_splitter_interaction_init(
        &workspace->splitter,
        workspace->pane_style.splitter_thickness);
    result = kit_render_context_init(
        &workspace->render_context,
        KIT_RENDER_BACKEND_NULL,
        CORE_THEME_PRESET_DARK_DEFAULT,
        CORE_FONT_PRESET_IDE);
    if (result.code != CORE_OK) {
        return false;
    }
    result = kit_ui_context_init(
        &workspace->ui_context,
        &workspace->render_context);
    if (result.code != CORE_OK) {
        kit_render_context_shutdown(&workspace->render_context);
        return false;
    }
    workspace->command_buffer.commands = workspace->commands;
    workspace->command_buffer.capacity =
        CONNECTED_MECHANICS_WORKSPACE_COMMAND_CAPACITY;
    workspace->empty_project = true;
    workspace->initialized = true;
    return connected_mechanics_sim_workspace_layout(context, 1280u, 800u);
}

void connected_mechanics_sim_workspace_shutdown(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL || !context->workspace.initialized) {
        return;
    }
    kit_render_context_shutdown(&context->workspace.render_context);
    memset(&context->workspace, 0, sizeof(context->workspace));
}

bool connected_mechanics_sim_workspace_layout(
    ConnectedMechanicsAppContext *context,
    uint32_t width,
    uint32_t height) {
    ConnectedMechanicsWorkspaceState *workspace;
    CorePaneRect bounds;

    if (context == NULL || !context->workspace.initialized ||
        width == 0u || height == 0u) {
        return false;
    }
    workspace = &context->workspace;
    bounds = kit_workspace_authoring_root_bounds((int)width, (int)height);
    /* Match the toolbar's shared draw/hit geometry before solving all panes.
     * Keep the top strip fixed at 52px, or 84px for the two-row compact form. */
    {
        float toolbar_height = width < 720u ? 84.0f : 52.0f;
        workspace->nodes[0].ratio_01 = toolbar_height / (float)height;
        workspace->nodes[0].constraints.min_size_a = toolbar_height;
        workspace->nodes[0].constraints.min_size_b = (float)height - toolbar_height;
    }
    if (!core_pane_solve(
            workspace->nodes,
            CONNECTED_MECHANICS_WORKSPACE_NODE_COUNT,
            0u,
            bounds,
            workspace->panes,
            CONNECTED_MECHANICS_WORKSPACE_PANE_COUNT,
            &workspace->pane_count)) {
        return false;
    }
    if (!core_pane_collect_splitter_hits(
            workspace->nodes,
            CONNECTED_MECHANICS_WORKSPACE_NODE_COUNT,
            0u,
            bounds,
            workspace->pane_style.splitter_thickness,
            workspace->splitter_hits,
            CONNECTED_MECHANICS_WORKSPACE_SPLITTER_COUNT,
            &workspace->splitter_count)) {
        return false;
    }
    workspace->bounds = bounds;
    workspace->diagnostics.layout_revision += 1u;
    return workspace->pane_count == CONNECTED_MECHANICS_WORKSPACE_PANE_COUNT &&
           workspace->splitter_count == CONNECTED_MECHANICS_WORKSPACE_SPLITTER_COUNT;
}

const CorePaneLeafRect *connected_mechanics_sim_workspace_pane(
    const ConnectedMechanicsAppContext *context,
    ConnectedMechanicsPaneId pane_id) {
    uint32_t index;
    if (context == NULL || !context->workspace.initialized) {
        return NULL;
    }
    for (index = 0u; index < context->workspace.pane_count; ++index) {
        if (context->workspace.panes[index].id == (CorePaneId)pane_id) {
            return &context->workspace.panes[index];
        }
    }
    return NULL;
}
