#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/viewport/viewport.h"

static CoreResult draw_handle(
    KitRenderFrame *frame,
    float x,
    float y,
    KitRenderColor color,
    bool hovered,
    bool active) {
    CoreResult result;
    KitRenderRectCommand rect = {{x - 7.0f, y - 7.0f, 14.0f, 14.0f},
        2.0f, color, kit_render_identity_transform()};
    if (hovered || active) {
        KitRenderRectCommand outline = {{x - 10.0f, y - 10.0f, 20.0f, 20.0f},
            3.0f, (KitRenderColor){255u, 255u, 255u, 230u},
            kit_render_identity_transform()};
        result = kit_render_push_rect(frame, &outline);
        if (result.code != CORE_OK) return result;
    }
    return kit_render_push_rect(frame, &rect);
}

static CoreResult draw_line(
    KitRenderFrame *frame,
    float ax,
    float ay,
    float bx,
    float by,
    float thickness,
    KitRenderColor color) {
    KitRenderLineCommand line = {{ax, ay}, {bx, by}, thickness, color,
        kit_render_identity_transform()};
    return kit_render_push_line(frame, &line);
}

static CoreResult draw_screen_border(
    KitRenderFrame *frame,
    float x,
    float y,
    float width,
    float height,
    KitRenderColor color) {
    CoreResult result;
    KitRenderRectCommand rect = {{x, y, width, 1.0f}, 0.0f, color,
        kit_render_identity_transform()};
    result = kit_render_push_rect(frame, &rect);
    if (result.code != CORE_OK) return result;
    rect.rect.y = y + height - 1.0f;
    result = kit_render_push_rect(frame, &rect);
    if (result.code != CORE_OK) return result;
    rect.rect = (KitRenderRect){x, y, 1.0f, height};
    result = kit_render_push_rect(frame, &rect);
    if (result.code != CORE_OK) return result;
    rect.rect.x = x + width - 1.0f;
    return kit_render_push_rect(frame, &rect);
}

static CoreResult draw_selected_node_handles(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane) {
    uint32_t index = snapshot->dynamic_selected_node_index;
    double x, y, depth;
    float force_x;
    float force_y;
    float connect_x;
    bool connection_enabled;
    if (!snapshot->dynamic_edit_mode ||
        index >= snapshot->dynamic_assembly.node_count ||
        snapshot->dynamic_assembly.nodes[index].fixed ||
        !connected_mechanics_sim_viewport_project(
            &snapshot->viewport.camera,
            (CoreViewport3DVec3d){
                snapshot->dynamic_runtime.nodes[index].position_x_m,
                snapshot->dynamic_runtime.nodes[index].position_y_m, 0.0},
            pane->rect.x + pane->rect.width * 0.5,
            pane->rect.y + pane->rect.height * 0.52, &x, &y, &depth)) {
        return core_result_ok();
    }
    (void)depth;
    force_x = snapshot->dynamic_drag_active &&
            snapshot->dynamic_drag_mode == CONNECTED_MECHANICS_DYNAMIC_DRAG_LOAD
        ? snapshot->dynamic_drag_last_x : snapshot->dynamic_force_handle_visible
        ? snapshot->dynamic_force_handle_x : (float)x;
    force_y = snapshot->dynamic_drag_active &&
            snapshot->dynamic_drag_mode == CONNECTED_MECHANICS_DYNAMIC_DRAG_LOAD
        ? snapshot->dynamic_drag_last_y : snapshot->dynamic_force_handle_visible
        ? snapshot->dynamic_force_handle_y : (float)y - 38.0f;
    connect_x = (float)x + 38.0f;
    connection_enabled = snapshot->dynamic_connection_available;
    if (draw_line(frame, (float)x, (float)y, force_x, force_y, 2.0f,
                  (KitRenderColor){236u, 104u, 99u, 255u}).code != CORE_OK ||
        draw_handle(frame, force_x, force_y,
                    (KitRenderColor){236u, 104u, 99u, 255u},
                    snapshot->dynamic_hover.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_LOAD_HANDLE &&
                        snapshot->dynamic_hover.index == index,
                    snapshot->dynamic_drag_active &&
                        snapshot->dynamic_drag_mode == CONNECTED_MECHANICS_DYNAMIC_DRAG_LOAD).code != CORE_OK ||
        draw_handle(frame, connect_x, (float)y,
                    connection_enabled ? (KitRenderColor){74u, 222u, 128u, 255u}
                        : (KitRenderColor){110u, 125u, 123u, 255u},
                    snapshot->dynamic_hover.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTION_HANDLE &&
                        snapshot->dynamic_hover.index == index,
                    snapshot->dynamic_drag_active &&
                        snapshot->dynamic_drag_mode == CONNECTED_MECHANICS_DYNAMIC_DRAG_CONNECT).code != CORE_OK) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "dynamic handle draw failed"};
    }
    return core_result_ok();
}

static CoreResult draw_connection_preview(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane) {
    uint32_t source = snapshot->dynamic_selected_node_index;
    double x;
    double y;
    double depth;
    CoreResult result;
    if (!snapshot->dynamic_drag_active ||
        snapshot->dynamic_drag_mode != CONNECTED_MECHANICS_DYNAMIC_DRAG_CONNECT ||
        source >= snapshot->dynamic_assembly.node_count ||
        !connected_mechanics_sim_viewport_project(
            &snapshot->viewport.camera,
            (CoreViewport3DVec3d){
                snapshot->dynamic_runtime.nodes[source].position_x_m,
                snapshot->dynamic_runtime.nodes[source].position_y_m, 0.0},
            pane->rect.x + pane->rect.width * 0.5,
            pane->rect.y + pane->rect.height * 0.52, &x, &y, &depth)) {
        return core_result_ok();
    }
    (void)depth;
    result = draw_line(frame, (float)x, (float)y,
        snapshot->dynamic_drag_last_x, snapshot->dynamic_drag_last_y, 2.0f,
        snapshot->dynamic_connection_target_index == UINT32_MAX
            ? (KitRenderColor){110u, 125u, 123u, 255u}
            : (KitRenderColor){74u, 222u, 128u, 255u});
    if (result.code != CORE_OK ||
        snapshot->dynamic_connection_target_index >= snapshot->dynamic_assembly.node_count) {
        return result;
    }
    {
        uint32_t target = snapshot->dynamic_connection_target_index;
        double target_x;
        double target_y;
        if (connected_mechanics_sim_viewport_project(
                &snapshot->viewport.camera,
                (CoreViewport3DVec3d){
                    snapshot->dynamic_runtime.nodes[target].position_x_m,
                    snapshot->dynamic_runtime.nodes[target].position_y_m, 0.0},
                pane->rect.x + pane->rect.width * 0.5,
                pane->rect.y + pane->rect.height * 0.52,
                &target_x, &target_y, &depth)) {
            return draw_screen_border(frame, (float)target_x - 13.0f,
                (float)target_y - 13.0f, 26.0f, 26.0f,
                (KitRenderColor){74u, 222u, 128u, 255u});
        }
    }
    return core_result_ok();
}

static CoreResult draw_selected_connector_handle(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane) {
    uint32_t index = snapshot->dynamic_selected_connector_index;
    const ConnectedMechanicsSpringDamper *connector;
    const ConnectedMechanicsRuntimeNodeState *a;
    const ConnectedMechanicsRuntimeNodeState *b;
    double x, y, depth;
    if (!snapshot->dynamic_edit_mode ||
        index >= snapshot->dynamic_assembly.connector_count) {
        return core_result_ok();
    }
    connector = &snapshot->dynamic_assembly.connectors[index];
    a = &snapshot->dynamic_runtime.nodes[connector->node_a_index];
    b = &snapshot->dynamic_runtime.nodes[connector->node_b_index];
    if (!connected_mechanics_sim_viewport_project(
            &snapshot->viewport.camera,
            (CoreViewport3DVec3d){
                (a->position_x_m + b->position_x_m) * 0.5,
                (a->position_y_m + b->position_y_m) * 0.5, 0.0},
            pane->rect.x + pane->rect.width * 0.5,
            pane->rect.y + pane->rect.height * 0.52, &x, &y, &depth)) {
        return core_result_ok();
    }
    (void)depth;
    return draw_handle(frame, (float)x, (float)y - 22.0f,
                       (KitRenderColor){250u, 204u, 21u, 255u}, false, false);
}

CoreResult connected_mechanics_sim_render_dynamic_overlay(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    const ConnectedMechanicsMechanicsVisualFrame *visual_frame) {
    CoreResult result;
    if (frame == NULL || snapshot == NULL || pane == NULL ||
        visual_frame == NULL || !snapshot->dynamic_published) {
        return core_result_ok();
    }
    result = connected_mechanics_sim_mechanics_visual_lower_dynamic(
        frame, snapshot, pane, visual_frame);
    if (result.code != CORE_OK) return result;
    result = draw_connection_preview(frame, snapshot, pane);
    if (result.code != CORE_OK) return result;
    result = draw_selected_node_handles(frame, snapshot, pane);
    if (result.code != CORE_OK) return result;
    return draw_selected_connector_handle(frame, snapshot, pane);
}
