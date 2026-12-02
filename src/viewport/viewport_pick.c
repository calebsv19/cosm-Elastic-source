#include "connected_mechanics_sim/viewport/viewport.h"

bool connected_mechanics_sim_viewport_pick(
    ConnectedMechanicsAppContext *context,
    const CorePaneLeafRect *center_pane,
    double screen_x,
    double screen_y,
    bool select) {
    ConnectedMechanicsViewportState *viewport;
    CoreViewport3DState projection_camera;
    CoreScreenPickResult result;
    double center_x;
    double center_y;
    size_t index;
    size_t count = 0u;
    if (context == NULL || center_pane == NULL || !context->viewport.initialized) {
        return false;
    }
    viewport = &context->viewport;
    projection_camera = viewport->camera;
    projection_camera.scale_px_per_world_unit *= viewport->device_scale;
    center_x = center_pane->rect.x + center_pane->rect.width * 0.5;
    center_y = center_pane->rect.y + center_pane->rect.height * 0.52;
    for (index = 0u; index < CONNECTED_MECHANICS_REFERENCE_NODE_COUNT; ++index) {
        double x;
        double y;
        double depth;
        if (!connected_mechanics_sim_viewport_project(
                &projection_camera,
                viewport->nodes[index],
                center_x,
                center_y,
                &x,
                &y,
                &depth)) {
            return false;
        }
        viewport->pick_candidates[count++] = (CoreScreenPickCandidate){
            (uint64_t)(index + 1u),
            (int64_t)index,
            x,
            y,
            depth
        };
    }
    for (index = 0u; index < CONNECTED_MECHANICS_REFERENCE_MEMBER_COUNT; ++index) {
        ConnectedMechanicsReferenceMember member = viewport->members[index];
        CoreViewport3DVec3d midpoint = {
            (viewport->nodes[member.node_a].x + viewport->nodes[member.node_b].x) * 0.5,
            (viewport->nodes[member.node_a].y + viewport->nodes[member.node_b].y) * 0.5,
            (viewport->nodes[member.node_a].z + viewport->nodes[member.node_b].z) * 0.5
        };
        double x;
        double y;
        double depth;
        if (!connected_mechanics_sim_viewport_project(
                &projection_camera,
                midpoint,
                center_x,
                center_y,
                &x,
                &y,
                &depth)) {
            return false;
        }
        viewport->pick_candidates[count++] = (CoreScreenPickCandidate){
            (uint64_t)(101u + index),
            (int64_t)index,
            x,
            y,
            depth
        };
    }
    viewport->projection_revision += 1u;
    if (core_screen_pick_index_rebuild(
            &viewport->pick_index,
            viewport->pick_candidates,
            count,
            viewport->projection_revision).code != CORE_OK ||
        core_screen_pick_query_nearest(
            &viewport->pick_index,
            screen_x,
            screen_y,
            &result).code != CORE_OK) {
        return false;
    }
    viewport->hovered_key = result.found ? result.stable_key : 0u;
    if (select) {
        viewport->selected_key = viewport->hovered_key;
    }
    return true;
}
