#include "connected_mechanics_sim/workspace/workspace_dynamic_hit.h"

#include "connected_mechanics_sim/viewport/viewport.h"
#include "connected_mechanics_sim/workspace/workspace.h"

#include <math.h>
#include <stdint.h>

static ConnectedMechanicsDynamicHit dynamic_hit_none(void) {
    return (ConnectedMechanicsDynamicHit){
        CONNECTED_MECHANICS_DYNAMIC_HIT_NONE,
        UINT32_MAX
    };
}

static bool point_in_rect(CorePaneRect rect, float x, float y) {
    return x >= rect.x && y >= rect.y &&
           x < rect.x + rect.width && y < rect.y + rect.height;
}

static bool hit_equal(
    ConnectedMechanicsDynamicHit a,
    ConnectedMechanicsDynamicHit b) {
    return a.kind == b.kind && a.index == b.index;
}

static bool project_node(
    const ConnectedMechanicsAppContext *context,
    const CorePaneLeafRect *pane,
    const ConnectedMechanicsRuntimeNodeState *node,
    double *out_x,
    double *out_y) {
    CoreViewport3DState camera;
    double depth;

    camera = context->viewport.camera;
    camera.scale_px_per_world_unit *= context->viewport.device_scale;
    return connected_mechanics_sim_viewport_project(
        &camera,
        (CoreViewport3DVec3d){node->position_x_m, node->position_y_m, 0.0},
        pane->rect.x + pane->rect.width * 0.5,
        pane->rect.y + pane->rect.height * 0.52,
        out_x,
        out_y,
        &depth);
}

static bool rigid_body_hit(const ConnectedMechanicsAppContext *context,
    const CorePaneLeafRect *pane, uint32_t index, float x, float y, double *out_distance) {
    const ConnectedMechanicsRigidBodyDefinition *definition;
    const CoreRigid2DBody *body;
    double screen_x, screen_y, depth, scale, dx, dy;
    if (context == NULL || pane == NULL || out_distance == NULL || !context->rigid_published ||
        index >= context->rigid_world.body_count) return false;
    definition = &context->rigid_world.bodies[index];
    body = &context->rigid_world_state.bodies[index];
    scale = context->viewport.camera.scale_px_per_world_unit * context->viewport.device_scale;
    if (!isfinite(scale) || scale <= 1e-9 || !connected_mechanics_sim_viewport_project(
            &context->viewport.camera, (CoreViewport3DVec3d){body->position_m.x, body->position_m.y, 0.0},
            pane->rect.x + pane->rect.width * 0.5, pane->rect.y + pane->rect.height * 0.52,
            &screen_x, &screen_y, &depth)) return false;
    dx = (double)x - screen_x;
    dy = screen_y - (double)y;
    if (definition->shape.kind == CORE_COLLISION2D_SHAPE_CIRCLE) {
        const double radius = fmax(10.0, definition->shape.data.circle.radius * scale + 4.0);
        *out_distance = dx * dx + dy * dy;
        return *out_distance <= radius * radius;
    }
    if (definition->shape.kind == CORE_COLLISION2D_SHAPE_BOX) {
        const double world_x = dx / scale;
        const double world_y = dy / scale;
        const double c = cos(body->angle_rad);
        const double s = sin(body->angle_rad);
        const double local_x = world_x * c + world_y * s;
        const double local_y = -world_x * s + world_y * c;
        const double tolerance = 4.0 / scale;
        if (fabs(local_x) > definition->shape.data.box.half_width + tolerance ||
            fabs(local_y) > definition->shape.data.box.half_height + tolerance) return false;
        *out_distance = local_x * local_x + local_y * local_y;
        return true;
    }
    return false;
}

static bool nodes_are_connected(
    const ConnectedMechanicsDynamicAssembly *assembly,
    uint32_t a,
    uint32_t b) {
    size_t index;
    for (index = 0u; index < assembly->connector_count; ++index) {
        const ConnectedMechanicsSpringDamper *connector = &assembly->connectors[index];
        if ((connector->node_a_index == a && connector->node_b_index == b) ||
            (connector->node_a_index == b && connector->node_b_index == a)) {
            return true;
        }
    }
    return false;
}

static bool connection_candidate(
    const ConnectedMechanicsDynamicAssembly *assembly,
    uint32_t source_index,
    uint32_t candidate_index) {
    return source_index < assembly->node_count &&
        candidate_index < assembly->node_count &&
        source_index != candidate_index &&
        !assembly->nodes[source_index].fixed &&
        !nodes_are_connected(assembly, source_index, candidate_index);
}

bool connected_mechanics_sim_workspace_force_handle_position(
    const ConnectedMechanicsAppContext *context,
    uint32_t node_index,
    float *out_x,
    float *out_y) {
    const CorePaneLeafRect *pane;
    const ConnectedMechanicsDynamicAssembly *assembly;
    const ConnectedMechanicsDynamicRuntime *runtime;
    double screen_x;
    double screen_y;
    double scale;

    if (context == NULL || out_x == NULL || out_y == NULL ||
        context->world2d_owner || !context->dynamic_published || context->viewport.inspection_3d_active) {
        return false;
    }
    assembly = context->dynamic_edit_mode
        ? &context->dynamic_draft_assembly : &context->dynamic_assembly;
    runtime = context->dynamic_edit_mode
        ? &context->dynamic_draft_runtime : &context->dynamic_runtime;
    pane = connected_mechanics_sim_workspace_pane(
        context, CONNECTED_MECHANICS_PANE_CENTER);
    scale = context->viewport.camera.scale_px_per_world_unit *
        context->viewport.device_scale;
    if (pane == NULL || node_index >= assembly->node_count ||
        assembly->nodes[node_index].fixed || !isfinite(scale) || scale <= 1e-9 ||
        !project_node(context, pane, &runtime->nodes[node_index], &screen_x, &screen_y)) {
        return false;
    }
    *out_x = (float)(screen_x + assembly->nodes[node_index].external_force_x_n * scale / 20.0);
    *out_y = (float)(screen_y - 38.0 -
        assembly->nodes[node_index].external_force_y_n * scale / 20.0);
    return isfinite(*out_x) && isfinite(*out_y);
}

bool connected_mechanics_sim_workspace_connection_available(
    const ConnectedMechanicsAppContext *context,
    uint32_t source_index) {
    const ConnectedMechanicsDynamicAssembly *assembly;
    uint32_t index;
    if (context == NULL || !context->dynamic_published) return false;
    assembly = context->dynamic_edit_mode
        ? &context->dynamic_draft_assembly : &context->dynamic_assembly;
    for (index = 0u; index < assembly->node_count; ++index) {
        if (connection_candidate(assembly, source_index, index)) return true;
    }
    return false;
}

bool connected_mechanics_sim_workspace_connection_target_at(
    const ConnectedMechanicsAppContext *context,
    uint32_t source_index,
    float x,
    float y,
    uint32_t *out_target_index) {
    const CorePaneLeafRect *pane;
    const ConnectedMechanicsDynamicAssembly *assembly;
    const ConnectedMechanicsDynamicRuntime *runtime;
    uint32_t index;
    double nearest_distance = 32.0 * 32.0;
    uint32_t nearest = UINT32_MAX;
    if (out_target_index == NULL || context == NULL || !context->dynamic_published) {
        return false;
    }
    *out_target_index = UINT32_MAX;
    pane = connected_mechanics_sim_workspace_pane(
        context, CONNECTED_MECHANICS_PANE_CENTER);
    if (pane == NULL || !point_in_rect(pane->rect, x, y)) return true;
    assembly = context->dynamic_edit_mode
        ? &context->dynamic_draft_assembly : &context->dynamic_assembly;
    runtime = context->dynamic_edit_mode
        ? &context->dynamic_draft_runtime : &context->dynamic_runtime;
    for (index = 0u; index < assembly->node_count; ++index) {
        double screen_x;
        double screen_y;
        double dx;
        double dy;
        double distance;
        if (!connection_candidate(assembly, source_index, index) ||
            !project_node(context, pane, &runtime->nodes[index], &screen_x, &screen_y)) {
            continue;
        }
        dx = screen_x - (double)x;
        dy = screen_y - (double)y;
        distance = dx * dx + dy * dy;
        if (distance <= nearest_distance) {
            nearest_distance = distance;
            nearest = index;
        }
    }
    *out_target_index = nearest;
    return true;
}

bool connected_mechanics_sim_workspace_dynamic_hit_at(
    const ConnectedMechanicsAppContext *context,
    float x,
    float y,
    ConnectedMechanicsDynamicHit *out_hit) {
    const CorePaneLeafRect *pane;
    const ConnectedMechanicsDynamicAssembly *assembly;
    const ConnectedMechanicsDynamicRuntime *runtime;
    size_t index;
    size_t nearest_node = SIZE_MAX;
    size_t nearest_connector = SIZE_MAX;
    double nearest_node_distance = INFINITY;
    double nearest_connector_distance = 14.0 * 14.0;

    if (out_hit == NULL || context == NULL || !context->workspace.initialized) {
        return false;
    }
    *out_hit = dynamic_hit_none();
    if (context->world2d_owner || !context->dynamic_published || context->viewport.inspection_3d_active) {
        return true;
    }
    pane = connected_mechanics_sim_workspace_pane(
        context, CONNECTED_MECHANICS_PANE_CENTER);
    if (pane == NULL || !point_in_rect(pane->rect, x, y)) {
        return true;
    }
    assembly = context->dynamic_edit_mode
        ? &context->dynamic_draft_assembly : &context->dynamic_assembly;
    runtime = context->dynamic_edit_mode
        ? &context->dynamic_draft_runtime : &context->dynamic_runtime;

    if (context->dynamic_edit_mode &&
        context->workspace.dynamic_selected_node_index < assembly->node_count) {
        uint32_t selected = context->workspace.dynamic_selected_node_index;
        const ConnectedMechanicsDynamicNode *node = &assembly->nodes[selected];
        double dx;
        double dy;
        float force_x;
        float force_y;
        if (!node->fixed &&
            connected_mechanics_sim_workspace_force_handle_position(
                context, selected, &force_x, &force_y)) {
            dx = (double)force_x - (double)x;
            dy = (double)force_y - (double)y;
            if (dx * dx + dy * dy <= 16.0 * 16.0) {
                *out_hit = (ConnectedMechanicsDynamicHit){
                    CONNECTED_MECHANICS_DYNAMIC_HIT_LOAD_HANDLE, selected};
                return true;
            }
        }
        {
            double screen_x;
            double screen_y;
            if (!node->fixed && project_node(
                    context, pane, &runtime->nodes[selected], &screen_x, &screen_y)) {
                dx = screen_x - (double)x;
                dy = screen_y - (double)y;
            if ((dx + 38.0) * (dx + 38.0) + dy * dy <= 16.0 * 16.0) {
                *out_hit = (ConnectedMechanicsDynamicHit){
                    connected_mechanics_sim_workspace_connection_available(context, selected)
                        ? CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTION_HANDLE
                        : CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTION_HANDLE_DISABLED,
                    selected};
                return true;
            }
            }
        }
    }

    for (index = 0u; index < assembly->node_count; ++index) {
        const ConnectedMechanicsDynamicNode *node = &assembly->nodes[index];
        double screen_x;
        double screen_y;
        double dx;
        double dy;
        double distance;
        if (node->fixed || !project_node(
                context, pane, &runtime->nodes[index], &screen_x, &screen_y)) {
            continue;
        }
        if (context->rigid_published && index < context->rigid_world.body_count) {
            if (!rigid_body_hit(context, pane, (uint32_t)index, x, y, &distance)) continue;
            if (distance <= nearest_node_distance) { nearest_node_distance = distance; nearest_node = index; }
            continue;
        }
        dx = screen_x - (double)x;
        dy = screen_y - (double)y;
        distance = dx * dx + dy * dy;
        if (distance <= 17.0 * 17.0 && distance <= nearest_node_distance) {
            nearest_node_distance = distance;
            nearest_node = index;
        }
    }
    if (nearest_node != SIZE_MAX) {
        *out_hit = (ConnectedMechanicsDynamicHit){
            CONNECTED_MECHANICS_DYNAMIC_HIT_NODE, (uint32_t)nearest_node};
        return true;
    }

    for (index = 0u; index < assembly->connector_count; ++index) {
        const ConnectedMechanicsSpringDamper *connector = &assembly->connectors[index];
        double ax;
        double ay;
        double bx;
        double by;
        double dx;
        double dy;
        double length_squared;
        double t;
        double closest_x;
        double closest_y;
        double distance;
        if (connector->node_a_index >= assembly->node_count ||
            connector->node_b_index >= assembly->node_count ||
            !project_node(context, pane, &runtime->nodes[connector->node_a_index], &ax, &ay) ||
            !project_node(context, pane, &runtime->nodes[connector->node_b_index], &bx, &by)) {
            continue;
        }
        dx = bx - ax;
        dy = by - ay;
        length_squared = dx * dx + dy * dy;
        if (length_squared <= 1e-9) {
            continue;
        }
        t = (((double)x - ax) * dx + ((double)y - ay) * dy) / length_squared;
        if (t < 0.0) t = 0.0;
        if (t > 1.0) t = 1.0;
        closest_x = ax + t * dx;
        closest_y = ay + t * dy;
        distance = (closest_x - (double)x) * (closest_x - (double)x) +
                   (closest_y - (double)y) * (closest_y - (double)y);
        if (distance <= nearest_connector_distance) {
            nearest_connector_distance = distance;
            nearest_connector = index;
        }
    }
    if (nearest_connector != SIZE_MAX) {
        *out_hit = (ConnectedMechanicsDynamicHit){
            CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTOR,
            (uint32_t)nearest_connector};
    }
    return true;
}

bool connected_mechanics_sim_workspace_set_dynamic_hover(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsDynamicHit hit) {
    if (context == NULL || !context->workspace.initialized ||
        hit.kind < CONNECTED_MECHANICS_DYNAMIC_HIT_NONE ||
        hit.kind > CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTION_HANDLE_DISABLED) {
        return false;
    }
    if (hit.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_NONE) {
        hit = dynamic_hit_none();
    }
    if (hit_equal(context->workspace.dynamic_hover, hit)) {
        return false;
    }
    context->workspace.dynamic_hover = hit;
    return true;
}

bool connected_mechanics_sim_workspace_clear_dynamic_hover(
    ConnectedMechanicsAppContext *context) {
    return connected_mechanics_sim_workspace_set_dynamic_hover(
        context, dynamic_hit_none());
}
