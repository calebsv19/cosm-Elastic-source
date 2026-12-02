#include "connected_mechanics_sim/render/render_pipeline.h"

#include "connected_mechanics_sim/viewport/viewport.h"

#include <math.h>
#include <stdio.h>

/* The viewport projector returns doubles.  Keep conversion storage separate so
 * an overlay never aliases float backing as a double output. */
static bool project_float(const ConnectedMechanicsFrameSnapshot *snapshot,
                          const CorePaneLeafRect *pane, double world_x, double world_y,
                          float *screen_x, float *screen_y) {
    double x;
    double y;
    double depth;
    if (!connected_mechanics_sim_viewport_project(
            &snapshot->viewport.camera, (CoreViewport3DVec3d){world_x, world_y, 0.0},
            pane->rect.x + pane->rect.width * 0.5,
            pane->rect.y + pane->rect.height * 0.52, &x, &y, &depth)) return false;
    *screen_x = (float)x;
    *screen_y = (float)y;
    return true;
}

static CoreResult line(KitRenderFrame *frame, float ax, float ay, float bx, float by,
                       float thickness, KitRenderColor color) {
    KitRenderLineCommand command = {{ax, ay}, {bx, by}, thickness, color,
        kit_render_identity_transform()};
    return kit_render_push_line(frame, &command);
}

static CoreResult border(KitRenderFrame *frame, float x, float y, float width, float height,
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

static CoreResult arrow(KitRenderFrame *frame, float x, float y, float dx, float dy,
                        KitRenderColor color) {
    const float length = sqrtf(dx * dx + dy * dy);
    CoreResult result;
    if (length < 2.0f) return core_result_ok();
    result = line(frame, x, y, x + dx, y + dy, 2.0f, color);
    if (result.code != CORE_OK) return result;
    result = line(frame, x + dx, y + dy, x + dx - dy * 0.20f - dx * 0.14f,
                  y + dy, 1.5f, color);
    if (result.code != CORE_OK) return result;
    return line(frame, x + dx, y + dy, x + dx + dy * 0.20f - dx * 0.14f,
                y + dy, 1.5f, color);
}

static const char *mode_name(ConnectedMechanicsDiagnosticsOverlayMode mode) {
    switch (mode) {
        case CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_CONSTRAINTS: return "constraints";
        case CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_CONTACTS: return "contacts";
        case CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_MOTION: return "motion";
        case CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_SOLVER: return "solver";
        default: return "off";
    }
}

static CoreResult solver_readout(ConnectedMechanicsRenderPipelineState *pipeline,
                                 KitRenderFrame *frame, const CorePaneLeafRect *pane) {
    const ConnectedMechanicsFrameSnapshot *snapshot = &pipeline->snapshot;
    char line_text[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    char *stored;
    KitRenderTextCommand text;
    float x = pane->rect.x + 16.0f;
    float y = pane->rect.y + snapshot->pane_style.header_height + 48.0f;
    (void)snprintf(line_text, sizeof(line_text), "Diagnostics: %s", mode_name(snapshot->diagnostics_overlay_mode));
    stored = connected_mechanics_sim_render_store_frame_text(pipeline, line_text);
    if (stored == NULL) return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "diagnostic text capacity"};
    text = (KitRenderTextCommand){{x, y}, stored, CORE_FONT_ROLE_UI_MEDIUM,
        CORE_FONT_TEXT_SIZE_CAPTION, CORE_THEME_COLOR_TEXT_PRIMARY, kit_render_identity_transform()};
    if (kit_render_push_text(frame, &text).code != CORE_OK) return (CoreResult){CORE_ERR_INVALID_ARG, "diagnostic title"};
    if (snapshot->rigid_published) {
        (void)snprintf(line_text, sizeof(line_text), "rigid: %zu bodies %zu joints residual %.3g m",
            snapshot->rigid_world.body_count, snapshot->rigid_world.joint_count,
            snapshot->rigid_world_diagnostics.maximum_joint_residual_m);
    } else {
        (void)snprintf(line_text, sizeof(line_text), "solver: %u iters %u residual %.3g m",
            snapshot->dynamic_world_state.constraint_diagnostics.executed_iterations,
            snapshot->dynamic_world_state.constraint_diagnostics.requested_iterations,
            snapshot->dynamic_world_state.constraint_diagnostics.maximum_residual_m);
    }
    stored = connected_mechanics_sim_render_store_frame_text(pipeline, line_text);
    if (stored == NULL) return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "diagnostic text capacity"};
    text.origin.y += 18.0f; text.text = stored;
    if (kit_render_push_text(frame, &text).code != CORE_OK) return (CoreResult){CORE_ERR_INVALID_ARG, "diagnostic solver"};
    if (snapshot->rigid_published) {
        (void)snprintf(line_text, sizeof(line_text), "contacts: %zu active · wheel radius %.3g m",
            snapshot->rigid_world_diagnostics.contact_count,
            snapshot->rigid_world.joint_count > 0u ? snapshot->rigid_world.joints[0].pulley_radius_m : 0.0);
    } else {
        (void)snprintf(line_text, sizeof(line_text), "contacts: %zu active, %zu candidates, %.3g m pen",
            snapshot->dynamic_world_state.contact_diagnostics.contact_count,
            snapshot->dynamic_world_state.contact_diagnostics.candidate_count,
            snapshot->dynamic_world_state.contact_diagnostics.maximum_penetration_m);
    }
    stored = connected_mechanics_sim_render_store_frame_text(pipeline, line_text);
    if (stored == NULL) return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "diagnostic text capacity"};
    text.origin.y += 18.0f; text.text = stored;
    return kit_render_push_text(frame, &text);
}

CoreResult connected_mechanics_sim_render_diagnostics_overlay(
    ConnectedMechanicsRenderPipelineState *pipeline,
    KitRenderFrame *frame,
    const CorePaneLeafRect *pane) {
    const ConnectedMechanicsFrameSnapshot *snapshot;
    size_t i;
    CoreResult result;
    if (pipeline == NULL || frame == NULL || pane == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "diagnostic overlay arguments"};
    }
    snapshot = &pipeline->snapshot;
    if (!snapshot->dynamic_published || !snapshot->diagnostics_visible ||
        snapshot->diagnostics_overlay_mode == CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_OFF) {
        return core_result_ok();
    }
    if (snapshot->diagnostics_overlay_mode == CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_SOLVER ||
        snapshot->diagnostics_overlay_mode == CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_CONSTRAINTS) {
        result = solver_readout(pipeline, frame, pane);
        if (result.code != CORE_OK) return result;
    }
    if (snapshot->rigid_published) {
        if (snapshot->diagnostics_overlay_mode == CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_CONSTRAINTS) {
            for (i = 0u; i < snapshot->rigid_world.joint_count; ++i) {
                const ConnectedMechanicsRigidJointDefinition *joint = &snapshot->rigid_world.joints[i];
                float ax, ay, bx, by;
                if (!project_float(snapshot, pane,
                        snapshot->rigid_world_state.bodies[joint->body_a_index].position_m.x,
                        snapshot->rigid_world_state.bodies[joint->body_a_index].position_m.y, &ax, &ay) ||
                    !project_float(snapshot, pane,
                        snapshot->rigid_world_state.bodies[joint->body_b_index].position_m.x,
                        snapshot->rigid_world_state.bodies[joint->body_b_index].position_m.y, &bx, &by)) continue;
                result = line(frame, ax, ay, bx, by, 1.5f, (KitRenderColor){250u, 204u, 21u, 180u});
                if (result.code != CORE_OK) return result;
            }
        } else if (snapshot->diagnostics_overlay_mode == CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_MOTION) {
            for (i = 0u; i < snapshot->rigid_world.body_count; ++i) {
                float x, y;
                if (!project_float(snapshot, pane, snapshot->rigid_world_state.bodies[i].position_m.x,
                        snapshot->rigid_world_state.bodies[i].position_m.y, &x, &y)) continue;
                result = arrow(frame, x, y,
                    (float)(snapshot->rigid_world_state.bodies[i].velocity_mps.x * 26.0),
                    (float)(-snapshot->rigid_world_state.bodies[i].velocity_mps.y * 26.0),
                    (KitRenderColor){59u, 130u, 246u, 220u});
                if (result.code != CORE_OK) return result;
            }
        }
        return core_result_ok();
    }
    if (snapshot->diagnostics_overlay_mode == CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_CONSTRAINTS) {
        for (i = 0u; i < snapshot->dynamic_assembly.constraint_count; ++i) {
            const ConnectedMechanicsDynamicConstraint *constraint = &snapshot->dynamic_assembly.constraints[i];
            float ax, ay, bx, by;
            float thickness;
            if ((constraint->kind != CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE && constraint->kind != CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION) ||
                constraint->node_a_index >= snapshot->dynamic_assembly.node_count ||
                constraint->node_b_index >= snapshot->dynamic_assembly.node_count ||
                !project_float(snapshot, pane,
                    snapshot->dynamic_runtime.nodes[constraint->node_a_index].position_x_m,
                    snapshot->dynamic_runtime.nodes[constraint->node_a_index].position_y_m, &ax, &ay) ||
                !project_float(snapshot, pane,
                    snapshot->dynamic_runtime.nodes[constraint->node_b_index].position_x_m,
                    snapshot->dynamic_runtime.nodes[constraint->node_b_index].position_y_m, &bx, &by)) continue;
            thickness = 1.0f + (float)fmin(4.0, fabs(snapshot->dynamic_world_state.constraints[i].residual_m) * 200.0);
            result = line(frame, ax, ay, bx, by, thickness, (KitRenderColor){250u, 204u, 21u, 180u});
            if (result.code != CORE_OK) return result;
        }
    } else if (snapshot->diagnostics_overlay_mode == CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_CONTACTS) {
        for (i = 0u; i < snapshot->dynamic_assembly.node_count; ++i) {
            float x, y, edge_x, edge_y;
            if (!project_float(snapshot, pane, snapshot->dynamic_runtime.nodes[i].position_x_m,
                               snapshot->dynamic_runtime.nodes[i].position_y_m, &x, &y) ||
                !project_float(snapshot, pane, snapshot->dynamic_runtime.nodes[i].position_x_m +
                               snapshot->dynamic_world.particle_contact_radius_m,
                               snapshot->dynamic_runtime.nodes[i].position_y_m +
                               snapshot->dynamic_world.particle_contact_radius_m, &edge_x, &edge_y)) continue;
            result = border(frame, x - fabsf(edge_x - x), y - fabsf(edge_y - y),
                            fabsf(edge_x - x) * 2.0f, fabsf(edge_y - y) * 2.0f,
                            (KitRenderColor){249u, 115u, 22u, 180u});
            if (result.code != CORE_OK) return result;
        }
        for (i = 0u; i < snapshot->dynamic_world_scratch.self_contact_pair_count && i < 24u; ++i) {
            uint32_t a = snapshot->dynamic_world_scratch.self_contact_pair_a[i];
            uint32_t b = snapshot->dynamic_world_scratch.self_contact_pair_b[i];
            float ax, ay, bx, by;
            if (a >= snapshot->dynamic_assembly.node_count || b >= snapshot->dynamic_assembly.node_count ||
                !project_float(snapshot, pane, snapshot->dynamic_runtime.nodes[a].position_x_m, snapshot->dynamic_runtime.nodes[a].position_y_m, &ax, &ay) ||
                !project_float(snapshot, pane, snapshot->dynamic_runtime.nodes[b].position_x_m, snapshot->dynamic_runtime.nodes[b].position_y_m, &bx, &by)) continue;
            result = line(frame, ax, ay, bx, by, 1.0f, (KitRenderColor){239u, 68u, 68u, 210u});
            if (result.code != CORE_OK) return result;
        }
    } else if (snapshot->diagnostics_overlay_mode == CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_MOTION) {
        for (i = 0u; i < snapshot->dynamic_assembly.node_count; ++i) {
            float x, y;
            if (!project_float(snapshot, pane, snapshot->dynamic_runtime.nodes[i].position_x_m,
                               snapshot->dynamic_runtime.nodes[i].position_y_m, &x, &y)) continue;
            result = arrow(frame, x, y,
                (float)(snapshot->dynamic_runtime.nodes[i].velocity_x_m_per_s * 26.0),
                (float)(-snapshot->dynamic_runtime.nodes[i].velocity_y_m_per_s * 26.0),
                (KitRenderColor){59u, 130u, 246u, 220u});
            if (result.code != CORE_OK) return result;
            result = arrow(frame, x, y,
                (float)(snapshot->dynamic_world_scratch.force_x_n[i] * 18.0),
                (float)(-snapshot->dynamic_world_scratch.force_y_n[i] * 18.0),
                (KitRenderColor){239u, 68u, 68u, 220u});
            if (result.code != CORE_OK) return result;
        }
    }
    return core_result_ok();
}
