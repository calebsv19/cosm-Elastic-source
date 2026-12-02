#include "connected_mechanics_sim/render/mechanics_visual.h"
#include "connected_mechanics_sim/render/mechanics_spring_geometry.h"
#include "connected_mechanics_sim/render/mechanics_visual_style.h"
#include "connected_mechanics_sim/viewport/viewport.h"

#include <math.h>
#include <string.h>

static CoreResult push_descriptor(
    ConnectedMechanicsMechanicsVisualFrame *visual_frame,
    ConnectedMechanicsVisualDescriptor descriptor) {
    if (visual_frame->descriptor_count >=
        CONNECTED_MECHANICS_MECHANICS_VISUAL_CAPACITY) {
        return (CoreResult){CORE_ERR_OUT_OF_MEMORY,
                            "mechanics visual descriptor capacity"};
    }
    visual_frame->descriptors[visual_frame->descriptor_count++] = descriptor;
    return core_result_ok();
}

static bool node_has_pin_attachment(
    const ConnectedMechanicsFrameSnapshot *snapshot,
    uint32_t node_index) {
    size_t index;
    for (index = 0u; index < snapshot->dynamic_assembly.constraint_count; ++index) {
        const ConnectedMechanicsDynamicConstraint *constraint =
            &snapshot->dynamic_assembly.constraints[index];
        if (constraint->kind == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT &&
            constraint->node_a_index == node_index) {
            return true;
        }
    }
    return false;
}

CoreResult connected_mechanics_sim_mechanics_visual_build(
    ConnectedMechanicsMechanicsVisualFrame *visual_frame,
    const ConnectedMechanicsFrameSnapshot *snapshot) {
    size_t index;
    const ConnectedMechanicsMechanicsVisualStyle *spring =
        connected_mechanics_sim_mechanics_visual_style(
            CONNECTED_MECHANICS_MECHANICS_STYLE_SPRING_DEFAULT);
    const ConnectedMechanicsMechanicsVisualStyle *support =
        connected_mechanics_sim_mechanics_visual_style(
            CONNECTED_MECHANICS_MECHANICS_STYLE_SUPPORT_FIXED);
    const ConnectedMechanicsMechanicsVisualStyle *mass =
        connected_mechanics_sim_mechanics_visual_style(
            CONNECTED_MECHANICS_MECHANICS_STYLE_MASS_DEFAULT);
    const ConnectedMechanicsMechanicsVisualStyle *load =
        connected_mechanics_sim_mechanics_visual_style(
            CONNECTED_MECHANICS_MECHANICS_STYLE_LOAD_FORCE);
    if (visual_frame == NULL || snapshot == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG,
                            "mechanics visual build arguments"};
    }
    if (spring == NULL || support == NULL || mass == NULL || load == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "mechanics visual style catalog"};
    }
    memset(visual_frame, 0, sizeof(*visual_frame));
    if (snapshot->world2d.active || !snapshot->dynamic_published) return core_result_ok();
    if (snapshot->rigid_published) {
        const ConnectedMechanicsMechanicsVisualStyle *rigid =
            connected_mechanics_sim_mechanics_visual_style(
                CONNECTED_MECHANICS_MECHANICS_STYLE_RIGID_BODY);
        const ConnectedMechanicsMechanicsVisualStyle *pulley =
            connected_mechanics_sim_mechanics_visual_style(
                CONNECTED_MECHANICS_MECHANICS_STYLE_PULLEY);
        if (rigid == NULL || pulley == NULL) {
            return (CoreResult){CORE_ERR_INVALID_ARG, "rigid visual style catalog"};
        }
        for (index = 0u; index < snapshot->rigid_world.body_count; ++index) {
            const ConnectedMechanicsRigidBodyDefinition *body = &snapshot->rigid_world.bodies[index];
            const CoreRigid2DBody *state = &snapshot->rigid_world_state.bodies[index];
            ConnectedMechanicsVisualKind kind =
                body->mode == CONNECTED_MECHANICS_RIGID_BODY_STATIC && !snapshot->mixed_contact_mode
                    ? CONNECTED_MECHANICS_VISUAL_RIGID_PIVOT
                    : body->shape.kind == CORE_COLLISION2D_SHAPE_BOX
                    ? CONNECTED_MECHANICS_VISUAL_RIGID_BOX
                    : CONNECTED_MECHANICS_VISUAL_RIGID_CIRCLE;
            ConnectedMechanicsVisualDescriptor descriptor = {
                kind, (uint32_t)index,
                {state->position_m.x, state->position_m.y, 0.0},
                {body->shape.kind == CORE_COLLISION2D_SHAPE_BOX ? body->shape.data.box.half_width : 0.0,
                 body->shape.kind == CORE_COLLISION2D_SHAPE_BOX ? body->shape.data.box.half_height : 0.0, 0.0},
                rigid->line_thickness,
                (float)(body->shape.kind == CORE_COLLISION2D_SHAPE_CIRCLE
                    ? body->shape.data.circle.radius : 0.0),
                rigid->primary,
                state->angle_rad};
            if (kind == CONNECTED_MECHANICS_VISUAL_RIGID_PIVOT) {
                descriptor.radius = (float)(body->shape.kind == CORE_COLLISION2D_SHAPE_CIRCLE
                    ? body->shape.data.circle.radius : 0.06);
                descriptor.color = support->outline;
            }
            { CoreResult result = push_descriptor(visual_frame, descriptor); if (result.code != CORE_OK) return result; }
        }
        for (index = 0u; index < snapshot->rigid_world.joint_count; ++index) {
            const ConnectedMechanicsRigidJointDefinition *joint = &snapshot->rigid_world.joints[index];
            const CoreRigid2DBody *a = &snapshot->rigid_world_state.bodies[joint->body_a_index];
            const CoreRigid2DBody *b = &snapshot->rigid_world_state.bodies[joint->body_b_index];
            CoreResult result;
            if (joint->kind == CONNECTED_MECHANICS_RIGID_JOINT_PULLEY) {
                const ConnectedMechanicsRigidBodyDefinition *source_a = &snapshot->rigid_world.bodies[joint->body_a_index];
                const ConnectedMechanicsRigidBodyDefinition *source_b = &snapshot->rigid_world.bodies[joint->body_b_index];
                const double axis_length = hypot(joint->axis_x, joint->axis_y);
                const double dx = axis_length > 1e-12 ? joint->axis_x / axis_length : 0.0;
                const double dy = axis_length > 1e-12 ? joint->axis_y / axis_length : -1.0;
                const double px = -dy;
                const double py = dx;
                const double authored_a = (source_a->position_x_m - joint->anchor_x_m) * px +
                    (source_a->position_y_m - joint->anchor_y_m) * py;
                const double authored_b = (source_b->position_x_m - joint->anchor_x_m) * px +
                    (source_b->position_y_m - joint->anchor_y_m) * py;
                const double side_a = authored_a < 0.0 ? -1.0 : 1.0;
                const double side_b = authored_b < 0.0 ? -1.0 : 1.0;
                result = push_descriptor(visual_frame, (ConnectedMechanicsVisualDescriptor){
                    CONNECTED_MECHANICS_VISUAL_PULLEY_WHEEL, (uint32_t)index,
                    {joint->anchor_x_m, joint->anchor_y_m, 0.0}, {dx, dy, 0.0},
                    pulley->line_thickness, (float)joint->pulley_radius_m, pulley->primary, 0.0});
                if (result.code == CORE_OK) result = push_descriptor(visual_frame,
                    (ConnectedMechanicsVisualDescriptor){CONNECTED_MECHANICS_VISUAL_PULLEY_SPAN,
                    (uint32_t)index, {a->position_m.x, a->position_m.y, 0.0},
                    {joint->anchor_x_m + side_a * joint->pulley_radius_m * px,
                     joint->anchor_y_m + side_a * joint->pulley_radius_m * py, 0.0},
                    pulley->line_thickness, 0.0f, pulley->accent, 0.0});
                if (result.code == CORE_OK) result = push_descriptor(visual_frame,
                    (ConnectedMechanicsVisualDescriptor){CONNECTED_MECHANICS_VISUAL_PULLEY_SPAN,
                    (uint32_t)index,
                    {joint->anchor_x_m + side_b * joint->pulley_radius_m * px,
                     joint->anchor_y_m + side_b * joint->pulley_radius_m * py, 0.0},
                    {b->position_m.x, b->position_m.y, 0.0},
                    pulley->line_thickness, 0.0f, pulley->accent, 0.0});
            } else {
                result = push_descriptor(visual_frame, (ConnectedMechanicsVisualDescriptor){
                    CONNECTED_MECHANICS_VISUAL_STRAND_SEGMENT, (uint32_t)index,
                    {a->position_m.x, a->position_m.y, 0.0}, {b->position_m.x, b->position_m.y, 0.0},
                    2.5f, 0.0f, (KitRenderColor){151u, 127u, 220u, 255u}, 0.0});
            }
            if (result.code != CORE_OK) return result;
        }
    }
    for (index = 0u; index < snapshot->dynamic_assembly.static_collider_count; ++index) {
        const ConnectedMechanicsDynamicStaticCollider *collider =
            &snapshot->dynamic_assembly.static_colliders[index];
        CoreResult result = push_descriptor(visual_frame,
            (ConnectedMechanicsVisualDescriptor){
                collider->kind == CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE
                    ? CONNECTED_MECHANICS_VISUAL_STATIC_CIRCLE
                    : CONNECTED_MECHANICS_VISUAL_STATIC_BOX,
                (uint32_t)index,
                {collider->kind == CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE
                     ? collider->center_x_m : collider->center_x_m - collider->half_width_m,
                 collider->kind == CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE
                     ? collider->center_y_m : collider->center_y_m - collider->half_height_m, 0.0},
                {collider->center_x_m + collider->half_width_m,
                 collider->center_y_m + collider->half_height_m, 0.0},
                2.0f, (float)collider->radius_m,
                (KitRenderColor){224u, 134u, 55u, 255u}, 0.0});
        if (result.code != CORE_OK) return result;
    }
    for (index = 0u; index < snapshot->dynamic_assembly.kinematic_body_count; ++index) {
        const ConnectedMechanicsRuntimeKinematicBodyState *body =
            &snapshot->dynamic_runtime.kinematic_bodies[index];
        CoreResult result = push_descriptor(visual_frame, (ConnectedMechanicsVisualDescriptor){
            CONNECTED_MECHANICS_VISUAL_STATIC_CIRCLE, (uint32_t)index,
            {body->position_x_m, body->position_y_m, 0.0}, {0.0, 0.0, 0.0}, 3.0f,
            (float)snapshot->dynamic_assembly.kinematic_bodies[index].radius_m,
            (KitRenderColor){234u, 88u, 12u, 255u}, 0.0});
        if (result.code != CORE_OK) return result;
    }
    /* Motion history remains available to the runtime and Inspector, but the
       focused engineering viewport does not lower it. A trail reads as a
       second structural member behind a vertical spring and must never use the
       load-arrow lowering path. */
    for (index = 0u; index < snapshot->dynamic_assembly.connector_count; ++index) {
        const ConnectedMechanicsSpringDamper *connector =
            &snapshot->dynamic_assembly.connectors[index];
        if (connector->node_a_index >= snapshot->dynamic_assembly.node_count ||
            connector->node_b_index >= snapshot->dynamic_assembly.node_count) {
            return (CoreResult){CORE_ERR_INVALID_ARG,
                                "mechanics visual connector node index"};
        }
        {
            const ConnectedMechanicsRuntimeNodeState *a =
                &snapshot->dynamic_runtime.nodes[connector->node_a_index];
            const ConnectedMechanicsRuntimeNodeState *b =
                &snapshot->dynamic_runtime.nodes[connector->node_b_index];
            CoreResult result = push_descriptor(visual_frame,
                (ConnectedMechanicsVisualDescriptor){
                    CONNECTED_MECHANICS_VISUAL_SPRING_DAMPER, (uint32_t)index,
                    {a->position_x_m, a->position_y_m, 0.0},
                    {b->position_x_m, b->position_y_m, 0.0},
                    snapshot->dynamic_hover.kind ==
                            CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTOR &&
                        snapshot->dynamic_hover.index == index ? 4.0f : spring->line_thickness,
                    0.0f,
                    index == snapshot->dynamic_selected_connector_index
                        ? (KitRenderColor){250u, 204u, 21u, 255u}
                        : snapshot->dynamic_hover.kind ==
                                  CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTOR &&
                              snapshot->dynamic_hover.index == index
                        ? spring->accent : spring->primary, 0.0});
            if (result.code != CORE_OK) return result;
        }
    }
    for (index = 0u; index < snapshot->dynamic_assembly.constraint_count; ++index) {
        const ConnectedMechanicsDynamicConstraint *constraint =
            &snapshot->dynamic_assembly.constraints[index];
        const ConnectedMechanicsRuntimeNodeState *a;
        const ConnectedMechanicsRuntimeNodeState *b;
        CoreResult result;
        if ((constraint->kind != CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE && constraint->kind != CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION) ||
            (constraint->family == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_UNSPECIFIED &&
             strncmp(constraint->id, "stretch_", 8u) != 0)) continue;
        if (constraint->node_a_index >= snapshot->dynamic_assembly.node_count ||
            constraint->node_b_index >= snapshot->dynamic_assembly.node_count) {
            return (CoreResult){CORE_ERR_INVALID_ARG, "mechanics visual strand node index"};
        }
        a = &snapshot->dynamic_runtime.nodes[constraint->node_a_index];
        b = &snapshot->dynamic_runtime.nodes[constraint->node_b_index];
        result = push_descriptor(visual_frame, (ConnectedMechanicsVisualDescriptor){
            constraint->family == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_UNSPECIFIED
                ? CONNECTED_MECHANICS_VISUAL_STRAND_SEGMENT : CONNECTED_MECHANICS_VISUAL_CLOTH_EDGE,
            (uint32_t)index,
            {a->position_x_m, a->position_y_m, 0.0}, {b->position_x_m, b->position_y_m, 0.0},
            2.5f, 0.0f,
            constraint->family == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_SHEAR
                ? (KitRenderColor){151u, 127u, 220u, 170u}
                : constraint->family == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_BEND
                ? (KitRenderColor){111u, 136u, 151u, 130u}
                : (KitRenderColor){88u, 180u, 206u, 255u}, 0.0});
        if (result.code != CORE_OK) return result;
    }
    for(index=0;index<snapshot->boundary_edge_count;++index) {
        const ConnectedMechanicsRuntimeNodeState *a=&snapshot->dynamic_runtime.nodes[snapshot->boundary_edges[index][0]],*b=&snapshot->dynamic_runtime.nodes[snapshot->boundary_edges[index][1]];
        CoreResult result=push_descriptor(visual_frame,(ConnectedMechanicsVisualDescriptor){
            CONNECTED_MECHANICS_VISUAL_BOUNDARY_CAPSULE,(uint32_t)index,
            {a->position_x_m,a->position_y_m,0},{b->position_x_m,b->position_y_m,0},
            1.2f,(float)snapshot->dynamic_assembly.particle_contact_radius_m,{53,147,171,180},0});
        if(result.code!=CORE_OK)return result;
    }
    for (index = 0u; (!snapshot->rigid_published || snapshot->coupled) && index < snapshot->dynamic_assembly.node_count; ++index) {
        const ConnectedMechanicsDynamicNode *node =
            &snapshot->dynamic_assembly.nodes[index];
        const ConnectedMechanicsRuntimeNodeState *runtime =
            &snapshot->dynamic_runtime.nodes[index];
        bool anchored = node->fixed || node_has_pin_attachment(snapshot, (uint32_t)index);
        CoreResult result = push_descriptor(visual_frame,
            (ConnectedMechanicsVisualDescriptor){
                CONNECTED_MECHANICS_VISUAL_NODE, (uint32_t)index,
                {runtime->position_x_m, runtime->position_y_m, 0.0},
                {0.0, 0.0, 0.0}, 0.0f,
                anchored ? 8.0f : 13.0f,
                anchored ? support->accent : mass->primary, 0.0});
        if (result.code != CORE_OK) return result;
        /* Gravity belongs to the simulation model and Inspector, not a
         * persistent edit-looking glyph in the 2D assembly view.  Keep this
         * visual strictly for an authored external load. */
        if (!node->fixed &&
            (fabs(node->external_force_x_n) > 1e-9 ||
             fabs(node->external_force_y_n) > 1e-9)) {
            result = push_descriptor(visual_frame,
                (ConnectedMechanicsVisualDescriptor){
                    CONNECTED_MECHANICS_VISUAL_LOAD, (uint32_t)index,
                    {runtime->position_x_m, runtime->position_y_m + 0.46, 0.0},
                    {runtime->position_x_m, runtime->position_y_m + 0.12, 0.0},
                    load->line_thickness, 0.0f, load->primary, 0.0});
            if (result.code != CORE_OK) return result;
        }
    }
    return core_result_ok();
}

static CoreResult push_world_line(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    CoreViewport3DVec3d a,
    CoreViewport3DVec3d b,
    float thickness,
    KitRenderColor color) {
    double ax, ay, ad, bx, by, bd;
    KitRenderLineCommand line;
    if (!connected_mechanics_sim_viewport_project(
            &snapshot->viewport.camera, a,
            pane->rect.x + pane->rect.width * 0.5,
            pane->rect.y + pane->rect.height * 0.52, &ax, &ay, &ad) ||
        !connected_mechanics_sim_viewport_project(
            &snapshot->viewport.camera, b,
            pane->rect.x + pane->rect.width * 0.5,
            pane->rect.y + pane->rect.height * 0.52, &bx, &by, &bd)) {
        return (CoreResult){CORE_ERR_INVALID_ARG,
                            "mechanics visual projection"};
    }
    (void)ad;
    (void)bd;
    line = (KitRenderLineCommand){{(float)ax, (float)ay}, {(float)bx, (float)by},
        thickness, color, kit_render_identity_transform()};
    return kit_render_push_line(frame, &line);
}

static CoreResult push_world_stroked_line(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    CoreViewport3DVec3d a,
    CoreViewport3DVec3d b,
    float thickness,
    KitRenderColor color) {
    CoreResult result = push_world_line(
        frame, snapshot, pane, a, b, thickness + 2.0f,
        (KitRenderColor){234u, 237u, 240u, 255u});
    if (result.code != CORE_OK) return result;
    return push_world_line(frame, snapshot, pane, a, b, thickness, color);
}

static CoreResult push_screen_rect(
    KitRenderFrame *frame,
    float x,
    float y,
    float width,
    float height,
    KitRenderColor color) {
    KitRenderRectCommand rect = {
        {x, y, width, height}, 0.0f, color, kit_render_identity_transform()};
    return kit_render_push_rect(frame, &rect);
}

static CoreResult push_screen_border(
    KitRenderFrame *frame,
    float x,
    float y,
    float width,
    float height,
    KitRenderColor color) {
    CoreResult result = push_screen_rect(frame, x, y, width, 1.0f, color);
    if (result.code != CORE_OK) return result;
    result = push_screen_rect(frame, x, y + height - 1.0f, width, 1.0f, color);
    if (result.code != CORE_OK) return result;
    result = push_screen_rect(frame, x, y, 1.0f, height, color);
    if (result.code != CORE_OK) return result;
    return push_screen_rect(frame, x + width - 1.0f, y, 1.0f, height, color);
}

static CoreResult push_screen_ring(KitRenderFrame *frame, float x, float y, float radius,
    float thickness, KitRenderColor color) {
    const uint32_t segments = 16u;
    uint32_t segment;
    for (segment = 0u; segment < segments; ++segment) {
        const double a = 2.0 * M_PI * (double)segment / (double)segments;
        const double b = 2.0 * M_PI * (double)(segment + 1u) / (double)segments;
        KitRenderLineCommand line = {{x + cosf((float)a) * radius, y + sinf((float)a) * radius},
            {x + cosf((float)b) * radius, y + sinf((float)b) * radius}, thickness, color,
            kit_render_identity_transform()};
        CoreResult result = kit_render_push_line(frame, &line);
        if (result.code != CORE_OK) return result;
    }
    return core_result_ok();
}

static CoreResult push_world_ring(KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot, const CorePaneLeafRect *pane,
    CoreViewport3DVec3d center, double radius, float thickness, KitRenderColor color) {
    const uint32_t segments = 16u;
    uint32_t segment;
    for (segment = 0u; segment < segments; ++segment) {
        const double a = 2.0 * M_PI * (double)segment / (double)segments;
        const double b = 2.0 * M_PI * (double)(segment + 1u) / (double)segments;
        CoreResult result = push_world_line(frame, snapshot, pane,
            (CoreViewport3DVec3d){center.x + cos(a) * radius, center.y + sin(a) * radius, 0.0},
            (CoreViewport3DVec3d){center.x + cos(b) * radius, center.y + sin(b) * radius, 0.0},
            thickness, color);
        if (result.code != CORE_OK) return result;
    }
    return core_result_ok();
}

static CoreResult push_world_oriented_box(KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot, const CorePaneLeafRect *pane,
    const ConnectedMechanicsVisualDescriptor *descriptor, KitRenderColor color) {
    CoreViewport3DVec3d corners[4];
    const double c = cos(descriptor->angle_rad);
    const double s = sin(descriptor->angle_rad);
    const double half_width = descriptor->point_b.x;
    const double half_height = descriptor->point_b.y;
    uint32_t index;
    for (index = 0u; index < 4u; ++index) {
        const double local_x = (index == 0u || index == 3u) ? -half_width : half_width;
        const double local_y = index < 2u ? -half_height : half_height;
        corners[index] = (CoreViewport3DVec3d){descriptor->point_a.x + local_x * c - local_y * s,
            descriptor->point_a.y + local_x * s + local_y * c, 0.0};
    }
    for (index = 0u; index < 4u; ++index) {
        CoreResult result = push_world_stroked_line(frame, snapshot, pane, corners[index],
            corners[(index + 1u) % 4u], descriptor->thickness, color);
        if (result.code != CORE_OK) return result;
    }
    return push_world_line(frame, snapshot, pane, descriptor->point_a,
        (CoreViewport3DVec3d){descriptor->point_a.x + c * half_width,
            descriptor->point_a.y + s * half_width, 0.0}, descriptor->thickness, color);
}

static CoreResult lower_rigid_pivot(KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot, const CorePaneLeafRect *pane,
    const ConnectedMechanicsVisualDescriptor *descriptor,
    const ConnectedMechanicsMechanicsVisualStyle *support) {
    double x, y, depth;
    CoreResult result;
    if (!connected_mechanics_sim_viewport_project(&snapshot->viewport.camera, descriptor->point_a,
            pane->rect.x + pane->rect.width * 0.5, pane->rect.y + pane->rect.height * 0.52,
            &x, &y, &depth)) return (CoreResult){CORE_ERR_INVALID_ARG, "rigid pivot projection"};
    (void)depth;
    result = push_screen_rect(frame, (float)x - 23.0f, (float)y - 20.0f, 46.0f, 2.0f, support->outline);
    if (result.code == CORE_OK) result = push_screen_rect(frame, (float)x - 1.0f, (float)y - 18.0f, 2.0f, 14.0f, support->outline);
    if (result.code == CORE_OK) result = push_screen_ring(frame, (float)x, (float)y, 8.0f, 2.0f, support->outline);
    if (result.code == CORE_OK) result = push_screen_rect(frame, (float)x - 3.5f, (float)y - 3.5f, 7.0f, 7.0f, support->primary);
    return result;
}

static CoreResult lower_spring(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    const ConnectedMechanicsVisualDescriptor *descriptor) {
    const ConnectedMechanicsMechanicsVisualStyle *style =
        connected_mechanics_sim_mechanics_visual_style(
            CONNECTED_MECHANICS_MECHANICS_STYLE_SPRING_DEFAULT);
    ConnectedMechanicsSpringGeometry geometry;
    uint32_t index;
    CoreResult result;
    if (style == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "spring visual style"};
    }
    result = connected_mechanics_sim_spring_geometry_build(
        &geometry, descriptor->point_a, descriptor->point_b, style);
    if (result.code != CORE_OK) return result;
    for (index = 0u; index < geometry.segment_count; ++index) {
        /* A spring is a single thin wire. Outlining every short sampled arc
           segment asks Vulkan to expand overlapping thick strokes and can
           create a false centerline or tail. */
        result = push_world_line(
            frame, snapshot, pane, geometry.segments[index].point_a,
            geometry.segments[index].point_b, descriptor->thickness,
            descriptor->color);
        if (result.code != CORE_OK) return result;
    }
    return core_result_ok();
}

CoreResult connected_mechanics_sim_mechanics_visual_lower_dynamic(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    const ConnectedMechanicsMechanicsVisualFrame *visual_frame) {
    size_t index;
    const ConnectedMechanicsMechanicsVisualStyle *support =
        connected_mechanics_sim_mechanics_visual_style(
            CONNECTED_MECHANICS_MECHANICS_STYLE_SUPPORT_FIXED);
    const ConnectedMechanicsMechanicsVisualStyle *mass =
        connected_mechanics_sim_mechanics_visual_style(
            CONNECTED_MECHANICS_MECHANICS_STYLE_MASS_DEFAULT);
    if (frame == NULL || snapshot == NULL || pane == NULL || visual_frame == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "mechanics visual lower arguments"};
    }
    if (support == NULL || mass == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "mechanics visual style catalog"};
    }
    for (index = 0u; index < visual_frame->descriptor_count; ++index) {
        const ConnectedMechanicsVisualDescriptor *descriptor =
            &visual_frame->descriptors[index];
        CoreResult result;
        if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_STATIC_BOX ||
            descriptor->kind == CONNECTED_MECHANICS_VISUAL_STATIC_CIRCLE) {
            double left_x, top_y, right_x, bottom_y, depth;
            CoreViewport3DVec3d corner_a = descriptor->point_a;
            CoreViewport3DVec3d corner_b = descriptor->point_b;
            if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_STATIC_CIRCLE) {
                corner_a.x = descriptor->point_a.x + descriptor->radius;
                corner_a.y = descriptor->point_a.y + descriptor->radius;
                corner_b.x = descriptor->point_a.x - descriptor->radius;
                corner_b.y = descriptor->point_a.y - descriptor->radius;
            }
            if (!connected_mechanics_sim_viewport_project(&snapshot->viewport.camera, corner_a,
                    pane->rect.x + pane->rect.width * 0.5, pane->rect.y + pane->rect.height * 0.52,
                    &left_x, &top_y, &depth) ||
                !connected_mechanics_sim_viewport_project(&snapshot->viewport.camera, corner_b,
                    pane->rect.x + pane->rect.width * 0.5, pane->rect.y + pane->rect.height * 0.52,
                    &right_x, &bottom_y, &depth)) {
                return (CoreResult){CORE_ERR_INVALID_ARG, "static collider projection failed"};
            }
            {
                float x = (float)fmin(left_x, right_x);
                float y = (float)fmin(top_y, bottom_y);
                float width = (float)fabs(right_x - left_x);
                float height = (float)fabs(bottom_y - top_y);
                result = descriptor->kind == CONNECTED_MECHANICS_VISUAL_STATIC_CIRCLE
                    ? push_screen_ring(frame, x + width * 0.5f, y + height * 0.5f,
                        fminf(width, height) * 0.5f, descriptor->thickness, descriptor->color)
                    : push_screen_border(frame, x, y, width, height, descriptor->color);
            }
        } else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_NODE) {
            double x, y, depth;
            const ConnectedMechanicsDynamicNode *node;
            if (!connected_mechanics_sim_viewport_project(
                    &snapshot->viewport.camera, descriptor->point_a,
                    pane->rect.x + pane->rect.width * 0.5,
                    pane->rect.y + pane->rect.height * 0.52, &x, &y, &depth)) {
                return (CoreResult){CORE_ERR_INVALID_ARG, "dynamic node projection failed"};
            }
            (void)depth;
            node = &snapshot->dynamic_assembly.nodes[descriptor->source_index];
            if (node->fixed || node_has_pin_attachment(snapshot, descriptor->source_index)) {
                /* A fixed or attachment-held anchor is a ceiling bracket, not a movable body. */
                result = push_screen_rect(frame, (float)x - 23.0f, (float)y - 20.0f,
                                          46.0f, 2.0f, support->outline);
                if (result.code == CORE_OK) {
                    result = push_screen_rect(frame, (float)x - 1.0f, (float)y - 18.0f,
                                              2.0f, 14.0f, support->outline);
                }
                if (result.code == CORE_OK) {
                    result = push_screen_rect(frame, (float)x - 6.0f, (float)y - 6.0f,
                                              12.0f, 12.0f, support->outline);
                }
                if (result.code == CORE_OK) {
                    result = push_screen_rect(frame, (float)x - 3.5f, (float)y - 3.5f,
                                              7.0f, 7.0f, support->primary);
                }
                if (result.code == CORE_OK) {
                    result = push_screen_rect(frame, (float)x - 16.0f, (float)y - 25.0f,
                                              2.0f, 5.0f, support->outline);
                }
                if (result.code == CORE_OK) {
                    result = push_screen_rect(frame, (float)x - 5.0f, (float)y - 25.0f,
                                              2.0f, 5.0f, support->outline);
                }
                if (result.code == CORE_OK) {
                    result = push_screen_rect(frame, (float)x + 6.0f, (float)y - 25.0f,
                                              2.0f, 5.0f, support->outline);
                }
            } else {
                result = snapshot->mixed_contact_mode ? push_world_ring(frame,snapshot,pane,descriptor->point_a,
                    (float)snapshot->dynamic_assembly.particle_contact_radius_m,mass->line_thickness,mass->outline) :
                    push_screen_ring(frame, (float)x, (float)y, descriptor->radius,mass->line_thickness, mass->outline);
                if (result.code == CORE_OK) {
                    result = push_screen_rect(
                        frame, (float)x - 3.0f, (float)y - 3.0f, 6.0f, 6.0f,
                        mass->accent);
                }
                if (result.code == CORE_OK &&
                    descriptor->source_index == snapshot->dynamic_selected_node_index) {
                    result = push_screen_ring(frame, (float)x, (float)y, descriptor->radius + 3.0f,
                        2.0f, (KitRenderColor){167u, 139u, 250u, 255u});
                } else if (result.code == CORE_OK &&
                    snapshot->dynamic_hover.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_NODE &&
                    snapshot->dynamic_hover.index == descriptor->source_index) {
                    result = push_screen_ring(frame, (float)x, (float)y, descriptor->radius + 3.0f,
                        2.0f, (KitRenderColor){103u, 232u, 255u, 255u});
                }
            }
        } else if(descriptor->kind==CONNECTED_MECHANICS_VISUAL_BOUNDARY_CAPSULE) {
            double dx=descriptor->point_b.x-descriptor->point_a.x,dy=descriptor->point_b.y-descriptor->point_a.y,length=hypot(dx,dy);
            double nx=length>1e-12 ? -dy/length*descriptor->radius : 0,ny=length>1e-12 ? dx/length*descriptor->radius : descriptor->radius;
            result=push_world_line(frame,snapshot,pane,(CoreViewport3DVec3d){descriptor->point_a.x+nx,descriptor->point_a.y+ny,0},(CoreViewport3DVec3d){descriptor->point_b.x+nx,descriptor->point_b.y+ny,0},descriptor->thickness,descriptor->color);
            if(result.code==CORE_OK)result=push_world_line(frame,snapshot,pane,(CoreViewport3DVec3d){descriptor->point_a.x-nx,descriptor->point_a.y-ny,0},(CoreViewport3DVec3d){descriptor->point_b.x-nx,descriptor->point_b.y-ny,0},descriptor->thickness,descriptor->color);
            if(result.code==CORE_OK)result=push_world_ring(frame,snapshot,pane,descriptor->point_a,descriptor->radius,descriptor->thickness,descriptor->color);
            if(result.code==CORE_OK)result=push_world_ring(frame,snapshot,pane,descriptor->point_b,descriptor->radius,descriptor->thickness,descriptor->color);
        } else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_RIGID_CIRCLE) {
            const bool selected = descriptor->source_index == snapshot->dynamic_selected_node_index;
            const bool hovered = snapshot->dynamic_hover.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_NODE &&
                snapshot->dynamic_hover.index == descriptor->source_index;
            result = push_world_ring(frame, snapshot, pane, descriptor->point_a, descriptor->radius,
                descriptor->thickness, descriptor->color);
            if (result.code == CORE_OK) result = push_world_line(frame, snapshot, pane, descriptor->point_a,
                (CoreViewport3DVec3d){descriptor->point_a.x + cos(descriptor->angle_rad) * descriptor->radius,
                    descriptor->point_a.y + sin(descriptor->angle_rad) * descriptor->radius, 0.0},
                descriptor->thickness, descriptor->color);
            if (result.code == CORE_OK && (selected || hovered)) result = push_world_ring(frame, snapshot, pane,
                descriptor->point_a, descriptor->radius + 0.018, 2.0f,
                selected ? (KitRenderColor){167u, 139u, 250u, 255u} : (KitRenderColor){103u, 232u, 255u, 255u});
        } else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_RIGID_BOX) {
            result = push_world_oriented_box(frame, snapshot, pane, descriptor, descriptor->color);
        } else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_RIGID_PIVOT) {
            result = lower_rigid_pivot(frame, snapshot, pane, descriptor, support);
        } else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_PULLEY_WHEEL) {
            const double spoke_radius = descriptor->radius * 0.70;
            uint32_t spoke;
            result = push_world_ring(frame, snapshot, pane, descriptor->point_a, descriptor->radius,
                descriptor->thickness, descriptor->color);
            if (result.code == CORE_OK) result = push_world_ring(frame, snapshot, pane, descriptor->point_a,
                descriptor->radius * 0.24, descriptor->thickness, descriptor->color);
            for (spoke = 0u; result.code == CORE_OK && spoke < 4u; ++spoke) {
                const double angle = M_PI * 0.5 * (double)spoke;
                result = push_world_line(frame, snapshot, pane, descriptor->point_a,
                    (CoreViewport3DVec3d){descriptor->point_a.x + cos(angle) * spoke_radius,
                        descriptor->point_a.y + sin(angle) * spoke_radius, 0.0}, descriptor->thickness, descriptor->color);
            }
        } else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_PULLEY_SPAN) {
            result = push_world_stroked_line(frame, snapshot, pane, descriptor->point_a,
                descriptor->point_b, descriptor->thickness, descriptor->color);
        } else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_SPRING_DAMPER) {
            result = lower_spring(frame, snapshot, pane, descriptor);
        } else if (descriptor->kind == CONNECTED_MECHANICS_VISUAL_STRAND_SEGMENT ||
                   descriptor->kind == CONNECTED_MECHANICS_VISUAL_CLOTH_EDGE) {
            result = push_world_stroked_line(frame, snapshot, pane, descriptor->point_a,
                                             descriptor->point_b, descriptor->thickness,
                                             descriptor->color);
        } else {
            double dx = descriptor->point_b.x - descriptor->point_a.x;
            double dy = descriptor->point_b.y - descriptor->point_a.y;
            double length = sqrt(dx * dx + dy * dy);
            result = push_world_stroked_line(frame, snapshot, pane, descriptor->point_a,
                                             descriptor->point_b, descriptor->thickness,
                                             descriptor->color);
            if (result.code == CORE_OK && length > 1e-9) {
                double nx = -dy / length * 0.07;
                double ny = dx / length * 0.07;
                double back_x = descriptor->point_b.x - dx / length * 0.11;
                double back_y = descriptor->point_b.y - dy / length * 0.11;
                result = push_world_stroked_line(
                    frame, snapshot, pane,
                    (CoreViewport3DVec3d){back_x + nx, back_y + ny, 0.0},
                    descriptor->point_b, descriptor->thickness, descriptor->color);
                if (result.code == CORE_OK) {
                    result = push_world_stroked_line(
                        frame, snapshot, pane,
                        (CoreViewport3DVec3d){back_x - nx, back_y - ny, 0.0},
                        descriptor->point_b, descriptor->thickness, descriptor->color);
                }
            }
        }
        if (result.code != CORE_OK) return result;
    }
    return core_result_ok();
}
