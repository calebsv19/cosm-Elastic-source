#include "connected_mechanics_sim/render/render_pipeline.h"

#include "connected_mechanics_sim/workspace/workspace_property_editor.h"

#include <stdio.h>

static char *store_text(
    ConnectedMechanicsRenderPipelineState *pipeline,
    const char *text) {
    char *slot;
    if (pipeline == NULL || text == NULL ||
        pipeline->frame_text_count >= CONNECTED_MECHANICS_WORKSPACE_TEXT_CAPACITY) return NULL;
    slot = pipeline->frame_text[pipeline->frame_text_count++];
    (void)snprintf(slot, CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH, "%s", text);
    return slot;
}

CoreResult connected_mechanics_sim_render_spring_property_inspector(
    ConnectedMechanicsRenderPipelineState *pipeline,
    KitRenderFrame *frame,
    const CorePaneLeafRect *pane) {
    const ConnectedMechanicsFrameSnapshot *snapshot;
    ConnectedMechanicsSpringProperty property;
    if (pipeline == NULL || frame == NULL || pane == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "invalid spring property inspector"};
    }
    snapshot = &pipeline->snapshot;
    if (!snapshot->dynamic_published || !snapshot->dynamic_edit_mode ||
        snapshot->dynamic_selected_connector_index >= snapshot->dynamic_assembly.connector_count) {
        return core_result_ok();
    }
    for (property = CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH;
         property < CONNECTED_MECHANICS_SPRING_PROPERTY_COUNT;
         property = (ConnectedMechanicsSpringProperty)(property + 1)) {
        ConnectedMechanicsSpringPropertyCandidate candidate;
        KitUiWidgetState state = KIT_UI_STATE_NORMAL;
        KitRenderRect label_bounds;
        char label[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
        char *text;
        float value_01;
        CoreResult result;
        const ConnectedMechanicsSpringDamper *connector =
            &snapshot->dynamic_assembly.connectors[snapshot->dynamic_selected_connector_index];
        if (!connected_mechanics_sim_workspace_spring_property_candidate(pane, property, &candidate) ||
            !connected_mechanics_sim_workspace_spring_property_value_01(
                &snapshot->dynamic_assembly,
                snapshot->dynamic_selected_connector_index,
                property,
                &value_01)) {
            return (CoreResult){CORE_ERR_INVALID_ARG, "invalid spring property state"};
        }
        if (snapshot->dynamic_dragged_spring_property == property) {
            state = KIT_UI_STATE_ACTIVE;
        } else if (snapshot->dynamic_hovered_spring_property == property) {
            state = KIT_UI_STATE_HOVERED;
        }
        switch (property) {
            case CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH:
                (void)snprintf(label, sizeof(label), "Rest length: %.2f m", connector->rest_length_m);
                break;
            case CONNECTED_MECHANICS_SPRING_PROPERTY_STIFFNESS:
                (void)snprintf(label, sizeof(label), "Stiffness: %.1f N/m", connector->stiffness_n_per_m);
                break;
            case CONNECTED_MECHANICS_SPRING_PROPERTY_DAMPING:
                (void)snprintf(label, sizeof(label), "Damping: %.1f N s/m", connector->damping_n_s_per_m);
                break;
            default:
                return (CoreResult){CORE_ERR_INVALID_ARG, "unknown spring property"};
        }
        label_bounds = candidate.bounds;
        label_bounds.y -= 18.0f;
        label_bounds.height = 16.0f;
        text = store_text(pipeline, label);
        if (text == NULL) {
            return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "spring inspector text capacity"};
        }
        result = kit_ui_draw_label(
            &pipeline->derive_ui,
            frame,
            label_bounds,
            text,
            CORE_THEME_COLOR_TEXT_MUTED);
        if (result.code != CORE_OK) return result;
        result = kit_ui_draw_slider(
            &pipeline->derive_ui,
            frame,
            candidate.bounds,
            value_01,
            state);
        if (result.code != CORE_OK) return result;
    }
    return core_result_ok();
}

static CoreResult rigid_label(ConnectedMechanicsRenderPipelineState *pipeline,
    KitRenderFrame *frame, KitRenderRect bounds, const char *value) {
    char *text = store_text(pipeline, value);
    if (text == NULL) return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "rigid inspector text capacity"};
    return kit_ui_draw_label(&pipeline->derive_ui, frame, bounds, text, CORE_THEME_COLOR_TEXT_MUTED);
}

static CoreResult rigid_slider(ConnectedMechanicsRenderPipelineState *pipeline,
    KitRenderFrame *frame, const CorePaneLeafRect *pane, float y, double value,
    double minimum, double maximum, const char *label) {
    KitRenderRect bounds = {pane->rect.x + 18.0f, pane->rect.y + y, pane->rect.width - 36.0f, 18.0f};
    KitRenderRect label_bounds = bounds;
    char text[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    float normalized = (float)((value - minimum) / (maximum - minimum));
    if (normalized < 0.0f) normalized = 0.0f;
    if (normalized > 1.0f) normalized = 1.0f;
    label_bounds.y -= 16.0f; label_bounds.height = 14.0f;
    (void)snprintf(text, sizeof(text), "%s: %.3g", label, value);
    { CoreResult result = rigid_label(pipeline, frame, label_bounds, text); if (result.code != CORE_OK) return result; }
    return kit_ui_draw_slider(&pipeline->derive_ui, frame, bounds, normalized, KIT_UI_STATE_NORMAL);
}

CoreResult connected_mechanics_sim_render_rigid_property_inspector(
    ConnectedMechanicsRenderPipelineState *pipeline, KitRenderFrame *frame,
    const CorePaneLeafRect *pane) {
    const ConnectedMechanicsFrameSnapshot *snapshot;
    uint32_t index;
    float row_y;
    char text[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    if (pipeline == NULL || frame == NULL || pane == NULL) return (CoreResult){CORE_ERR_INVALID_ARG, "invalid rigid property inspector"};
    snapshot = &pipeline->snapshot;
    if (!snapshot->rigid_published || !snapshot->rigid_edit_mode) return core_result_ok();
    row_y = 210.0f;
    for (index = 0u; index < snapshot->rigid_world.body_count; ++index) {
        KitRenderRect bounds = {pane->rect.x + 18.0f, pane->rect.y + row_y, pane->rect.width - 36.0f, 18.0f};
        const ConnectedMechanicsRigidBodyDefinition *body = &snapshot->rigid_world.bodies[index];
        (void)snprintf(text, sizeof(text), "%s%s", index == snapshot->rigid_selected_body_index ? "Body · " : "Body   ", body->id);
        { CoreResult result = rigid_label(pipeline, frame, bounds, text); if (result.code != CORE_OK) return result; }
        row_y += 22.0f;
    }
    if (snapshot->rigid_selected_body_index < snapshot->rigid_world.body_count) {
        const ConnectedMechanicsRigidBodyDefinition *body = &snapshot->rigid_world.bodies[snapshot->rigid_selected_body_index];
        (void)snprintf(text, sizeof(text), "Shape: %s (click to toggle)", body->shape.kind == CORE_COLLISION2D_SHAPE_CIRCLE ? "circle" : "box");
        { KitRenderRect bounds = {pane->rect.x + 18.0f, pane->rect.y + row_y + 8.0f, pane->rect.width - 36.0f, 18.0f}; CoreResult result = rigid_label(pipeline, frame, bounds, text); if (result.code != CORE_OK) return result; }
        (void)snprintf(text, sizeof(text), "Mode: %s (click to cycle)", body->mode == CONNECTED_MECHANICS_RIGID_BODY_STATIC ? "static" : body->mode == CONNECTED_MECHANICS_RIGID_BODY_KINEMATIC ? "kinematic" : "dynamic");
        { KitRenderRect bounds = {pane->rect.x + 18.0f, pane->rect.y + row_y + 34.0f, pane->rect.width - 36.0f, 18.0f}; CoreResult result = rigid_label(pipeline, frame, bounds, text); if (result.code != CORE_OK) return result; }
        { CoreResult result = rigid_slider(pipeline, frame, pane, row_y + 64.0f, body->mass_kg, 0.10, 5.0, "Mass kg"); if (result.code != CORE_OK) return result; }
        { CoreResult result = rigid_slider(pipeline, frame, pane, row_y + 94.0f, body->torque_nm, -2.0, 2.0, "Torque Nm"); if (result.code != CORE_OK) return result; }
        { CoreResult result = rigid_slider(pipeline, frame, pane, row_y + 124.0f, body->angle_rad, -3.141592653589793, 3.141592653589793, "Angle rad"); if (result.code != CORE_OK) return result; }
    }
    row_y = 400.0f;
    for (index = 0u; index < snapshot->rigid_world.joint_count; ++index) {
        KitRenderRect bounds = {pane->rect.x + 18.0f, pane->rect.y + row_y, pane->rect.width - 36.0f, 18.0f};
        const ConnectedMechanicsRigidJointDefinition *joint = &snapshot->rigid_world.joints[index];
        (void)snprintf(text, sizeof(text), "%s%s", index == snapshot->rigid_selected_joint_index ? "Joint · " : "Joint   ", joint->id);
        { CoreResult result = rigid_label(pipeline, frame, bounds, text); if (result.code != CORE_OK) return result; }
        row_y += 22.0f;
    }
    if (snapshot->rigid_selected_joint_index < snapshot->rigid_world.joint_count) {
        const ConnectedMechanicsRigidJointDefinition *joint = &snapshot->rigid_world.joints[snapshot->rigid_selected_joint_index];
        if (joint->kind == CONNECTED_MECHANICS_RIGID_JOINT_HINGE) {
            { CoreResult result = rigid_slider(pipeline, frame, pane, row_y + 8.0f, joint->anchor_x_m, -1.5, 1.5, "Hinge anchor x"); if (result.code != CORE_OK) return result; }
            return rigid_slider(pipeline, frame, pane, row_y + 38.0f, joint->anchor_y_m, -0.5, 2.0, "Hinge anchor y");
        }
        { CoreResult result = rigid_slider(pipeline, frame, pane, row_y + 8.0f, joint->target_length_m, 0.10, 3.0, "Rope length m"); if (result.code != CORE_OK) return result; }
        if (joint->kind == CONNECTED_MECHANICS_RIGID_JOINT_PULLEY) return rigid_slider(pipeline, frame, pane, row_y + 38.0f, joint->pulley_radius_m, 0.01, 0.50, "Pulley radius m");
    }
    return core_result_ok();
}

CoreResult connected_mechanics_sim_render_composable_scene_inspector(
    ConnectedMechanicsRenderPipelineState *pipeline, KitRenderFrame *frame,
    KitRenderRect content, float bottom) {
    const ConnectedMechanicsMixedSceneReadback *readback;
    char value[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    if (pipeline == NULL || frame == NULL) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "invalid composable scene inspector"};
    }
    readback = &pipeline->snapshot.mixed_scene_readback;
    if (!readback->source_present) return core_result_ok();
#define K16_READBACK_ROW(format, ...) \
    do { \
        (void)snprintf(value, sizeof(value), format, __VA_ARGS__); \
        CoreResult result = connected_mechanics_sim_render_inspector_row( \
            pipeline, frame, &content, bottom, value); \
        if (result.code != CORE_OK) return result; \
    } while (0)
    K16_READBACK_ROW("K16 source: %s", readback->candidate ? "CANDIDATE · paused" :
        readback->compiled_current ? "VALID · current" : readback->source_valid ? "VALID · stale" : "INVALID");
    K16_READBACK_ROW("Graph: %zu/%zu points · %zu generated links", readback->point_count,
        readback->point_capacity, readback->generated_connection_count);
    K16_READBACK_ROW("Families: stretch %zu · shear %zu · bend %zu", readback->stretch_count,
        readback->shear_count, readback->bend_count);
    K16_READBACK_ROW("Attachments: %zu · area %zu · constraints %zu/%zu", readback->attachment_count,
        readback->area_count, readback->stretch_count + readback->shear_count +
        readback->bend_count + readback->area_count + readback->attachment_count,
        readback->constraint_capacity);
    K16_READBACK_ROW("Provenance: %s", readback->derived_from_preset_id[0] != '\0'
        ? readback->derived_from_preset_id : "project-authored");
    K16_READBACK_ROW("Digest: %016llx", (unsigned long long)readback->source_digest);
#undef K16_READBACK_ROW
    return core_result_ok();
}
