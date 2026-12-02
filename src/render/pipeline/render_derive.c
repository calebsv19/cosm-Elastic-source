#include "connected_mechanics_sim/live3d/live3d.h"
#include "connected_mechanics_sim/workspace/workspace_preset_rows.h"
#include "connected_mechanics_sim/world2d/world2d_presets.h"
#include "connected_mechanics_sim/render/render_pipeline.h"

#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/ui/workspace_visual.h"
#include "connected_mechanics_sim/viewport/viewport.h"

#include <math.h>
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

char *connected_mechanics_sim_render_store_frame_text(
    ConnectedMechanicsRenderPipelineState *pipeline,
    const char *text) {
    char *slot;
    if (pipeline->frame_text_count >= CONNECTED_MECHANICS_WORKSPACE_TEXT_CAPACITY) {
        return NULL;
    }
    slot = pipeline->frame_text[pipeline->frame_text_count++];
    (void)snprintf(slot, CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH, "%s", text);
    return slot;
}

static char *store_text(
    ConnectedMechanicsRenderPipelineState *pipeline,
    const char *text) {
    return connected_mechanics_sim_render_store_frame_text(pipeline, text);
}

static void record_derive_result(
    ConnectedMechanicsRenderPipelineState *pipeline,
    CoreResult result) {
    if (pipeline == NULL) return;
    pipeline->diagnostics.last_derive_code = result.code;
    (void)snprintf(
        pipeline->diagnostics.last_derive_message,
        sizeof(pipeline->diagnostics.last_derive_message),
        "%s",
        result.message == NULL ? "render derivation failed" : result.message);
}

static const ConnectedMechanicsMember *first_member_for_experiment(
    const ConnectedMechanicsModel *model,
    const char *experiment_id) {
    size_t index;
    for (index = 0u; index < model->member_count; ++index) {
        if (strcmp(model->members[index].experiment_id, experiment_id) == 0) {
            return &model->members[index];
        }
    }
    return NULL;
}

static const ConnectedMechanicsMaterial *material_for_id(
    const ConnectedMechanicsModel *model,
    const char *id) {
    size_t index;
    for (index = 0u; index < model->material_count; ++index) {
        if (strcmp(model->materials[index].id, id) == 0) {
            return &model->materials[index];
        }
    }
    return NULL;
}

static const ConnectedMechanicsSection *section_for_id(
    const ConnectedMechanicsModel *model,
    const char *id) {
    size_t index;
    for (index = 0u; index < model->section_count; ++index) {
        if (strcmp(model->sections[index].id, id) == 0) {
            return &model->sections[index];
        }
    }
    return NULL;
}

static CoreResult derive_content(
    ConnectedMechanicsRenderPipelineState *pipeline,
    KitRenderFrame *frame,
    const CorePaneLeafRect *pane) {
    const ConnectedMechanicsFrameSnapshot *snapshot = &pipeline->snapshot;
    KitRenderRect content;
    char dynamic[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    char *text;
    if (pane->id == CONNECTED_MECHANICS_PANE_TOP) return cms_render_toolbar(pipeline, frame, pane);
    if (pane->id == CONNECTED_MECHANICS_PANE_BOTTOM) return cms_render_status(pipeline, frame, pane);
    content = (KitRenderRect){
        pane->rect.x + 12.0f,
        pane->rect.y + snapshot->pane_style.header_height + 10.0f,
        pane->rect.width - 24.0f,
        24.0f
    };
    if(pane->id == CONNECTED_MECHANICS_PANE_RIGHT && snapshot->live3d.active)return cms_live3d_render_inspector(pipeline,frame,pane);
    if(pane->id == CONNECTED_MECHANICS_PANE_RIGHT && snapshot->world2d.active)return cms_world2d_render_inspector(pipeline,frame,&content,pane->rect.y+pane->rect.height-8);
    if(pane->id == CONNECTED_MECHANICS_PANE_RIGHT && snapshot->experiment_visible)return cms_render_experiment(pipeline,frame,pane);
    if (pane->id == CONNECTED_MECHANICS_PANE_CENTER) {
        if (pane->rect.width < 360.0f) return core_result_ok();
        text = store_text(
            pipeline,
            snapshot->live3d.active ? "Live 3D · freshly solved accepted state" : snapshot->world2d.active ? "Multi-object world 2D · accepted geometry" : snapshot->cloth3d_active ? "Surface cloth 3D · edges and current normals" : snapshot->scalable_cloth_active ? "Scalable Cloth · inspect 2D" :
            snapshot->coupled ? "Deformable + rigid body · inspect 2D" : snapshot->rigid_published ? "Rigid 2D · inspect 2D" : snapshot->dynamic_published
                ? snapshot->dynamic_edit_mode
                    ? "Dynamic Assembly · EDIT DRAFT"
                    : "Dynamic Assembly · inspect 2D"
                : snapshot->mechanics_published
                ? "Four Beams, One Load · linear 2D analysis"
                : "Four Beams, One Load · awaiting static analysis");
    } else if (pane->id == CONNECTED_MECHANICS_PANE_LEFT) {
        text = store_text(pipeline, snapshot->live3d.active ? "Live 3D · choose initial state" : snapshot->world2d.active ? "Multi-object world · accepted state" : snapshot->cloth3d_active ? "Physical cloth · 3D source" : snapshot->scalable_cloth_active
            ? "Advanced systems · source-backed" : snapshot->coupled ? "Coupled 2D · contact / attachment" : snapshot->rigid_published
            ? "Rigid assembly · shared primitives" : snapshot->dynamic_published
            ? "Dynamic assembly · gravity + damping"
            : "Four variants · one common centre load");
    } else if (pane->id == CONNECTED_MECHANICS_PANE_RIGHT) {
        text = store_text(pipeline, snapshot->cloth3d_active ? "Physical cloth · 3D source" : snapshot->scalable_cloth_active
            ? "Scalable cloth readback" : snapshot->coupled ? "Coupled mechanics readback" : snapshot->rigid_published
            ? "Live rigid-body state" : snapshot->dynamic_published
            ? "Live connection state" : "Comparison results");
    } else {
        (void)snprintf(
            dynamic,
            sizeof(dynamic),
            snapshot->world2d.active ? "%.100s | %s" : "%.32s | Open: Cmd+O | Save As: Cmd+Shift+S | X: Experiments | %s",
            snapshot->command_message,
            connected_mechanics_sim_command_run_state_name(snapshot->run_state));
        text = store_text(pipeline, dynamic);
        content.y = pane->rect.y + (pane->rect.height * 0.5f) - 7.0f;
    }
    if (text == NULL) {
        return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "frame text capacity"};
    }
    {
        KitUiContext measured = pipeline->derive_ui;
        if (pipeline->vulkan_attached) measured.render_ctx = &pipeline->vulkan_context;
        CoreFontTextSizeTier tier = CORE_FONT_TEXT_SIZE_BASIC;
        KitUiTextFitResult fit;
        char fitted[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
        CoreResult fitted_result = kit_ui_fit_text_to_rect(&measured, text, CORE_FONT_ROLE_UI_REGULAR,
            &tier, 1u, content.width, content.height, fitted, sizeof(fitted), &fit);
        if (fitted_result.code != CORE_OK) return fitted_result;
        text = store_text(pipeline, fitted);
        if (!text) return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"pane caption"};
        CoreResult result = kit_ui_draw_label(
        &pipeline->derive_ui,
        frame,
        content,
        text,
        CORE_THEME_COLOR_TEXT_MUTED);
        if (result.code != CORE_OK ||
            pane->id == CONNECTED_MECHANICS_PANE_CENTER ||
            pane->id == CONNECTED_MECHANICS_PANE_BOTTOM) {
            return result;
        }
    }
    content.y += 28.0f;
    if (pane->id == CONNECTED_MECHANICS_PANE_RIGHT && !snapshot->dynamic_edit_mode && !snapshot->rigid_edit_mode) {
        CoreResult common = connected_mechanics_sim_render_session_inspector(pipeline, frame, &content,
            pane->rect.y + pane->rect.height - 8.0f);
        if (common.code != CORE_OK) return common;
    }
    if (pane->id == CONNECTED_MECHANICS_PANE_RIGHT && snapshot->dynamic_published &&
        !snapshot->dynamic_edit_mode && !snapshot->rigid_edit_mode && !snapshot->scalable_cloth_active) {
        const ConnectedMechanicsMechanicsPreset *preset = connected_mechanics_sim_mechanics_preset_find(snapshot->dynamic_assembly.fixture_id);
        if (preset) {
            CoreResult purpose = connected_mechanics_sim_render_inspector_row(pipeline, frame, &content, pane->rect.y + pane->rect.height - 8.0f, preset->label);
            if (purpose.code != CORE_OK) return purpose;
            purpose = connected_mechanics_sim_render_inspector_row(pipeline, frame, &content, pane->rect.y + pane->rect.height - 8.0f, preset->summary);
            if (purpose.code != CORE_OK) return purpose;
        }
    }
    /* An immutable composable candidate owns the Inspector until Apply or
     * Revert. Do not show unrelated accepted spring draft controls beneath it. */
    if (pane->id == CONNECTED_MECHANICS_PANE_RIGHT &&
        snapshot->mixed_scene_readback.source_present &&
        snapshot->mixed_scene_readback.candidate) {
        return connected_mechanics_sim_render_composable_scene_inspector(
            pipeline, frame, content, pane->rect.y + pane->rect.height - 8.0f);
    }
    if(pane->id==CONNECTED_MECHANICS_PANE_RIGHT && snapshot->cloth3d_active) {
        return cms_c3_render_inspector(pipeline,frame,&content,pane->rect.y+pane->rect.height-8);
    }
    if (pane->id == CONNECTED_MECHANICS_PANE_RIGHT && snapshot->scalable_cloth_active) {
        return connected_mechanics_sim_render_cloth_inspector(pipeline, frame, snapshot, content, pane->rect.y + pane->rect.height - 8.0f);
    }
    if (pane->id == CONNECTED_MECHANICS_PANE_RIGHT && snapshot->dynamic_edit_mode && snapshot->coupled)
        return connected_mechanics_sim_render_mixed_editor(pipeline,frame,snapshot,pane);
    if (pane->id == CONNECTED_MECHANICS_PANE_RIGHT && snapshot->dynamic_edit_mode &&
        !snapshot->rigid_published && connected_mechanics_sim_render_has_deformable_readback(&snapshot->dynamic_assembly))
        return connected_mechanics_sim_render_deformable_editor(pipeline,frame,snapshot,pane);
    if (pane->id == CONNECTED_MECHANICS_PANE_RIGHT && snapshot->dynamic_published &&
        (!snapshot->rigid_published || snapshot->coupled) && !snapshot->dynamic_edit_mode &&
        (snapshot->coupled || connected_mechanics_sim_render_has_deformable_readback(&snapshot->dynamic_assembly)))
        return connected_mechanics_sim_render_deformable_inspector(pipeline,frame,snapshot,content,pane->rect.y+pane->rect.height-8.0f);
    if (pane->id == CONNECTED_MECHANICS_PANE_RIGHT && snapshot->rigid_published) {
        static const char *const labels[] = {"Fixture", "Bodies", "Joints", "Solver", "K14 source", "Note", "Time"};
        char values[7][CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
        uint32_t index;
        (void)snprintf(values[0], sizeof(values[0]), "%s", snapshot->dynamic_assembly.fixture_id);
        (void)snprintf(values[1], sizeof(values[1]), "%zu (%s)", snapshot->rigid_world.body_count,
            "static / kinematic / dynamic");
        (void)snprintf(values[2], sizeof(values[2]), "%zu (hinge / rope / pulley)", snapshot->rigid_world.joint_count);
        (void)snprintf(values[3], sizeof(values[3]), "%zu contact · %.3f mm", snapshot->rigid_world_diagnostics.contact_count,
            snapshot->rigid_world_diagnostics.maximum_joint_residual_m * 1000.0);
        if (!snapshot->mixed_scene_present) {
            (void)snprintf(values[4], sizeof(values[4]), "not attached");
        } else {
            (void)snprintf(values[4], sizeof(values[4]), "%s · digest %016llx",
                snapshot->mixed_scene_current ? "valid" : "STALE",
                (unsigned long long)snapshot->mixed_scene_digest);
        }
        (void)snprintf(values[5], sizeof(values[5]), "%s", snapshot->rigid_edit_mode
            ? (snapshot->rigid_draft_dirty ? "EDIT DRAFT · pending Apply" : "EDIT DRAFT")
            : "click Edit for paused typed authoring");
        (void)snprintf(values[6], sizeof(values[6]), "%.4f s", snapshot->simulation_time_seconds);
        /* Ordinary runtime readback includes accepted time. Draft properties
         * retain their existing layout and do not consume an extra row. */
        for (index = 0u; index < (snapshot->rigid_edit_mode ? 6u : 7u); ++index) {
            (void)snprintf(dynamic, sizeof(dynamic), "%s: %s", labels[index], values[index]);
            if (!snapshot->rigid_edit_mode) {
                CoreResult wrapped = connected_mechanics_sim_render_inspector_row(pipeline, frame, &content,
                    pane->rect.y + pane->rect.height - 8.0f, dynamic);
                if (wrapped.code != CORE_OK) return wrapped;
            } else {
                text = store_text(pipeline, dynamic);
                if (text == NULL || kit_ui_draw_label(&pipeline->derive_ui, frame, content, text,
                        CORE_THEME_COLOR_TEXT_MUTED).code != CORE_OK) return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "rigid inspector draw failed"};
                content.y += 22.0f;
            }
        }
        return connected_mechanics_sim_render_rigid_property_inspector(pipeline, frame, pane);
    }
    if (pane->id == CONNECTED_MECHANICS_PANE_RIGHT && snapshot->dynamic_published) {
        const ConnectedMechanicsRuntimeMeasurementState *measurement =
            &snapshot->dynamic_runtime.measurements;
        static const char *const labels[] = {
            "Fixture", "Mode", "Selection", "Properties", "Edit", "Time", "Extension", "Force", "Energy", "Contact", "Self contact"
        };
        char values[11][CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
        uint32_t index;
        (void)snprintf(values[0], sizeof(values[0]), "%s", snapshot->dynamic_assembly.fixture_id);
        (void)snprintf(values[1], sizeof(values[1]), "%s%s", snapshot->dynamic_edit_mode ? "EDIT DRAFT" : "INSPECT",
            snapshot->dynamic_draft_dirty ? " · pending Apply" : "");
        if (snapshot->dynamic_selected_node_index < snapshot->dynamic_assembly.node_count) {
            const ConnectedMechanicsDynamicNode *node = &snapshot->dynamic_assembly.nodes[
                snapshot->dynamic_selected_node_index];
            const ConnectedMechanicsRuntimeNodeState *node_state = &snapshot->dynamic_runtime.nodes[
                snapshot->dynamic_selected_node_index];
            (void)snprintf(values[2], sizeof(values[2]), "mass %s", node->id);
            (void)snprintf(values[3], sizeof(values[3]), "%.2f kg · %.2f, %.2f m",
                node->mass_kg, node_state->position_x_m, node_state->position_y_m);
            (void)snprintf(values[4], sizeof(values[4]), "%s",
                snapshot->dynamic_edit_mode
                    ? (snapshot->dynamic_connection_available
                        ? "body: move; red: force; green: link"
                        : "body: move; red: force; no link target")
                    : "click Edit to modify");
            (void)snprintf(values[7], sizeof(values[7]),
                "Fx %.2f · Fy %.2f · |F| %.2f N",
                node->external_force_x_n, node->external_force_y_n,
                hypot(node->external_force_x_n, node->external_force_y_n));
        } else if (snapshot->dynamic_selected_connector_index <
                   snapshot->dynamic_assembly.connector_count) {
            const ConnectedMechanicsSpringDamper *connector =
                &snapshot->dynamic_assembly.connectors[
                    snapshot->dynamic_selected_connector_index];
            (void)snprintf(values[2], sizeof(values[2]), "spring %s", connector->id);
            (void)snprintf(values[3], sizeof(values[3]), "k %.1f N/m · c %.1f Ns/m",
                connector->stiffness_n_per_m, connector->damping_n_s_per_m);
            (void)snprintf(values[4], sizeof(values[4]), "%s",
                snapshot->dynamic_edit_mode ? "select mass for handles" : "click Edit to modify");
        } else {
            (void)snprintf(values[2], sizeof(values[2]), "%s", "click mass or spring");
            (void)snprintf(values[3], sizeof(values[3]), "%s", "select a mass to inspect its properties");
            (void)snprintf(values[4], sizeof(values[4]), "%s", snapshot->dynamic_edit_mode ? "select a mass; drag its body to move" : "click Edit to modify");
        }
        (void)snprintf(values[5], sizeof(values[5]), "%.3f s", measurement->simulation_time_s);
        (void)snprintf(values[6], sizeof(values[6]), "%.1f mm", measurement->maximum_extension_m * 1000.0);
        if (snapshot->dynamic_runtime.code != CONNECTED_MECHANICS_DYNAMIC_OK) {
            (void)snprintf(values[4], sizeof(values[4]), "paused: %s",
                snapshot->dynamic_runtime.message);
        }
        if (snapshot->run_state == CONNECTED_MECHANICS_RUN_FAULTED) {
            (void)snprintf(
                values[4],
                sizeof(values[4]),
                "Faulted at %s: %.68s",
                connected_mechanics_sim_command_frame_stage_name(snapshot->frame_stage),
                snapshot->command_message);
        }
        if (snapshot->dynamic_selected_node_index >= snapshot->dynamic_assembly.node_count) {
            (void)snprintf(values[7], sizeof(values[7]), "%.2f N", measurement->maximum_force_n);
        }
        if(snapshot->particle_energy.valid && snapshot->particle_energy.complete)
            (void)snprintf(values[8],sizeof(values[8]),"Total %.5g J",snapshot->particle_energy.total_j);
        else (void)snprintf(values[8],sizeof(values[8]),"Total unavailable");
        (void)snprintf(values[9], sizeof(values[9]), "%zu active · %zu peak · %.1f mm",
            measurement->contact_count, measurement->peak_contact_count,
            measurement->maximum_penetration_m * 1000.0);
        (void)snprintf(values[10], sizeof(values[10]), "%zu active · %zu candidates · %zu excluded",
            measurement->self_contact_count, measurement->broadphase_pair_count,
            measurement->self_excluded_pair_count);
        /* Draft properties retain their fixed input geometry. Runtime rows are
         * shown in Inspect mode, leaving this space for the draft controls. */
        for (index = 0u; index < (snapshot->dynamic_edit_mode ? 5u : 11u); ++index) {
            (void)snprintf(dynamic, sizeof(dynamic), "%s: %s", labels[index], values[index]);
            if (!snapshot->dynamic_edit_mode) {
                CoreResult wrapped = connected_mechanics_sim_render_inspector_row(pipeline, frame, &content,
                    pane->rect.y + pane->rect.height - 8.0f, dynamic);
                if (wrapped.code != CORE_OK) return wrapped;
            } else {
                text = store_text(pipeline, dynamic);
                if (text == NULL || kit_ui_draw_label(&pipeline->derive_ui, frame, content,
                        text, CORE_THEME_COLOR_TEXT_MUTED).code != CORE_OK) return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "dynamic inspector draw failed"};
                content.y += 22.0f;
            }
        }
        {
            CoreResult result = connected_mechanics_sim_render_spring_property_inspector(
                pipeline, frame, pane);
            if (result.code != CORE_OK) return result;
        }
        if (snapshot->dynamic_edit_mode && content.y < pane->rect.y + 552.0f)
            content.y = pane->rect.y + 552.0f;
        return connected_mechanics_sim_render_composable_scene_inspector(
            pipeline, frame, content, pane->rect.y + pane->rect.height - 8.0f);
    }
    if (pane->id == CONNECTED_MECHANICS_PANE_RIGHT &&
        snapshot->mechanics_published) {
        uint32_t index;
        for (index = 0u;
             index < snapshot->mechanics_comparison.result_count;
             ++index) {
            const ConnectedMechanicsExperimentResult *result =
                &snapshot->mechanics_comparison.results[index];
            (void)snprintf(
                dynamic,
                sizeof(dynamic),
                "%s",
                result->experiment_id);
            text = store_text(pipeline, dynamic);
            if (text == NULL) {
                return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "frame text capacity"};
            }
            if (kit_ui_draw_label(
                    &pipeline->derive_ui,
                    frame,
                    content,
                    text,
                    index == snapshot->selected_experiment_index
                        ? CORE_THEME_COLOR_TEXT_PRIMARY
                        : CORE_THEME_COLOR_TEXT_MUTED).code != CORE_OK) {
                return (CoreResult){CORE_ERR_INVALID_ARG, "result name draw failed"};
            }
            content.y += 18.0f;
            (void)snprintf(
                dynamic,
                sizeof(dynamic),
                "d %.2f mm · m %.1f kg",
                result->maximum_displacement_m * 1000.0,
                result->mass_kg);
            text = store_text(pipeline, dynamic);
            if (text == NULL) {
                return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "frame text capacity"};
            }
            if (kit_ui_draw_label(
                    &pipeline->derive_ui,
                    frame,
                    content,
                    text,
                    index == snapshot->selected_experiment_index
                        ? CORE_THEME_COLOR_TEXT_PRIMARY
                        : CORE_THEME_COLOR_TEXT_MUTED).code != CORE_OK) {
                return (CoreResult){CORE_ERR_INVALID_ARG, "result measure draw failed"};
            }
            content.y += 18.0f;
            (void)snprintf(
                dynamic,
                sizeof(dynamic),
                "utilisation %.2f",
                result->maximum_utilization);
            text = store_text(pipeline, dynamic);
            if (text == NULL) {
                return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "frame text capacity"};
            }
            if (kit_ui_draw_label(
                    &pipeline->derive_ui,
                    frame,
                    content,
                    text,
                    index == snapshot->selected_experiment_index
                        ? CORE_THEME_COLOR_TEXT_PRIMARY
                        : CORE_THEME_COLOR_TEXT_MUTED).code != CORE_OK) {
                return (CoreResult){CORE_ERR_INVALID_ARG, "result table draw failed"};
            }
            content.y += 18.0f;
        }
        if (snapshot->selected_experiment_index <
            snapshot->mechanics_comparison.result_count) {
            const ConnectedMechanicsExperimentResult *selected =
                &snapshot->mechanics_comparison.results[
                    snapshot->selected_experiment_index];
            const ConnectedMechanicsMember *member = first_member_for_experiment(
                &snapshot->mechanics_model, selected->experiment_id);
            const ConnectedMechanicsMaterial *material = member == NULL ? NULL :
                material_for_id(&snapshot->mechanics_model, member->material_id);
            const ConnectedMechanicsSection *section = member == NULL ? NULL :
                section_for_id(&snapshot->mechanics_model, member->section_id);
            if (material == NULL || section == NULL) {
                return (CoreResult){CORE_ERR_INVALID_ARG, "selected experiment references are invalid"};
            }
            (void)snprintf(
                dynamic,
                sizeof(dynamic),
                "Selected: %s", selected->experiment_id);
            text = store_text(pipeline, dynamic);
            if (text == NULL) {
                return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "frame text capacity"};
            }
            if (kit_ui_draw_label(
                    &pipeline->derive_ui,
                    frame,
                    content,
                    text,
                    CORE_THEME_COLOR_TEXT_PRIMARY).code != CORE_OK) {
                return (CoreResult){CORE_ERR_INVALID_ARG, "selected result draw failed"};
            }
            content.y += 18.0f;
            (void)snprintf(dynamic, sizeof(dynamic), "Material: %s", material->name);
            text = store_text(pipeline, dynamic);
            if (text == NULL || kit_ui_draw_label(
                    &pipeline->derive_ui,
                    frame,
                    content,
                    text,
                    CORE_THEME_COLOR_TEXT_PRIMARY).code != CORE_OK) {
                return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "selected material draw failed"};
            }
            content.y += 18.0f;
            (void)snprintf(dynamic, sizeof(dynamic), "Section: %s", section->name);
            text = store_text(pipeline, dynamic);
            if (text == NULL || kit_ui_draw_label(
                    &pipeline->derive_ui,
                    frame,
                    content,
                    text,
                    CORE_THEME_COLOR_TEXT_PRIMARY).code != CORE_OK) {
                return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "selected section draw failed"};
            }
        }
        return core_result_ok();
    }
    if (pane->id == CONNECTED_MECHANICS_PANE_LEFT) {
        if(snapshot->cloth3d_active)return cms_c3_render_inspector(pipeline,frame,&content,pane->rect.y+pane->rect.height-8);
        if (snapshot->dynamic_published) return cms_render_preset_browser(pipeline, frame, pane, content);
        (void)snprintf(
            dynamic,
            sizeof(dynamic),
            "%zu nodes  ·  %zu members",
            snapshot->dynamic_published
                ? snapshot->dynamic_assembly.node_count
                : snapshot->mechanics_published
                ? snapshot->mechanics_model.node_count
                : (size_t)CONNECTED_MECHANICS_REFERENCE_NODE_COUNT,
            snapshot->dynamic_published
                ? snapshot->dynamic_assembly.connector_count
                : snapshot->mechanics_published
                ? snapshot->mechanics_model.member_count
                : (size_t)CONNECTED_MECHANICS_REFERENCE_MEMBER_COUNT);
        text = store_text(pipeline, dynamic);
    } else {
        text = store_text(pipeline, "Select a node or member to inspect");
    }
    if (text == NULL) {
        return (CoreResult){CORE_ERR_OUT_OF_MEMORY, "frame text capacity"};
    }
    return kit_ui_draw_label(
        &pipeline->derive_ui,
        frame,
        content,
        text,
        CORE_THEME_COLOR_TEXT_MUTED);
}

static CoreResult push_world_line(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    CoreViewport3DVec3d a,
    CoreViewport3DVec3d b,
    KitRenderColor color,
    float thickness) {
    double ax;
    double ay;
    double ad;
    double bx;
    double by;
    double bd;
    double center_x = pane->rect.x + pane->rect.width * 0.5;
    double center_y = pane->rect.y + pane->rect.height * 0.52;
    KitRenderLineCommand command;
    if (!connected_mechanics_sim_viewport_project(
            &snapshot->viewport.camera, a, center_x, center_y, &ax, &ay, &ad) ||
        !connected_mechanics_sim_viewport_project(
            &snapshot->viewport.camera, b, center_x, center_y, &bx, &by, &bd)) {
        return (CoreResult){CORE_ERR_INVALID_ARG, "viewport projection failed"};
    }
    (void)ad;
    (void)bd;
    command = (KitRenderLineCommand){
        {(float)ax, (float)ay},
        {(float)bx, (float)by},
        thickness,
        color,
        kit_render_identity_transform()
    };
    return kit_render_push_line(frame, &command);
}

static KitRenderColor outline_color(
    const ConnectedMechanicsFrameSnapshot *snapshot,
    uint64_t key,
    KitRenderColor normal) {
    KitViewport3dOutlinePalette palette = kit_viewport3d_outline_palette_default();
    KitViewport3dColor color;
    if (key != snapshot->viewport.selected_key &&
        key != snapshot->viewport.hovered_key) {
        return normal;
    }
    color = kit_viewport3d_outline_color(
        &palette,
        (int32_t)key,
        (int32_t)snapshot->viewport.selected_key,
        (int32_t)snapshot->viewport.hovered_key);
    return (KitRenderColor){color.r, color.g, color.b, color.a};
}

static CoreResult derive_scalable_cloth_geometry(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane) {
    const ConnectedMechanicsScalableClothRenderView *view = &snapshot->scalable_cloth_view;
    size_t index;
    CoreResult result = core_result_ok();
    if (!snapshot->scalable_cloth_active || view->points == NULL || view->links == NULL) {
        return core_result_ok();
    }
    for (index = 0u; result.code == CORE_OK && index < view->link_count; ++index) {
        const ConnectedMechanicsScalableClothRenderLink *link = &view->links[index];
        result = push_world_line(frame, snapshot, pane,
            (CoreViewport3DVec3d){link->ax_m, link->ay_m, 0.0},
            (CoreViewport3DVec3d){link->bx_m, link->by_m, 0.0},
            /* Overview sampling is intentionally sparse.  Use an opaque,
             * substantive stroke so that the sampled structure remains
             * visually reviewable at desktop scale. */
            (KitRenderColor){25u, 139u, 183u, 255u}, 2.25f);
    }
    for (index = 0u; result.code == CORE_OK && index < view->point_count; ++index) {
        const ConnectedMechanicsScalableClothRenderPoint *point = &view->points[index];
        double x, y, depth;
        KitRenderRectCommand command;
        if (!connected_mechanics_sim_viewport_project(&snapshot->viewport.camera,
                (CoreViewport3DVec3d){point->x_m, point->y_m, 0.0},
                pane->rect.x + pane->rect.width * 0.5,
                pane->rect.y + pane->rect.height * 0.52, &x, &y, &depth)) {
            return (CoreResult){CORE_ERR_INVALID_ARG, "scalable cloth projection failed"};
        }
        (void)depth;
        command = (KitRenderRectCommand){{(float)x - (point->anchored ? 5.0f : 2.25f),
            (float)y - (point->anchored ? 5.0f : 2.25f), point->anchored ? 10.0f : 4.5f,
            point->anchored ? 10.0f : 4.5f}, point->anchored ? 2.0f : 1.5f,
            point->anchored ? (KitRenderColor){246u, 192u, 82u, 255u} :
                (KitRenderColor){18u, 68u, 98u, 255u}, kit_render_identity_transform()};
        result = kit_render_push_rect(frame, &command);
    }
    return result;
}

static CoreResult derive_viewport(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    const ConnectedMechanicsMechanicsVisualFrame *visual_frame) {
    CoreResult result;
    int grid;
    uint32_t index;
    KitRenderRect clip = {
        pane->rect.x + 1.0f,
        pane->rect.y + snapshot->pane_style.header_height,
        pane->rect.width - 2.0f,
        pane->rect.height - snapshot->pane_style.header_height - 1.0f
    };
    result = kit_render_push_set_clip(frame, clip);
    if (result.code == CORE_OK) {
        KitRenderRectCommand background = {
            clip, 0.0f, {234u, 237u, 240u, 255u},
            kit_render_identity_transform()};
        result = kit_render_push_rect(frame, &background);
    }
    if (!snapshot->mechanics_published && !snapshot->dynamic_published) {
    for (grid = -6; result.code == CORE_OK && grid <= 6; ++grid) {
        KitRenderColor color = grid == 0
            ? (KitRenderColor){68u, 78u, 96u, 255u}
            : (KitRenderColor){38u, 45u, 58u, 255u};
        result = push_world_line(
            frame,
            snapshot,
            pane,
            (CoreViewport3DVec3d){(double)grid, 0.0, -6.0},
            (CoreViewport3DVec3d){(double)grid, 0.0, 6.0},
            color,
            1.0f);
        if (result.code == CORE_OK) {
            result = push_world_line(
                frame,
                snapshot,
                pane,
                (CoreViewport3DVec3d){-6.0, 0.0, (double)grid},
                (CoreViewport3DVec3d){6.0, 0.0, (double)grid},
                color,
                1.0f);
        }
    }
    if (result.code == CORE_OK) {
        result = push_world_line(
            frame, snapshot, pane,
            (CoreViewport3DVec3d){0.0, 0.0, 0.0},
            (CoreViewport3DVec3d){2.0, 0.0, 0.0},
            (KitRenderColor){235u, 92u, 92u, 255u}, 2.0f);
    }
    if (result.code == CORE_OK) {
        result = push_world_line(
            frame, snapshot, pane,
            (CoreViewport3DVec3d){0.0, 0.0, 0.0},
            (CoreViewport3DVec3d){0.0, 2.0, 0.0},
            (KitRenderColor){100u, 220u, 142u, 255u}, 2.0f);
    }
    if (result.code == CORE_OK) {
        result = push_world_line(
            frame, snapshot, pane,
            (CoreViewport3DVec3d){0.0, 0.0, 0.0},
            (CoreViewport3DVec3d){0.0, 0.0, 2.0},
            (KitRenderColor){95u, 156u, 250u, 255u}, 2.0f);
    }
    }
    if(snapshot->live3d.active) {
        result=cms_live3d_render_geometry(frame,snapshot,pane);
    } else if(snapshot->world2d.active) {
        result=cms_world2d_render_geometry(frame,snapshot,pane);
    } else if(snapshot->cloth3d_active) {
        result=cms_c3_render_geometry(frame,snapshot,pane);
    } else if (snapshot->scalable_cloth_active) {
        result = derive_scalable_cloth_geometry(frame, snapshot, pane);
    } else if (snapshot->dynamic_published) {
        result = connected_mechanics_sim_render_dynamic_overlay(
            frame, snapshot, pane, visual_frame);
    } else if (snapshot->mechanics_published) {
        result = connected_mechanics_sim_render_mechanics_overlay(
            frame, snapshot, pane);
    }
    for (index = 0u;
         result.code == CORE_OK && !snapshot->mechanics_published && !snapshot->dynamic_published &&
             index < CONNECTED_MECHANICS_REFERENCE_MEMBER_COUNT;
         ++index) {
        ConnectedMechanicsReferenceMember member = snapshot->viewport.members[index];
        uint64_t key = 101u + (uint64_t)index;
        result = push_world_line(
            frame,
            snapshot,
            pane,
            snapshot->viewport.nodes[member.node_a],
            snapshot->viewport.nodes[member.node_b],
            outline_color(
                snapshot,
                key,
                (KitRenderColor){84u, 192u, 210u, 255u}),
            key == snapshot->viewport.selected_key ? 5.0f : 3.0f);
    }
    for (index = 0u;
         result.code == CORE_OK && !snapshot->mechanics_published && !snapshot->dynamic_published &&
             index < CONNECTED_MECHANICS_REFERENCE_NODE_COUNT;
         ++index) {
        double x;
        double y;
        double depth;
        uint64_t key = 1u + (uint64_t)index;
        if (!connected_mechanics_sim_viewport_project(
                &snapshot->viewport.camera,
                snapshot->viewport.nodes[index],
                pane->rect.x + pane->rect.width * 0.5,
                pane->rect.y + pane->rect.height * 0.52,
                &x,
                &y,
                &depth)) {
            result = (CoreResult){CORE_ERR_INVALID_ARG, "node projection failed"};
            break;
        }
        (void)depth;
        {
            float radius = key == snapshot->viewport.selected_key ? 7.0f : 5.0f;
            KitRenderRectCommand node = {
                {(float)x - radius, (float)y - radius, radius * 2.0f, radius * 2.0f},
                radius,
                outline_color(
                    snapshot,
                    key,
                    (KitRenderColor){225u, 232u, 242u, 255u}),
                kit_render_identity_transform()
            };
            result = kit_render_push_rect(frame, &node);
        }
    }
    if (result.code == CORE_OK && !snapshot->mechanics_published && !snapshot->dynamic_published) {
        result = push_world_line(
            frame, snapshot, pane,
            (CoreViewport3DVec3d){0.0, 3.1, 0.0},
            (CoreViewport3DVec3d){0.0, 1.85, 0.0},
            (KitRenderColor){244u, 180u, 64u, 255u}, 3.0f);
    }
    if (result.code == CORE_OK) {
        result = kit_render_push_clear_clip(frame);
    }
    return result;
}


bool connected_mechanics_sim_render_derive(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsRenderPipelineState *pipeline;
    const ConnectedMechanicsFrameSnapshot *snapshot;
    KitRenderFrame frame;
    CoreResult result;
    uint32_t index;
    if (context == NULL || !context->render_pipeline.initialized ||
        !context->render_pipeline.diagnostics.snapshot_valid) {
        return false;
    }
    pipeline = &context->render_pipeline;
    snapshot = &pipeline->snapshot;
    pipeline->frame_text_count = 0u;
    result = kit_render_begin_frame(
        &pipeline->derive_context,
        snapshot->width_px,
        snapshot->height_px,
        &pipeline->command_buffer,
        &frame);
    if (result.code != CORE_OK) {
        record_derive_result(pipeline, result);
        return false;
    }
    result = kit_render_push_clear(
        &frame,
        (KitRenderColor){14u, 17u, 23u, 255u});
    if (result.code == CORE_OK) {
        result = connected_mechanics_sim_mechanics_visual_build(
            &pipeline->mechanics_visual, snapshot);
    }
    if (result.code == CORE_OK && context->backend.mass_material_loaded) {
        pipeline->mechanics_visual.mass_material_texture_id =
            (uint64_t)(uintptr_t)&context->backend.mass_material_texture;
    }
    if (result.code == CORE_OK && snapshot->review.active) {
        result=kit_render_push_clear(&frame,(KitRenderColor){14,17,23,255});
        if(result.code==CORE_OK)result=cms_review_render(pipeline,&frame);
    }
    for (index = 0u; !snapshot->review.active && result.code == CORE_OK && index < snapshot->pane_count; ++index) {
        const CorePaneLeafRect *pane = &snapshot->panes[index];
        char *title = store_text(pipeline, pane_title(pane->id));
        if (title == NULL) {
            result = (CoreResult){CORE_ERR_OUT_OF_MEMORY, "frame text capacity"};
            break;
        }
        result = connected_mechanics_sim_ui_draw_pane(
            &pipeline->derive_context,
            &frame,
            pane,
            &snapshot->pane_style,
            title,
            pane->id != CONNECTED_MECHANICS_PANE_TOP &&
                pane->id != CONNECTED_MECHANICS_PANE_BOTTOM,
            pane->id == CONNECTED_MECHANICS_PANE_CENTER);
        if (result.code == CORE_OK &&
            pane->id == CONNECTED_MECHANICS_PANE_CENTER) {
            result = derive_viewport(
                &frame, snapshot, pane, &pipeline->mechanics_visual);
            /* Geometry clears its clip on return. Restore the viewport clip
             * for annotations/HUD so projected labels cannot cover chrome. */
            if (result.code == CORE_OK) {
                result = kit_render_push_set_clip(&frame, (KitRenderRect){
                    pane->rect.x + 1.0f,
                    pane->rect.y + snapshot->pane_style.header_height,
                    pane->rect.width - 2.0f,
                    pane->rect.height - snapshot->pane_style.header_height - 1.0f});
            }
            if (result.code == CORE_OK) {
                result = cms_render_scalable_hud(pipeline, &frame, pane);
            }
            if (result.code == CORE_OK && !snapshot->world2d.active) {
                result = connected_mechanics_sim_render_diagnostics_overlay(
                    pipeline, &frame, pane);
            }
            if (result.code == CORE_OK && !snapshot->world2d.active && !snapshot->scalable_cloth_active && !snapshot->cloth3d_active && !snapshot->live3d.active && !snapshot->rigid_published) {
                result = connected_mechanics_sim_render_measurement_overlay(
                    pipeline, &frame, pane);
            }
        }
        if (result.code == CORE_OK) {
            KitRenderRect content_clip = {pane->rect.x + 1.0f, pane->rect.y + 1.0f,
                pane->rect.width - 2.0f, pane->rect.height - 2.0f};
            if (pane->id != CONNECTED_MECHANICS_PANE_TOP && pane->id != CONNECTED_MECHANICS_PANE_BOTTOM) {
                content_clip.y = pane->rect.y + snapshot->pane_style.header_height;
                content_clip.height = pane->rect.height - snapshot->pane_style.header_height - 1.0f;
            }
            result = kit_render_push_set_clip(&frame, content_clip);
            if (result.code == CORE_OK) result = derive_content(pipeline, &frame, pane);
        }
        if (result.code == CORE_OK) result = kit_render_push_clear_clip(&frame);
    }
    for (index = 0u; !snapshot->review.active && result.code == CORE_OK && index < snapshot->splitter_count; ++index) {
        const CorePaneSplitterHit *hit = &snapshot->splitters[index];
        result = connected_mechanics_sim_ui_draw_splitter(
            &pipeline->derive_context,
            &frame,
            hit,
            snapshot->hover_active && snapshot->hover_node_index == hit->node_index,
            snapshot->drag_active && snapshot->drag_node_index == hit->node_index);
    }
    if (result.code == CORE_OK) {
        result = kit_render_end_frame(&pipeline->derive_context, &frame);
    }
    if (result.code != CORE_OK) {
        /* The derive context is null-backed, so finalizing the partial frame
         * is safe and prevents a first recoverable error from permanently
         * poisoning the next redraw with "frame already open". */
        (void)kit_render_end_frame(&pipeline->derive_context, &frame);
        record_derive_result(pipeline, result);
        return false;
    }
    pipeline->diagnostics.derives += 1u;
    pipeline->diagnostics.last_command_count = pipeline->command_buffer.count;
    pipeline->diagnostics.last_text_count = pipeline->frame_text_count;
    record_derive_result(pipeline, core_result_ok());
    pipeline->diagnostics.frame_derived = true;
    return true;
}
