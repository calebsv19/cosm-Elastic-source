#include "connected_mechanics_sim/live3d/live3d.h"
#include "connected_mechanics_sim/session/session.h"
#include "connected_mechanics_sim/workspace/workspace_mixed_editor.h"
#include "connected_mechanics_sim/workspace/workspace_preset_rows.h"
#include "connected_mechanics_sim/mechanics/mechanics_coupling.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "connected_mechanics_sim/workspace/workspace_experiment.h"

#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_cloth.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid_presentation.h"
#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/viewport/viewport.h"

#include "connected_mechanics_sim/runtime/world2d_session.h"
#include "connected_mechanics_sim/control/control.h"
#include <math.h>
#include <stdio.h>
#include <stdint.h>

#define CONNECTED_MECHANICS_MIN_EDIT_CONNECTOR_LENGTH_M 0.04

static KitRenderRect dynamic_fixture_list_viewport(const ConnectedMechanicsAppContext *context) {
    const CorePaneLeafRect *pane = connected_mechanics_sim_workspace_pane(
        context, CONNECTED_MECHANICS_PANE_LEFT);
    KitRenderRect viewport = {0};
    if (context == NULL || pane == NULL) return viewport;
    viewport.x = pane->rect.x + 12.0f;
    viewport.y = pane->rect.y + context->workspace.pane_style.header_height +
        CONNECTED_MECHANICS_FIXTURE_LIST_TOP_OFFSET_PX;
    viewport.width = pane->rect.width - 24.0f;
    viewport.height = pane->rect.y + pane->rect.height - viewport.y -
        CONNECTED_MECHANICS_FIXTURE_LIST_BOTTOM_RESERVE_PX;
    if (viewport.width < 1.0f) viewport.width = 1.0f;
    if (viewport.height < 1.0f) viewport.height = 1.0f;
    return viewport;
}

static float dynamic_fixture_list_content_height(const ConnectedMechanicsAppContext *context) {
    return (float)connected_mechanics_sim_preset_row_count(context->workspace.dynamic_fixture_original_collapsed, context->workspace.dynamic_fixture_advanced_collapsed, context->workspace.dynamic_fixture_collapsed_groups) *
        CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX;
}

static float dynamic_fixture_list_max_scroll(const ConnectedMechanicsAppContext *context) {
    KitRenderRect viewport = dynamic_fixture_list_viewport(context);
    float maximum = dynamic_fixture_list_content_height(context) - viewport.height;
    return maximum > 0.0f ? maximum : 0.0f;
}

static void clamp_dynamic_fixture_scroll(ConnectedMechanicsAppContext *context) {
    float maximum;
    if (context == NULL) return;
    maximum = dynamic_fixture_list_max_scroll(context);
    if (context->workspace.dynamic_fixture_scroll_y < 0.0f) {
        context->workspace.dynamic_fixture_scroll_y = 0.0f;
    }
    if (context->workspace.dynamic_fixture_scroll_y > maximum) {
        context->workspace.dynamic_fixture_scroll_y = maximum;
    }
}

static bool point_in_render_rect(KitRenderRect rect, float x, float y) {
    return x >= rect.x && y >= rect.y && x < rect.x + rect.width && y < rect.y + rect.height;
}

static bool dynamic_fixture_scroll_thumb(
    const ConnectedMechanicsAppContext *context,
    KitRenderRect *out_thumb) {
    KitRenderRect viewport = dynamic_fixture_list_viewport(context);
    KitRenderRect thumb;
    float content_height = dynamic_fixture_list_content_height(context);
    float ratio;
    float maximum;
    if (out_thumb == NULL || content_height <= viewport.height) return false;
    maximum = dynamic_fixture_list_max_scroll(context);
    ratio = viewport.height / content_height;
    if (ratio < 0.1f) ratio = 0.1f;
    thumb.x = viewport.x + viewport.width - 8.0f;
    thumb.y = viewport.y;
    thumb.width = 6.0f;
    thumb.height = viewport.height * ratio;
    if (maximum > 0.0f) {
        thumb.y += (viewport.height - thumb.height) *
            (context->workspace.dynamic_fixture_scroll_y / maximum);
    }
    *out_thumb = thumb;
    return true;
}

static void clear_dynamic_edit_interaction(ConnectedMechanicsAppContext *context) {
    context->workspace.dynamic_selected_node_index = UINT32_MAX;
    context->workspace.dynamic_selected_connector_index = UINT32_MAX;
    context->workspace.dynamic_drag_active = false;
    context->workspace.dynamic_drag_mode = CONNECTED_MECHANICS_DYNAMIC_DRAG_NONE;
    context->workspace.dynamic_connection_target_index = UINT32_MAX;
    context->workspace.dynamic_connection_available = false;
    (void)connected_mechanics_sim_workspace_clear_spring_property_interaction(context);
    (void)connected_mechanics_sim_workspace_clear_dynamic_hover(context);
}

/* A direct body drag must not author a coincident spring endpoint.  That
 * degenerate geometry has no direction for the solver, so retain the prior
 * connector direction and stop a small distance short of the neighbour. */
static void constrain_dragged_node_connector_length(
    ConnectedMechanicsDynamicAssembly *assembly,
    uint32_t node_index,
    double previous_x,
    double previous_y) {
    size_t index;
    ConnectedMechanicsDynamicNode *node;
    if (assembly == NULL || node_index >= assembly->node_count) return;
    node = &assembly->nodes[node_index];
    for (index = 0u; index < assembly->connector_count; ++index) {
        const ConnectedMechanicsSpringDamper *connector = &assembly->connectors[index];
        uint32_t other_index;
        const ConnectedMechanicsDynamicNode *other;
        double dx;
        double dy;
        double length;
        if (connector->node_a_index == node_index) {
            other_index = connector->node_b_index;
        } else if (connector->node_b_index == node_index) {
            other_index = connector->node_a_index;
        } else {
            continue;
        }
        if (other_index >= assembly->node_count) continue;
        other = &assembly->nodes[other_index];
        dx = node->authored_x_m - other->authored_x_m;
        dy = node->authored_y_m - other->authored_y_m;
        length = hypot(dx, dy);
        if (length >= CONNECTED_MECHANICS_MIN_EDIT_CONNECTOR_LENGTH_M) continue;
        dx = previous_x - other->authored_x_m;
        dy = previous_y - other->authored_y_m;
        length = hypot(dx, dy);
        if (length <= 1e-9) {
            dx = 0.0;
            dy = -1.0;
            length = 1.0;
        }
        node->authored_x_m = other->authored_x_m +
            dx * CONNECTED_MECHANICS_MIN_EDIT_CONNECTOR_LENGTH_M / length;
        node->authored_y_m = other->authored_y_m +
            dy * CONNECTED_MECHANICS_MIN_EDIT_CONNECTOR_LENGTH_M / length;
    }
}

bool connected_mechanics_sim_workspace_begin_dynamic_edit(
    ConnectedMechanicsAppContext *context) {
    CmsPhysicalField physical_fields[CMS_EXPERIMENT_FIELDS];
    if(context && (context->scalable_cloth_active || context->experiment_ui.visible) && cms_experiment_fields(&context->project_session.document,physical_fields)) {
        if(context->experiment_ui.draft)return !context->dynamic_draft_dirty && cms_experiment_edit_revert(context);
        return cms_experiment_edit_begin(context);
    }
    if(context && context->world2d_owner)return false;
    if(context)context->experiment_ui.visible=false;
    uint32_t selected_node_index;
    uint32_t selected_connector_index;
    if (connected_mechanics_sim_mixed_edit_supported(context)) {
        if (connected_mechanics_sim_mixed_edit_active(context)) {
            if (context->dynamic_draft_dirty) return false;
            return connected_mechanics_sim_workspace_revert_dynamic_draft(context);
        }
        if (!connected_mechanics_sim_mixed_edit_begin(context)) return false;
        clear_dynamic_edit_interaction(context);
        return true;
    }
    if (context != NULL && context->rigid_published) {
        if (!context->sim_loop.paused || !connected_mechanics_sim_rigid_world_validate(&context->rigid_world)) return false;
        if (context->rigid_edit_mode) {
            if (context->rigid_draft_dirty) return false;
            context->rigid_edit_mode = false;
            return true;
        }
        if (context->project_session.document.mixed_scene_present) {
            if (!connected_mechanics_sim_workspace_mixed_scene_begin_rigid_draft(context)) return false;
        } else {
            context->rigid_draft_world = context->rigid_world;
        }
        context->rigid_edit_mode = true;
        context->rigid_draft_dirty = false;
        context->workspace.rigid_selected_body_index = 0u;
        context->workspace.rigid_selected_joint_index = 0u;
        return true;
    }
    if (context == NULL || !context->dynamic_published || !context->sim_loop.paused ||
        !connected_mechanics_sim_dynamic_assembly_validate(&context->dynamic_assembly)) return false;
    if (context->dynamic_edit_mode) {
        if (context->dynamic_draft_dirty) return false;
        context->dynamic_edit_mode = false;
        clear_dynamic_edit_interaction(context);
        return true;
    }
    selected_node_index = context->workspace.dynamic_selected_node_index;
    selected_connector_index = context->workspace.dynamic_selected_connector_index;
    connected_mechanics_sim_workspace_mixed_scene_revert_dynamic_candidate(context);
    context->dynamic_draft_assembly = context->dynamic_assembly;
    if (!connected_mechanics_sim_dynamic_runtime_reset(
            &context->dynamic_draft_assembly, &context->dynamic_draft_runtime)) return false;
    context->dynamic_edit_mode = true;
    context->dynamic_draft_dirty = false;
    clear_dynamic_edit_interaction(context);
    /* A published Inspect selection maps directly to the newly copied draft.
     * Retaining it makes Edit immediately reveal its authored handles instead
     * of forcing the user to locate the same mass a second time. */
    if (selected_node_index < context->dynamic_draft_assembly.node_count &&
        !context->dynamic_draft_assembly.nodes[selected_node_index].fixed) {
        context->workspace.dynamic_selected_node_index = selected_node_index;
        context->workspace.dynamic_connection_available =
            connected_mechanics_sim_workspace_connection_available(
                context, selected_node_index);
    } else if (selected_connector_index < context->dynamic_draft_assembly.connector_count) {
        context->workspace.dynamic_selected_connector_index = selected_connector_index;
    }
    return true;
}

bool connected_mechanics_sim_workspace_apply_dynamic_draft(
    ConnectedMechanicsAppContext *context) {
    if(context && context->experiment_ui.draft)return cms_experiment_edit_apply(context);
    if (connected_mechanics_sim_mixed_edit_active(context)) {
        if (!connected_mechanics_sim_mixed_edit_apply(context)) return false;
        clear_dynamic_edit_interaction(context);
        return true;
    }
    if (context != NULL && context->rigid_edit_mode) {
        ConnectedMechanicsRigidWorldState state;
        ConnectedMechanicsRigidWorldDiagnostics diagnostics;
        ConnectedMechanicsDynamicAssembly assembly;
        ConnectedMechanicsDynamicRuntime runtime;
        if (context->project_session.document.mixed_scene_present) {
            if (!connected_mechanics_sim_workspace_mixed_scene_apply_rigid_draft(context)) return false;
            context->rigid_edit_mode = false;
            context->rigid_draft_dirty = false;
            connected_mechanics_sim_command_note_applied(context);
            return true;
        }
        if (!context->rigid_draft_dirty || !connected_mechanics_sim_rigid_world_validate(&context->rigid_draft_world) ||
            !connected_mechanics_sim_rigid_world_reset(&context->rigid_draft_world, &state, &diagnostics) ||
            !connected_mechanics_sim_rigid_sync_visual_proxy(context->dynamic_assembly.fixture_id,
                &context->rigid_draft_world, &state, &assembly, &runtime)) return false;
        context->rigid_world = context->rigid_draft_world;
        context->rigid_world_state = state;
        context->rigid_world_diagnostics = diagnostics;
        context->dynamic_assembly = assembly;
        context->dynamic_runtime = runtime;
        context->project_session.document.rigid_present = true;
        context->project_session.document.rigid_world = context->rigid_world;
        context->project_session.document.dynamic_assembly = assembly;
        context->project_session.dirty = true;
        context->rigid_edit_mode = false;
        context->rigid_draft_dirty = false;
        connected_mechanics_sim_command_note_applied(context);
        return true;
    }
    if (context == NULL || !context->dynamic_edit_mode || !context->dynamic_draft_dirty) return false;
    if (context->dynamic_draft_mixed_scene_present) {
        if (!connected_mechanics_sim_workspace_mixed_scene_apply_dynamic_candidate(context)) return false;
        context->dynamic_edit_mode = false;
        context->dynamic_draft_dirty = false;
        clear_dynamic_edit_interaction(context);
        return true;
    }
    if (!connected_mechanics_sim_workspace_commit_dynamic_assembly(
            context, &context->dynamic_draft_assembly)) return false;
    context->dynamic_edit_mode = false;
    context->dynamic_draft_dirty = false;
    clear_dynamic_edit_interaction(context);
    return true;
}

bool connected_mechanics_sim_workspace_revert_dynamic_draft(
    ConnectedMechanicsAppContext *context) {
    if(context && context->experiment_ui.draft)return cms_experiment_edit_revert(context);
    if (context != NULL && context->rigid_edit_mode) {
        bool mixed_snapshot = context->rigid_draft_mixed_scene_present;
        if (context->rigid_draft_mixed_scene_present &&
            !connected_mechanics_sim_workspace_mixed_scene_revert_rigid_draft(context)) return false;
        if (!mixed_snapshot) context->rigid_draft_world = context->rigid_world;
        context->rigid_edit_mode = false;
        context->rigid_draft_dirty = false;
        return true;
    }
    if (context == NULL || !context->dynamic_edit_mode) return false;
    connected_mechanics_sim_workspace_mixed_scene_revert_dynamic_candidate(context);
    context->dynamic_draft_assembly = context->dynamic_assembly;
    if (!connected_mechanics_sim_dynamic_runtime_reset(
            &context->dynamic_draft_assembly, &context->dynamic_draft_runtime)) return false;
    context->dynamic_edit_mode = false;
    context->dynamic_draft_dirty = false;
    clear_dynamic_edit_interaction(context);
    return true;
}

bool connected_mechanics_sim_workspace_commit_dynamic_assembly(
    ConnectedMechanicsAppContext *context,
    const ConnectedMechanicsDynamicAssembly *assembly) {
    ConnectedMechanicsDynamicRuntime runtime;
    ConnectedMechanicsCompiledWorld world;
    ConnectedMechanicsWorldState world_state;
    ConnectedMechanicsWorldScratch world_scratch;
    ConnectedMechanicsWorldDiagnostics world_diagnostics;
    ConnectedMechanicsMixedScene2D candidate_scene;
    ConnectedMechanicsDynamicAssembly candidate_dynamic;
    ConnectedMechanicsRigidWorld candidate_rigid;
    bool candidate_rigid_present;
    if (context == NULL || assembly == NULL || !context->dynamic_published ||
        !context->sim_loop.paused || !connected_mechanics_sim_dynamic_assembly_validate(assembly)) return false;
    if (context->project_session.document.mixed_scene_present) {
        candidate_scene = context->project_session.document.mixed_scene;
        if (!connected_mechanics_sim_scene2d_from_assembly(candidate_scene.scene_id,
                assembly, &candidate_scene.deformable) ||
            !connected_mechanics_sim_mixed_scene2d_compile(&candidate_scene,
                &candidate_dynamic, &candidate_rigid, &candidate_rigid_present) ||
            candidate_rigid_present) return false;
    } else {
        candidate_dynamic = *assembly;
    }
    if (!connected_mechanics_sim_world_runtime_reset(&candidate_dynamic, &world, &world_state,
            &world_scratch, &runtime, &world_diagnostics)) return false;
    context->dynamic_assembly = candidate_dynamic;
    context->dynamic_runtime = runtime;
    context->dynamic_world = world;
    context->dynamic_world_state = world_state;
    context->dynamic_world_scratch = world_scratch;
    context->dynamic_world_diagnostics = world_diagnostics;
    context->project_session.document.dynamic_assembly = candidate_dynamic;
    context->project_session.document.schema_minor=CONNECTED_MECHANICS_PROJECT_SCHEMA_MINOR;
    if (context->project_session.document.mixed_scene_present) context->project_session.document.mixed_scene = candidate_scene;
    context->project_session.dirty = true;
    connected_mechanics_sim_command_note_applied(context);
    clear_dynamic_edit_interaction(context);
    return true;
}

bool connected_mechanics_sim_workspace_apply_dynamic_authoring_request(
    ConnectedMechanicsAppContext *context, const char *request,
    ConnectedMechanicsAuthoringResult *authoring_result) {
    ConnectedMechanicsDynamicAssembly candidate;
    if (context == NULL || connected_mechanics_sim_mixed_edit_active(context) || !context->dynamic_published || !context->dynamic_edit_mode || !context->sim_loop.paused ||
        !connected_mechanics_sim_dynamic_authoring_apply_request(
            &context->dynamic_draft_assembly, request, &candidate, authoring_result)) return false;
    context->dynamic_draft_assembly = candidate;
    context->dynamic_draft_dirty = true;
    return connected_mechanics_sim_dynamic_runtime_reset(&candidate, &context->dynamic_draft_runtime);
}

bool connected_mechanics_sim_workspace_apply_composable_cloth_request(
    ConnectedMechanicsAppContext *context, const char *request,
    ConnectedMechanicsComposablePresetResult *result) {
    ConnectedMechanicsMixedScene2D candidate_scene;
    if (context == NULL || !context->dynamic_published || context->rigid_published ||
        !context->dynamic_edit_mode || !context->sim_loop.paused ||
        !connected_mechanics_sim_cloth_grid_apply_composable_request(
            request, &candidate_scene, result)) return false;
    return connected_mechanics_sim_workspace_mixed_scene_begin_dynamic_candidate(
        context, &candidate_scene);
}

bool connected_mechanics_sim_workspace_hover_splitter(
    ConnectedMechanicsAppContext *context,
    float x,
    float y) {
    CoreResult result;
    if (context == NULL || !context->workspace.initialized) {
        return false;
    }
    result = kit_pane_splitter_interaction_set_hover_from_hits(
        &context->workspace.splitter,
        context->workspace.splitter_hits,
        context->workspace.splitter_count,
        x,
        y);
    return result.code == CORE_OK;
}

bool connected_mechanics_sim_workspace_begin_splitter_drag(
    ConnectedMechanicsAppContext *context,
    float x,
    float y) {
    CoreResult result;
    if (context == NULL || !context->workspace.initialized) {
        return false;
    }
    result = kit_pane_splitter_interaction_begin_drag_from_hits(
        &context->workspace.splitter,
        context->workspace.splitter_hits,
        context->workspace.splitter_count,
        x,
        y);
    return result.code == CORE_OK;
}

bool connected_mechanics_sim_workspace_update_splitter_drag(
    ConnectedMechanicsAppContext *context,
    float x,
    float y) {
    int changed = 0;
    CoreResult result;
    if (context == NULL || !context->workspace.initialized) {
        return false;
    }
    result = kit_pane_splitter_interaction_update_drag(
        &context->workspace.splitter,
        context->workspace.nodes,
        CONNECTED_MECHANICS_WORKSPACE_NODE_COUNT,
        x,
        y,
        &changed);
    if (result.code != CORE_OK) {
        return false;
    }
    /*
     * A motion event can legitimately leave the ratio unchanged when SDL
     * repeats a pointer coordinate or a pane has reached its size constraint.
     * The shared interaction reports that state through `changed`; it is not
     * an input-routing failure.
     */
    if (!changed) {
        return true;
    }
    return connected_mechanics_sim_workspace_layout(
        context,
        (uint32_t)context->workspace.bounds.width,
        (uint32_t)context->workspace.bounds.height);
}

void connected_mechanics_sim_workspace_end_splitter_drag(
    ConnectedMechanicsAppContext *context) {
    if (context != NULL && context->workspace.initialized) {
        kit_pane_splitter_interaction_end_drag(&context->workspace.splitter);
    }
}

bool connected_mechanics_sim_workspace_control_enabled(
    const ConnectedMechanicsAppContext *context,
    ConnectedMechanicsWorkspaceControl control) {
    if (context == NULL || !context->workspace.initialized) return false;
    if(context->live3d){
        CmsLive3dView v;cms_live3d_view(context->live3d,&v);
        if(control==CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE)return !v.failed;
        if(control==CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP)return context->sim_loop.paused&&!v.failed;
        return control==CONNECTED_MECHANICS_WORKSPACE_CONTROL_RESET||control==CONNECTED_MECHANICS_WORKSPACE_CONTROL_SAVE||control==CONNECTED_MECHANICS_WORKSPACE_CONTROL_DIAGNOSTICS;
    }
    ConnectedMechanicsSessionCapability capability = connected_mechanics_sim_session_capability(context);
    if ((control == CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE && !capability.play) ||
        (control == CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP && !capability.step) ||
        (control == CONNECTED_MECHANICS_WORKSPACE_CONTROL_RESET && !capability.reset) ||
        (control == CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT && !capability.edit_draft)) return false;
    switch (control) {
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE:
            return !context->dynamic_edit_mode && !context->rigid_edit_mode &&
                context->command_system.run_state != CONNECTED_MECHANICS_RUN_FAULTED;
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_RESET:
            return !context->dynamic_edit_mode && !context->rigid_edit_mode;
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP:
            return !context->dynamic_edit_mode && !context->rigid_edit_mode && context->sim_loop.paused &&
                context->command_system.run_state != CONNECTED_MECHANICS_RUN_FAULTED;
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT:
            if(context->scalable_cloth_active || context->experiment_ui.visible)return context->sim_loop.paused && capability.edit_draft && (!context->dynamic_edit_mode || !context->dynamic_draft_dirty);
            if (connected_mechanics_sim_mixed_edit_supported(context))
                return context->sim_loop.paused && context->command_system.run_state != CONNECTED_MECHANICS_RUN_FAULTED &&
                    (!context->dynamic_edit_mode || !context->dynamic_draft_dirty);
            return context->dynamic_published && !connected_mechanics_sim_coupling_active(context) && context->sim_loop.paused &&
                context->command_system.run_state != CONNECTED_MECHANICS_RUN_FAULTED &&
                (context->rigid_published ? (!context->rigid_edit_mode || !context->rigid_draft_dirty) :
                    (!context->dynamic_edit_mode || !context->dynamic_draft_dirty));
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_APPLY:
            if(cms_control_world_candidate_pending(context))return context->sim_loop.paused&&cms_control_world_candidate_ready(context);
            return (context->dynamic_edit_mode && context->dynamic_draft_dirty) ||
                (context->rigid_edit_mode && context->rigid_draft_dirty);
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_REVERT:
            if(cms_control_world_candidate_pending(context))return true;
            return context->dynamic_edit_mode || context->rigid_edit_mode;
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_SAVE:
            return !context->world2d_owner && !context->dynamic_edit_mode && !context->rigid_edit_mode;
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_DIAGNOSTICS:
            return true;
        default:
            return false;
    }
}

bool connected_mechanics_sim_workspace_activate_control(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsWorkspaceControl control) {
    if (context == NULL || !context->workspace.initialized) {
        return false;
    }
    if (!connected_mechanics_sim_workspace_control_enabled(context, control)) {
        return true;
    }
    switch (control) {
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE:
            return connected_mechanics_sim_command_enqueue_current_revision(
                context, CONNECTED_MECHANICS_COMMAND_PLAY_TOGGLE);
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP:
            return connected_mechanics_sim_command_enqueue_current_revision(
                context, CONNECTED_MECHANICS_COMMAND_STEP);
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_RESET:
            return connected_mechanics_sim_command_enqueue_current_revision(
                context, CONNECTED_MECHANICS_COMMAND_RESET);
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT:
            return connected_mechanics_sim_command_enqueue_current_revision(
                context, CONNECTED_MECHANICS_COMMAND_BEGIN_EDIT);
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_APPLY:
            return connected_mechanics_sim_command_enqueue_current_revision(
                context, CONNECTED_MECHANICS_COMMAND_APPLY_DRAFT);
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_REVERT:
            return connected_mechanics_sim_command_enqueue_current_revision(
                context, CONNECTED_MECHANICS_COMMAND_REVERT_DRAFT);
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_SAVE:
            return connected_mechanics_sim_command_enqueue_current_revision(
                context, CONNECTED_MECHANICS_COMMAND_SAVE_APPLIED);
        case CONNECTED_MECHANICS_WORKSPACE_CONTROL_DIAGNOSTICS:
            return connected_mechanics_sim_command_enqueue_current_revision(
                context, CONNECTED_MECHANICS_COMMAND_TOGGLE_DIAGNOSTICS);
        default:
            return false;
    }
}

bool connected_mechanics_sim_workspace_select_experiment_at(
    ConnectedMechanicsAppContext *context,
    float x,
    float y) {
    const CorePaneLeafRect *pane;
    float row_y;
    uint32_t index;
    size_t count;
    if (context == NULL || !context->workspace.initialized ||
        !context->mechanics_published) {
        return false;
    }
    pane = connected_mechanics_sim_workspace_pane(
        context, CONNECTED_MECHANICS_PANE_RIGHT);
    if (pane == NULL || x < pane->rect.x ||
        x >= pane->rect.x + pane->rect.width) {
        return false;
    }
    row_y = pane->rect.y + context->workspace.pane_style.header_height + 38.0f;
    count = context->mechanics_comparison.result_count;
    for (index = 0u; index < count; ++index) {
        if (y >= row_y && y < row_y + 54.0f) {
            context->workspace.selected_experiment_index = index;
            return true;
        }
        row_y += 54.0f;
    }
    return false;
}

bool connected_mechanics_sim_workspace_select_dynamic_fixture_at(
    ConnectedMechanicsAppContext *context,
    float x,
    float y) {
    const CorePaneLeafRect *pane;
    KitRenderRect viewport;
    KitRenderRect thumb;
    ConnectedMechanicsFixtureListRowKind row_kind;
    size_t index;
    float row;
    if (context == NULL || !context->workspace.initialized ||
        !context->dynamic_published) {
        return false;
    }
    pane = connected_mechanics_sim_workspace_pane(context, CONNECTED_MECHANICS_PANE_LEFT);
    if (pane == NULL || x < pane->rect.x || x >= pane->rect.x + pane->rect.width) return false;
    viewport = dynamic_fixture_list_viewport(context);
    if (dynamic_fixture_scroll_thumb(context, &thumb) && point_in_render_rect(thumb, x, y)) {
        context->workspace.dynamic_fixture_scroll_drag_active = true;
        context->workspace.dynamic_fixture_scroll_drag_offset_y = y - thumb.y;
        return true;
    }
    if (!point_in_render_rect(viewport, x, y)) return false;
    row = floorf((y - viewport.y + context->workspace.dynamic_fixture_scroll_y) /
        CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX);
    if (row < 0.0f || !connected_mechanics_sim_preset_row_at(context->workspace.dynamic_fixture_original_collapsed, context->workspace.dynamic_fixture_advanced_collapsed, context->workspace.dynamic_fixture_collapsed_groups, (size_t)row, &row_kind, &index)) {
        return false;
    }
    if(row_kind==CMS_PRESET_MATERIAL_HEADER){context->workspace.dynamic_fixture_collapsed_groups^=CMS_PRESET_MATERIAL_GROUP_BIT;clamp_dynamic_fixture_scroll(context);return true;}
    if(row_kind==CMS_PRESET_LIVE3D_HEADER){context->workspace.dynamic_fixture_collapsed_groups^=CMS_PRESET_LIVE3D_GROUP_BIT;clamp_dynamic_fixture_scroll(context);return true;}
    if(row_kind==CMS_PRESET_LIVE3D)return cms_live3d_select(context,index);
    if (row_kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_HEADER || row_kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_GROUP_HEADER) {
        context->workspace.dynamic_fixture_collapsed_groups ^= row_kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_HEADER ? CMS_PRESET_WORLD_GROUP_BIT : (1u << index);
        clamp_dynamic_fixture_scroll(context);
        return true;
    }
    if(row_kind==CONNECTED_MECHANICS_FIXTURE_LIST_ROW_WORLD_PRESET)return cms_world2d_native_select(context,index);
    if (row_kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_HEADER) {
        context->workspace.dynamic_fixture_original_collapsed =
            !context->workspace.dynamic_fixture_original_collapsed;
        clamp_dynamic_fixture_scroll(context);
        return true;
    }
    if (row_kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_HEADER) {
        context->workspace.dynamic_fixture_advanced_collapsed =
            !context->workspace.dynamic_fixture_advanced_collapsed;
        clamp_dynamic_fixture_scroll(context);
        return true;
    }
    if (row_kind != CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_PRESET &&
        row_kind != CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ORIGINAL_PRESET) return false;
    if (!connected_mechanics_sim_session_select_preset(context,
            row_kind == CONNECTED_MECHANICS_FIXTURE_LIST_ROW_ADVANCED_PRESET, index)) return false;
    clear_dynamic_edit_interaction(context);
    return true;
}

bool connected_mechanics_sim_workspace_apply_rigid_authoring_request(
    ConnectedMechanicsAppContext *context, const char *request) {
    ConnectedMechanicsRigidWorld candidate;
    ConnectedMechanicsRigidWorldState state;
    ConnectedMechanicsRigidWorldDiagnostics diagnostics;
    if (context == NULL || request == NULL || !context->rigid_published ||
        !context->sim_loop.paused || !connected_mechanics_sim_rigid_authoring_apply_request(
            &context->rigid_world, request, &candidate)) return false;
    if (context->project_session.document.mixed_scene_present) {
        if (!connected_mechanics_sim_workspace_mixed_scene_begin_rigid_draft(context)) return false;
        context->rigid_draft_world = candidate;
        context->rigid_draft_dirty = true;
        if (!connected_mechanics_sim_workspace_mixed_scene_apply_rigid_draft(context)) {
            (void)connected_mechanics_sim_workspace_mixed_scene_revert_rigid_draft(context);
            context->rigid_draft_dirty = false;
            return false;
        }
        connected_mechanics_sim_command_note_applied(context);
        return true;
    }
    if (!connected_mechanics_sim_rigid_world_reset(&candidate, &state, &diagnostics) ||
        !connected_mechanics_sim_rigid_sync_visual_proxy(context->dynamic_assembly.fixture_id,
            &candidate, &state, &context->dynamic_assembly, &context->dynamic_runtime)) return false;
    context->rigid_world = candidate;
    context->rigid_world_state = state;
    context->rigid_world_diagnostics = diagnostics;
    context->project_session.document.rigid_present = true;
    context->project_session.document.rigid_world = candidate;
    context->project_session.document.dynamic_assembly = context->dynamic_assembly;
    context->project_session.dirty = true;
    connected_mechanics_sim_command_note_applied(context);
    return true;
}

static bool set_rigid_draft_request(ConnectedMechanicsAppContext *context, const char *request) {
    ConnectedMechanicsRigidWorld candidate;
    if (context == NULL || request == NULL || !context->rigid_published || !context->rigid_edit_mode ||
        !context->sim_loop.paused || !connected_mechanics_sim_rigid_authoring_apply_request(
            &context->rigid_draft_world, request, &candidate)) return false;
    context->rigid_draft_world = candidate;
    context->rigid_draft_dirty = true;
    return true;
}

bool connected_mechanics_sim_workspace_set_rigid_draft_body(
    ConnectedMechanicsAppContext *context, uint32_t index,
    const ConnectedMechanicsRigidBodyDefinition *body) {
    char request[256];
    if (context == NULL || body == NULL || index >= context->rigid_draft_world.body_count ||
        strcmp(context->rigid_draft_world.bodies[index].id, body->id) != 0 ||
        !connected_mechanics_sim_rigid_authoring_build_body_request(body, request, sizeof(request))) return false;
    context->workspace.rigid_selected_body_index = index;
    return set_rigid_draft_request(context, request);
}

bool connected_mechanics_sim_workspace_set_rigid_draft_joint(
    ConnectedMechanicsAppContext *context, uint32_t index,
    const ConnectedMechanicsRigidJointDefinition *joint) {
    char request[256];
    if (context == NULL || joint == NULL || index >= context->rigid_draft_world.joint_count ||
        strcmp(context->rigid_draft_world.joints[index].id, joint->id) != 0 ||
        !connected_mechanics_sim_rigid_authoring_build_joint_request(joint, request, sizeof(request))) return false;
    context->workspace.rigid_selected_joint_index = index;
    return set_rigid_draft_request(context, request);
}

bool connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(
    ConnectedMechanicsAppContext *context,
    float wheel_delta) {
    float before;
    if (context == NULL || !context->workspace.initialized ||
        connected_mechanics_sim_mechanics_preset_count() == 0u) return false;
    before = context->workspace.dynamic_fixture_scroll_y;
    context->workspace.dynamic_fixture_scroll_y += wheel_delta;
    clamp_dynamic_fixture_scroll(context);
    return before != context->workspace.dynamic_fixture_scroll_y;
}

bool connected_mechanics_sim_workspace_update_dynamic_fixture_scroll_drag(
    ConnectedMechanicsAppContext *context,
    float y) {
    KitRenderRect viewport;
    KitRenderRect thumb;
    float maximum;
    float travel;
    if (context == NULL || !context->workspace.dynamic_fixture_scroll_drag_active ||
        !dynamic_fixture_scroll_thumb(context, &thumb)) return false;
    viewport = dynamic_fixture_list_viewport(context);
    maximum = dynamic_fixture_list_max_scroll(context);
    travel = viewport.height - thumb.height;
    if (travel > 0.0f && maximum > 0.0f) {
        context->workspace.dynamic_fixture_scroll_y =
            (y - context->workspace.dynamic_fixture_scroll_drag_offset_y - viewport.y) * maximum / travel;
        clamp_dynamic_fixture_scroll(context);
    }
    return true;
}

void connected_mechanics_sim_workspace_end_dynamic_fixture_scroll_drag(
    ConnectedMechanicsAppContext *context) {
    if (context != NULL) context->workspace.dynamic_fixture_scroll_drag_active = false;
}

bool connected_mechanics_sim_workspace_begin_dynamic_drag(
    ConnectedMechanicsAppContext *context,
    float x,
    float y) {
    ConnectedMechanicsDynamicHit hit;
    if (context == NULL || !context->workspace.initialized ||
        !context->dynamic_published || !context->dynamic_edit_mode || !context->sim_loop.paused ||
        context->viewport.inspection_3d_active) {
        return false;
    }
    if (!connected_mechanics_sim_workspace_dynamic_hit_at(context, x, y, &hit)) {
        return false;
    }
    return connected_mechanics_sim_workspace_consume_dynamic_hit(context, hit, x, y);
}

bool connected_mechanics_sim_workspace_consume_dynamic_hit(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsDynamicHit hit,
    float x,
    float y) {
    if (context == NULL || !context->workspace.initialized ||
        !context->dynamic_published || context->viewport.inspection_3d_active) {
        return false;
    }
    if (connected_mechanics_sim_mixed_edit_active(context)) return false;
    if (hit.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_LOAD_HANDLE) {
        if (!context->dynamic_edit_mode ||
            context->workspace.dynamic_selected_node_index != hit.index) return false;
        context->workspace.dynamic_drag_mode = CONNECTED_MECHANICS_DYNAMIC_DRAG_LOAD;
    } else if (hit.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTION_HANDLE) {
        if (!context->dynamic_edit_mode ||
            context->workspace.dynamic_selected_node_index != hit.index) return false;
        context->workspace.dynamic_drag_mode = CONNECTED_MECHANICS_DYNAMIC_DRAG_CONNECT;
    } else if (hit.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTION_HANDLE_DISABLED) {
        /* A disabled green handle is still an observable candidate, but it
         * deliberately cannot begin a no-op connector drag. */
        return context->dynamic_edit_mode &&
            context->workspace.dynamic_selected_node_index == hit.index;
    } else if (hit.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTOR) {
        /* A connector is selectable in both Inspect and Edit, but is not a
         * drag gizmo itself.  Keeping this branch in the common SDL consume
         * path matters: direct helper selection alone cannot make a rendered
         * spring reachable from a real pointer press. */
        context->workspace.dynamic_selected_node_index = UINT32_MAX;
        context->workspace.dynamic_selected_connector_index = hit.index;
        context->workspace.dynamic_drag_active = false;
        context->workspace.dynamic_drag_mode = CONNECTED_MECHANICS_DYNAMIC_DRAG_NONE;
        context->workspace.dynamic_connection_target_index = UINT32_MAX;
        context->workspace.dynamic_connection_available = false;
        return true;
    } else if (hit.kind == CONNECTED_MECHANICS_DYNAMIC_HIT_NODE) {
        /* First click selects a mass so its edit handles become observable;
         * the next press consumes the same node candidate to begin a move. */
        if (context->workspace.dynamic_selected_node_index != hit.index) {
            context->workspace.dynamic_selected_node_index = hit.index;
            context->workspace.dynamic_selected_connector_index = UINT32_MAX;
            context->workspace.dynamic_connection_available =
                connected_mechanics_sim_workspace_connection_available(context, hit.index);
            return true;
        }
        if (!context->dynamic_edit_mode) {
            context->workspace.dynamic_selected_connector_index = UINT32_MAX;
            return true;
        }
        context->workspace.dynamic_drag_mode = CONNECTED_MECHANICS_DYNAMIC_DRAG_MOVE_NODE;
    } else {
        return false;
    }
    context->workspace.dynamic_selected_node_index = hit.index;
    context->workspace.dynamic_selected_connector_index = UINT32_MAX;
    context->workspace.dynamic_connection_available =
        connected_mechanics_sim_workspace_connection_available(context, hit.index);
    context->workspace.dynamic_connection_target_index = UINT32_MAX;
    context->workspace.dynamic_drag_last_x = x;
    context->workspace.dynamic_drag_last_y = y;
    context->workspace.dynamic_drag_active = true;
    return true;
}

bool connected_mechanics_sim_workspace_select_dynamic_node_at(
    ConnectedMechanicsAppContext *context,
    float x,
    float y) {
    ConnectedMechanicsDynamicHit hit;
    if (context == NULL || !context->workspace.initialized ||
        !context->dynamic_published || context->viewport.inspection_3d_active) {
        return false;
    }
    if (!connected_mechanics_sim_workspace_dynamic_hit_at(context, x, y, &hit) ||
        hit.kind != CONNECTED_MECHANICS_DYNAMIC_HIT_NODE) return false;
    context->workspace.dynamic_selected_node_index = hit.index;
    context->workspace.dynamic_selected_connector_index = UINT32_MAX;
    context->workspace.dynamic_connection_available =
        connected_mechanics_sim_workspace_connection_available(context, hit.index);
    return true;
}

bool connected_mechanics_sim_workspace_select_dynamic_connector_at(
    ConnectedMechanicsAppContext *context,
    float x,
    float y) {
    ConnectedMechanicsDynamicHit hit;
    if (context == NULL || !context->workspace.initialized ||
        !context->dynamic_published) return false;
    if (!connected_mechanics_sim_workspace_dynamic_hit_at(context, x, y, &hit) ||
        hit.kind != CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTOR) return false;
    context->workspace.dynamic_selected_node_index = UINT32_MAX;
    context->workspace.dynamic_selected_connector_index = hit.index;
    return true;
}

bool connected_mechanics_sim_workspace_update_dynamic_drag(
    ConnectedMechanicsAppContext *context,
    float x,
    float y) {
    ConnectedMechanicsDynamicNode *node;
    ConnectedMechanicsDynamicRuntime runtime;
    double scale;
    if (context == NULL || !context->dynamic_edit_mode || !context->workspace.dynamic_drag_active ||
        context->workspace.dynamic_selected_node_index >= context->dynamic_draft_assembly.node_count ||
        context->viewport.inspection_3d_active) {
        return false;
    }
    scale = context->viewport.camera.scale_px_per_world_unit *
        context->viewport.device_scale;
    if (!isfinite(scale) || scale <= 1e-9) return false;
    node = &context->dynamic_draft_assembly.nodes[context->workspace.dynamic_selected_node_index];
    if (context->workspace.dynamic_drag_mode == CONNECTED_MECHANICS_DYNAMIC_DRAG_CONNECT) {
        uint32_t target_index;
        if (!connected_mechanics_sim_workspace_connection_target_at(
                context, context->workspace.dynamic_selected_node_index, x, y,
                &target_index)) return false;
        context->workspace.dynamic_connection_target_index = target_index;
        context->workspace.dynamic_drag_last_x = x;
        context->workspace.dynamic_drag_last_y = y;
        return true;
    }
    if (context->workspace.dynamic_drag_mode == CONNECTED_MECHANICS_DYNAMIC_DRAG_MOVE_NODE) {
        double previous_x = node->authored_x_m;
        double previous_y = node->authored_y_m;
        node->authored_x_m += ((double)x - context->workspace.dynamic_drag_last_x) / scale;
        node->authored_y_m -= ((double)y - context->workspace.dynamic_drag_last_y) / scale;
        constrain_dragged_node_connector_length(
            &context->dynamic_draft_assembly,
            context->workspace.dynamic_selected_node_index,
            previous_x,
            previous_y);
    } else if (context->workspace.dynamic_drag_mode == CONNECTED_MECHANICS_DYNAMIC_DRAG_LOAD) {
        node->external_force_x_n += ((double)x - context->workspace.dynamic_drag_last_x) * 20.0 / scale;
        node->external_force_y_n -= ((double)y - context->workspace.dynamic_drag_last_y) * 20.0 / scale;
    }
    context->workspace.dynamic_drag_last_x = x;
    context->workspace.dynamic_drag_last_y = y;
    (void)snprintf(
        context->dynamic_draft_assembly.fixture_id,
        sizeof(context->dynamic_draft_assembly.fixture_id),
        "%s",
        "authored_custom_v1");
    if (!connected_mechanics_sim_dynamic_runtime_reset(&context->dynamic_draft_assembly, &runtime)) return false;
    context->dynamic_draft_runtime = runtime;
    context->dynamic_draft_dirty = true;
    return true;
}

void connected_mechanics_sim_workspace_end_dynamic_drag(
    ConnectedMechanicsAppContext *context) {
    if (context != NULL) {
        if (context->dynamic_edit_mode && context->workspace.dynamic_drag_mode == CONNECTED_MECHANICS_DYNAMIC_DRAG_CONNECT &&
            context->workspace.dynamic_selected_node_index < context->dynamic_draft_assembly.node_count &&
            context->dynamic_draft_assembly.connector_count < CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY) {
            uint32_t target_index;
            if (connected_mechanics_sim_workspace_connection_target_at(
                    context, context->workspace.dynamic_selected_node_index,
                    context->workspace.dynamic_drag_last_x,
                    context->workspace.dynamic_drag_last_y, &target_index) &&
                target_index != UINT32_MAX) {
                ConnectedMechanicsDynamicAssembly candidate = context->dynamic_draft_assembly;
                ConnectedMechanicsSpringDamper *connector = &candidate.connectors[candidate.connector_count];
                const ConnectedMechanicsDynamicNode *a = &candidate.nodes[context->workspace.dynamic_selected_node_index];
                const ConnectedMechanicsDynamicNode *b = &candidate.nodes[target_index];
                size_t serial = candidate.connector_count + 1u;
                do {
                    (void)snprintf(connector->id, sizeof(connector->id), "spring_%zu", serial++);
                } while (connected_mechanics_sim_dynamic_find_connector(&candidate, connector->id, NULL));
                connector->node_a_index = context->workspace.dynamic_selected_node_index;
                connector->node_b_index = target_index;
                connector->rest_length_m = hypot(b->authored_x_m - a->authored_x_m, b->authored_y_m - a->authored_y_m);
                connector->stiffness_n_per_m = 35.0;
                connector->damping_n_s_per_m = 1.4;
                connector->extension_limit_m = 1.5;
                candidate.connector_count += 1u;
                (void)snprintf(candidate.fixture_id, sizeof(candidate.fixture_id), "%s", "authored_custom_v1");
                if (connected_mechanics_sim_dynamic_runtime_reset(&candidate, &context->dynamic_draft_runtime)) {
                    context->dynamic_draft_assembly = candidate;
                    context->dynamic_draft_dirty = true;
                }
            }
        }
        context->workspace.dynamic_drag_active = false;
        context->workspace.dynamic_drag_mode = CONNECTED_MECHANICS_DYNAMIC_DRAG_NONE;
        context->workspace.dynamic_connection_target_index = UINT32_MAX;
        context->workspace.dynamic_connection_available =
            context->dynamic_edit_mode &&
                context->workspace.dynamic_selected_node_index <
                    context->dynamic_draft_assembly.node_count &&
            connected_mechanics_sim_workspace_connection_available(
                context, context->workspace.dynamic_selected_node_index);
        (void)connected_mechanics_sim_workspace_clear_dynamic_hover(context);
    }
}
