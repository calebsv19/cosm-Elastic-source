#include "connected_mechanics_sim/live3d/live3d.h"
#include "connected_mechanics_sim/review/review.h"
#include "connected_mechanics_sim/workspace/workspace_mixed_editor.h"
#include "connected_mechanics_sim/mechanics/mechanics_coupling.h"
#include "connected_mechanics_sim/render/render_pipeline.h"

#include "connected_mechanics_sim/workspace/workspace_mixed_scene.h"

#include "connected_mechanics_sim/workspace/workspace.h"

#include "connected_mechanics_sim/session/session.h"
#include "connected_mechanics_sim/control/control.h"
#include "connected_mechanics_sim/world2d/world2d_presets.h"
#include <stdio.h>
#include <string.h>

bool connected_mechanics_sim_render_update(
    ConnectedMechanicsAppContext *context,
    uint32_t width,
    uint32_t height) {
    ConnectedMechanicsRenderPipelineState *pipeline;
    ConnectedMechanicsWorkspaceState *workspace;
    ConnectedMechanicsFrameSnapshot *snapshot;
    uint64_t sequence;

    if (context == NULL || !context->render_pipeline.initialized ||
        !connected_mechanics_sim_workspace_layout(context, width, height)) {
        return false;
    }
    pipeline = &context->render_pipeline;
    workspace = &context->workspace;
    if (context->render_pipeline.vulkan_attached)
        vk_renderer_set_logical_size(&context->backend.renderer, (float)width, (float)height);
    if (!cms_ui_controls_sync(context)) return false;
    snapshot = &pipeline->snapshot;
    sequence = snapshot->sequence + 1u;
    memset(snapshot, 0, sizeof(*snapshot));
    snapshot->sequence = sequence;
    cms_review_copy(context,&snapshot->review);
    cms_live3d_view(context->live3d,&snapshot->live3d);snapshot->live3d.preset=context->live3d_preset;
    snapshot->live3d_editor=context->live3d_editor;
    cms_ui_controls_paint(context, &snapshot->ordinary);
    (void)connected_mechanics_sim_session_read(context, &snapshot->session);
    snapshot->session.render_sequence = sequence;
    cms_control_summary(context,snapshot->agent_control,sizeof(snapshot->agent_control));
    if(context->world2d_owner&&!context->live3d){
        if(!cms_world2d_view_copy(context->world2d_owner,&snapshot->world2d)||snapshot->world2d.accepted.accepted_tick!=context->sim_loop.tick_index)return false;
        snapshot->world2d.attempt=context->world2d_attempt;snapshot->world2d.controls=context->world2d_controls;
        const CmsWorld2DPreset *preset=cms_world2d_preset_find(context->world2d_preset_id);
        if(preset){
            snprintf(snapshot->world2d.preset_id,sizeof(snapshot->world2d.preset_id),"%s",preset->id);
            snprintf(snapshot->world2d.description,sizeof(snapshot->world2d.description),"%s",preset->description);
            snprintf(snapshot->world2d.observation,sizeof(snapshot->world2d.observation),"%s",preset->observation);
            snprintf(snapshot->world2d.edit_hint,sizeof(snapshot->world2d.edit_hint),"%s",preset->edit_hint);
        }
        snprintf(snapshot->world2d.label,sizeof(snapshot->world2d.label),"%s",context->world2d_label);
    }
    snapshot->tick_index = context->sim_loop.tick_index;
    snapshot->layout_revision = workspace->diagnostics.layout_revision;
    snapshot->width_px = width;
    snapshot->height_px = height;
    snapshot->pane_count = workspace->pane_count;
    snapshot->splitter_count = workspace->splitter_count;
    memcpy(snapshot->panes, workspace->panes, sizeof(snapshot->panes));
    memcpy(snapshot->splitters, workspace->splitter_hits, sizeof(snapshot->splitters));
    snapshot->pane_style = workspace->pane_style;
    snapshot->paused = context->sim_loop.paused;
    snapshot->run_state = context->command_system.run_state;
    snapshot->frame_stage = context->command_system.frame_stage;
    snapshot->applied_revision = context->command_system.applied_revision;
    snapshot->saved_revision = context->command_system.saved_revision;
    snapshot->running_revision = context->command_system.running_revision;
    (void)snprintf(
        snapshot->command_message,
        sizeof(snapshot->command_message),
        "%s",
        context->command_system.message);
    snapshot->empty_project = workspace->empty_project;
    snapshot->diagnostics_visible = workspace->diagnostics_visible;
    snapshot->diagnostics_overlay_mode = workspace->diagnostics_overlay_mode;
    snapshot->hover_active = workspace->splitter.hover_active != 0;
    snapshot->drag_active = workspace->splitter.drag_active != 0;
    snapshot->mechanics_published = context->mechanics_published;
    snapshot->selected_experiment_index =
        context->workspace.selected_experiment_index;
    snapshot->mechanics_model = context->project_session.document.mechanics_model;
    snapshot->mechanics_comparison = context->mechanics_comparison;
    snapshot->dynamic_published = context->dynamic_published;
    snapshot->experiment_available=cms_control_native_source_available(context);
    cms_control_capacity(context,snapshot->experiment_capacity,sizeof(snapshot->experiment_capacity));
    snprintf(snapshot->experiment_identity,sizeof(snapshot->experiment_identity),"Accepted tick %llu | %.6g s",(unsigned long long)context->sim_loop.tick_index,context->sim_loop.simulation_time_seconds);
    snapshot->experiment_visible=context->experiment_ui.visible;
    snapshot->experiment_draft=context->experiment_ui.draft;
    snapshot->experiment_comparison_visible=context->experiment_ui.comparison;
    snapshot->experiment_focused=context->experiment_ui.draft?context->experiment_ui.focused:-1;
    snapshot->experiment_field_count=cms_experiment_fields(context->experiment_ui.draft?&context->experiment_ui.candidate:&context->project_session.document,snapshot->experiment_fields);
    snprintf(snapshot->experiment_input,sizeof(snapshot->experiment_input),"%s",context->experiment_ui.input);
    snprintf(snapshot->experiment_message,sizeof(snapshot->experiment_message),"%s",context->experiment_ui.message);
    snapshot->experiment_comparison_count=cms_control_comparison_rows(context,snapshot->experiment_comparison);
    snapshot->dynamic_edit_mode = context->dynamic_edit_mode;
    snapshot->dynamic_draft_dirty = context->dynamic_draft_dirty;
    snapshot->dynamic_assembly = context->dynamic_edit_mode
        ? context->dynamic_draft_assembly : context->dynamic_assembly;
    snapshot->dynamic_runtime = context->dynamic_edit_mode
        ? context->dynamic_draft_runtime : context->dynamic_runtime;
    snapshot->dynamic_world = context->dynamic_world;
    snapshot->dynamic_world_state = context->dynamic_world_state;
    snapshot->dynamic_world_scratch = context->dynamic_world_scratch;
    snapshot->dynamic_world_diagnostics = context->dynamic_world_diagnostics;
    snapshot->rigid_published = context->rigid_published;
    if(snapshot->dynamic_published && !snapshot->rigid_published && !context->scalable_cloth_active && !context->cloth3d_active)
        (void)connected_mechanics_sim_energy_measure(&snapshot->dynamic_assembly,snapshot->dynamic_runtime.nodes,
            snapshot->dynamic_assembly.node_count,&snapshot->particle_energy);
    snapshot->coupled=connected_mechanics_sim_coupling_active(context);
    snapshot->mixed_contact_mode=snapshot->coupled ? context->project_session.document.mixed_scene.contact_mode : 0;
    snapshot->mixed_edge_friction=snapshot->mixed_contact_mode==3 ? context->project_session.document.mixed_scene.edge_friction : 0;
    snapshot->boundary_edge_count=snapshot->mixed_contact_mode>=2 ? context->project_session.document.mixed_scene.boundary_edge_count : 0;
    if(snapshot->boundary_edge_count)memcpy(snapshot->boundary_edges,context->project_session.document.mixed_scene.boundary_edges,sizeof(snapshot->boundary_edges));
    snapshot->scalable_cloth_active = context->scalable_cloth_active;
    snapshot->cloth3d_active=context->cloth3d_active;
    if(context->cloth3d_active)snapshot->cloth3d_world=context->cloth3d_world;
    snapshot->simulation_time_seconds = context->sim_loop.simulation_time_seconds;
    snapshot->time_diagnostics = context->time_diagnostics;
    snapshot->advance_diagnostics = context->advance_diagnostics;
    if (snapshot->scalable_cloth_active) {
        const ConnectedMechanicsScalableClothRenderView *view =
            connected_mechanics_sim_scalable_cloth_render_snapshot(
                &context->scalable_cloth_publisher);
        if (view == NULL) return false;
        snapshot->scalable_cloth_view = *view;
    }
    snapshot->rigid_edit_mode = context->rigid_edit_mode;
    snapshot->rigid_draft_dirty = context->rigid_draft_dirty;
    snapshot->mixed_scene_present = context->project_session.document.mixed_scene_present;
    snapshot->mixed_scene_current = connected_mechanics_sim_workspace_mixed_scene_document_current(
        &context->project_session.document, &snapshot->mixed_scene_digest);
    if (context->dynamic_edit_mode && context->dynamic_draft_mixed_scene_present) {
        connected_mechanics_sim_mixed_scene2d_readback(
            &context->dynamic_draft_mixed_scene, true, false,
            &snapshot->mixed_scene_readback);
    } else if (context->project_session.document.mixed_scene_present) {
        connected_mechanics_sim_mixed_scene2d_readback(
            &context->project_session.document.mixed_scene, false,
            snapshot->mixed_scene_current, &snapshot->mixed_scene_readback);
    } else {
        connected_mechanics_sim_mixed_scene2d_readback(
            NULL, false, false, &snapshot->mixed_scene_readback);
    }
    snapshot->rigid_world = context->rigid_edit_mode ? context->rigid_draft_world : context->rigid_world;
    snapshot->rigid_world_state = context->rigid_world_state;
    snapshot->rigid_world_diagnostics = context->rigid_world_diagnostics;
    /* A draft has no runtime authority, but its immutable preview must be
     * derived from the same candidate definition rather than stale live pose. */
    if (snapshot->rigid_edit_mode && !connected_mechanics_sim_rigid_world_reset(
            &snapshot->rigid_world, &snapshot->rigid_world_state,
            &snapshot->rigid_world_diagnostics)) return false;
    if (connected_mechanics_sim_mixed_edit_active(context)) {
        const ConnectedMechanicsMixedScene2D *draft=&context->dynamic_draft_mixed_scene;
        snapshot->mixed_contact_mode=draft->contact_mode;
        snapshot->mixed_edge_friction=draft->edge_friction;
        snapshot->boundary_edge_count=draft->boundary_edge_count;
        memcpy(snapshot->boundary_edges,draft->boundary_edges,sizeof(snapshot->boundary_edges));
        snapshot->rigid_world=draft->rigid;
        if(!connected_mechanics_sim_rigid_world_reset(&snapshot->rigid_world,&snapshot->rigid_world_state,
            &snapshot->rigid_world_diagnostics))return false;
    }
    snapshot->rigid_selected_body_index = context->workspace.rigid_selected_body_index;
    snapshot->rigid_selected_joint_index = context->workspace.rigid_selected_joint_index;
    snapshot->dynamic_selected_node_index =
        context->workspace.dynamic_selected_node_index;
    snapshot->dynamic_selected_connector_index =
        context->workspace.dynamic_selected_connector_index;
    snapshot->dynamic_hover = context->workspace.dynamic_hover;
    snapshot->dynamic_hovered_spring_property =
        context->workspace.dynamic_hovered_spring_property;
    snapshot->dynamic_dragged_spring_property =
        context->workspace.dynamic_dragged_spring_property;
    snapshot->hovered_control = context->workspace.hovered_control;
    snapshot->pressed_control = context->workspace.pressed_control;
    snapshot->dynamic_drag_active = context->workspace.dynamic_drag_active;
    snapshot->dynamic_drag_mode = context->workspace.dynamic_drag_mode;
    snapshot->dynamic_drag_last_x = context->workspace.dynamic_drag_last_x;
    snapshot->dynamic_drag_last_y = context->workspace.dynamic_drag_last_y;
    snapshot->dynamic_fixture_collapsed_groups = workspace->dynamic_fixture_collapsed_groups;
    snapshot->dynamic_fixture_original_collapsed =
        context->workspace.dynamic_fixture_original_collapsed;
    snapshot->dynamic_fixture_advanced_collapsed =
        context->workspace.dynamic_fixture_advanced_collapsed;
    snapshot->dynamic_fixture_scroll_y = context->workspace.dynamic_fixture_scroll_y;
    snapshot->dynamic_fixture_scroll_drag_active =
        context->workspace.dynamic_fixture_scroll_drag_active;
    snapshot->dynamic_force_handle_visible =
        connected_mechanics_sim_workspace_force_handle_position(
            context,
            snapshot->dynamic_selected_node_index,
            &snapshot->dynamic_force_handle_x,
            &snapshot->dynamic_force_handle_y);
    snapshot->dynamic_connection_target_index =
        context->workspace.dynamic_connection_target_index;
    snapshot->dynamic_connection_available =
        context->workspace.dynamic_connection_available;
    for (uint32_t control = 0u;
         control < CONNECTED_MECHANICS_WORKSPACE_CONTROL_COUNT;
         ++control) {
        snapshot->control_enabled[control] =
            connected_mechanics_sim_workspace_control_enabled(
                context, (ConnectedMechanicsWorkspaceControl)control);
    }
    snapshot->hover_node_index = workspace->splitter.hover_hit.node_index;
    snapshot->drag_node_index = workspace->splitter.drag_hit.node_index;
    snapshot->viewport.camera = context->viewport.camera;
    /* Live3D geometry uses ordinary logical pane coordinates. The renderer
     * applies drawable scaling; multiplying here too crops the Retina view. */
    snapshot->viewport.camera.scale_px_per_world_unit *=
        context->live3d ? 1.0 : context->viewport.device_scale;
    memcpy(
        snapshot->viewport.nodes,
        context->viewport.nodes,
        sizeof(snapshot->viewport.nodes));
    memcpy(
        snapshot->viewport.members,
        context->viewport.members,
        sizeof(snapshot->viewport.members));
    snapshot->viewport.hovered_key = context->viewport.hovered_key;
    snapshot->viewport.selected_key = context->viewport.selected_key;
    snapshot->viewport.device_scale = context->viewport.device_scale;
    snapshot->viewport.inspection_3d_active =
        context->viewport.inspection_3d_active;
    if(context->live3d){snapshot->dynamic_published=true;snapshot->rigid_published=false;snapshot->cloth3d_active=false;snapshot->scalable_cloth_active=false;snapshot->mechanics_published=false;}
    pipeline->diagnostics.updates += 1u;
    pipeline->diagnostics.snapshot_valid = true;
    pipeline->diagnostics.frame_derived = false;
    return true;
}
