#ifndef CONNECTED_MECHANICS_SIM_WORKSPACE_H
#define CONNECTED_MECHANICS_SIM_WORKSPACE_H

#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/workspace/workspace_dynamic_hit.h"
#include "connected_mechanics_sim/workspace/workspace_property_editor.h"
#include "connected_mechanics_sim/workspace/workspace_mixed_scene.h"
#include "connected_mechanics_sim/mechanics/mechanics_cloth.h"

bool connected_mechanics_sim_workspace_initialize(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_workspace_shutdown(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_workspace_layout(
    ConnectedMechanicsAppContext *context,
    uint32_t width,
    uint32_t height);
const CorePaneLeafRect *connected_mechanics_sim_workspace_pane(
    const ConnectedMechanicsAppContext *context,
    ConnectedMechanicsPaneId pane_id);
bool connected_mechanics_sim_workspace_hover_splitter(
    ConnectedMechanicsAppContext *context,
    float x,
    float y);
bool connected_mechanics_sim_workspace_begin_splitter_drag(
    ConnectedMechanicsAppContext *context,
    float x,
    float y);
bool connected_mechanics_sim_workspace_update_splitter_drag(
    ConnectedMechanicsAppContext *context,
    float x,
    float y);
void connected_mechanics_sim_workspace_end_splitter_drag(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_workspace_activate_control(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsWorkspaceControl control);
bool connected_mechanics_sim_workspace_control_enabled(
    const ConnectedMechanicsAppContext *context,
    ConnectedMechanicsWorkspaceControl control);
bool connected_mechanics_sim_workspace_select_experiment_at(
    ConnectedMechanicsAppContext *context,
    float x,
    float y);
bool connected_mechanics_sim_workspace_select_dynamic_fixture_at(
    ConnectedMechanicsAppContext *context,
    float x,
    float y);
bool connected_mechanics_sim_workspace_scroll_dynamic_fixture_list(
    ConnectedMechanicsAppContext *context,
    float wheel_delta);
bool connected_mechanics_sim_workspace_update_dynamic_fixture_scroll_drag(
    ConnectedMechanicsAppContext *context,
    float y);
void connected_mechanics_sim_workspace_end_dynamic_fixture_scroll_drag(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_workspace_begin_dynamic_drag(
    ConnectedMechanicsAppContext *context,
    float x,
    float y);
bool connected_mechanics_sim_workspace_consume_dynamic_hit(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsDynamicHit hit,
    float x,
    float y);
bool connected_mechanics_sim_workspace_select_dynamic_node_at(
    ConnectedMechanicsAppContext *context,
    float x,
    float y);
bool connected_mechanics_sim_workspace_select_dynamic_connector_at(
    ConnectedMechanicsAppContext *context,
    float x,
    float y);
bool connected_mechanics_sim_workspace_update_dynamic_drag(
    ConnectedMechanicsAppContext *context,
    float x,
    float y);
void connected_mechanics_sim_workspace_end_dynamic_drag(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_workspace_commit_dynamic_assembly(
    ConnectedMechanicsAppContext *context,
    const ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_workspace_apply_dynamic_authoring_request(
    ConnectedMechanicsAppContext *context,
    const char *request,
    ConnectedMechanicsAuthoringResult *authoring_result);
bool connected_mechanics_sim_workspace_apply_rigid_authoring_request(
    ConnectedMechanicsAppContext *context, const char *request);
bool connected_mechanics_sim_workspace_apply_composable_cloth_request(
    ConnectedMechanicsAppContext *context, const char *request,
    ConnectedMechanicsComposablePresetResult *result);
bool connected_mechanics_sim_workspace_set_rigid_draft_body(
    ConnectedMechanicsAppContext *context, uint32_t index,
    const ConnectedMechanicsRigidBodyDefinition *body);
bool connected_mechanics_sim_workspace_set_rigid_draft_joint(
    ConnectedMechanicsAppContext *context, uint32_t index,
    const ConnectedMechanicsRigidJointDefinition *joint);
bool connected_mechanics_sim_workspace_begin_dynamic_edit(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_workspace_apply_dynamic_draft(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_workspace_revert_dynamic_draft(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_workspace_render_null(
    ConnectedMechanicsAppContext *context,
    uint32_t width,
    uint32_t height);

#endif
