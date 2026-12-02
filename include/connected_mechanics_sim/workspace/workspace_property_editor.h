#ifndef CONNECTED_MECHANICS_SIM_WORKSPACE_PROPERTY_EDITOR_H
#define CONNECTED_MECHANICS_SIM_WORKSPACE_PROPERTY_EDITOR_H

#include <stdbool.h>

#include "connected_mechanics_sim/mechanics/mechanics_types.h"
#include "connected_mechanics_sim/workspace/workspace_types.h"

typedef struct ConnectedMechanicsAppContext ConnectedMechanicsAppContext;

typedef struct ConnectedMechanicsSpringPropertyCandidate {
    ConnectedMechanicsSpringProperty property;
    KitRenderRect bounds;
} ConnectedMechanicsSpringPropertyCandidate;

const char *connected_mechanics_sim_workspace_spring_property_label(
    ConnectedMechanicsSpringProperty property);
bool connected_mechanics_sim_workspace_spring_property_candidate(
    const CorePaneLeafRect *pane,
    ConnectedMechanicsSpringProperty property,
    ConnectedMechanicsSpringPropertyCandidate *out_candidate);
bool connected_mechanics_sim_workspace_spring_property_candidate_at(
    const ConnectedMechanicsAppContext *context,
    float x,
    float y,
    ConnectedMechanicsSpringPropertyCandidate *out_candidate);
bool connected_mechanics_sim_workspace_spring_property_value_01(
    const ConnectedMechanicsDynamicAssembly *assembly,
    uint32_t connector_index,
    ConnectedMechanicsSpringProperty property,
    float *out_value_01);
bool connected_mechanics_sim_workspace_set_spring_property_hover(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsSpringProperty property);
bool connected_mechanics_sim_workspace_clear_spring_property_interaction(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_workspace_begin_spring_property_drag(
    ConnectedMechanicsAppContext *context,
    float x,
    float y);
bool connected_mechanics_sim_workspace_update_spring_property_drag(
    ConnectedMechanicsAppContext *context,
    float x,
    float y);
void connected_mechanics_sim_workspace_end_spring_property_drag(
    ConnectedMechanicsAppContext *context);
/* Rigid authoring is a paused draft-only form.  This single pointer boundary
 * owns both discrete controls and scalar sliders before routing through the
 * typed request transaction. */
bool connected_mechanics_sim_workspace_rigid_property_pointer(
    ConnectedMechanicsAppContext *context, float x, float y);

#endif
