#ifndef CONNECTED_MECHANICS_SIM_WORKSPACE_DYNAMIC_HIT_H
#define CONNECTED_MECHANICS_SIM_WORKSPACE_DYNAMIC_HIT_H

#include <stdbool.h>

#include "connected_mechanics_sim/app/app_context.h"

/* A dynamic hit is a rendered-space observation only. It neither selects nor
 * mutates the draft; press routing consumes the same result separately. */
bool connected_mechanics_sim_workspace_dynamic_hit_at(
    const ConnectedMechanicsAppContext *context,
    float x,
    float y,
    ConnectedMechanicsDynamicHit *out_hit);

/* Connection targets are movable, distinct, and not already joined by a
 * spring.  The same predicate drives disabled-handle feedback, preview, and
 * release-time connector creation. */
bool connected_mechanics_sim_workspace_connection_available(
    const ConnectedMechanicsAppContext *context,
    uint32_t source_index);
bool connected_mechanics_sim_workspace_connection_target_at(
    const ConnectedMechanicsAppContext *context,
    uint32_t source_index,
    float x,
    float y,
    uint32_t *out_target_index);

/* The red force handle is derived from the same draft/applied force that the
 * solver consumes.  Rendering snapshots this result and hit testing calls it
 * directly, so release cannot make the visible endpoint disagree with the
 * next press target. */
bool connected_mechanics_sim_workspace_force_handle_position(
    const ConnectedMechanicsAppContext *context,
    uint32_t node_index,
    float *out_x,
    float *out_y);

bool connected_mechanics_sim_workspace_set_dynamic_hover(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsDynamicHit hit);

bool connected_mechanics_sim_workspace_clear_dynamic_hover(
    ConnectedMechanicsAppContext *context);

#endif
