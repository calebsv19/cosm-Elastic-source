#ifndef CONNECTED_MECHANICS_SIM_WORKSPACE_MIXED_SCENE_H
#define CONNECTED_MECHANICS_SIM_WORKSPACE_MIXED_SCENE_H

#include <stdbool.h>
#include <stdint.h>

#include "connected_mechanics_sim/app/app_context.h"

/* K15 owns the app-local bridge between a K13 rigid draft and the K14
 * canonical project source.  It never adds solver semantics. */
bool connected_mechanics_sim_workspace_mixed_scene_document_current(
    const ConnectedMechanicsProjectDocument *document, uint64_t *digest_out);
bool connected_mechanics_sim_workspace_mixed_scene_begin_rigid_draft(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_workspace_mixed_scene_apply_rigid_draft(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_workspace_mixed_scene_revert_rigid_draft(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_workspace_mixed_scene_begin_dynamic_candidate(
    ConnectedMechanicsAppContext *context,
    const ConnectedMechanicsMixedScene2D *candidate_scene);
bool connected_mechanics_sim_workspace_mixed_scene_apply_dynamic_candidate(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_workspace_mixed_scene_revert_dynamic_candidate(
    ConnectedMechanicsAppContext *context);

#endif
