#include "connected_mechanics_sim/workspace/workspace_mixed_scene.h"

#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid_presentation.h"
#include "connected_mechanics_sim/runtime/commands.h"

#include <string.h>

bool connected_mechanics_sim_workspace_mixed_scene_document_current(
    const ConnectedMechanicsProjectDocument *document, uint64_t *digest_out) {
    ConnectedMechanicsDynamicAssembly dynamic;
    ConnectedMechanicsRigidWorld rigid;
    bool rigid_present;
    uint64_t digest;
    if (document == NULL || !document->mixed_scene_present ||
        !connected_mechanics_sim_mixed_scene2d_compile(&document->mixed_scene,
            &dynamic, &rigid, &rigid_present) ||
        memcmp(&dynamic, &document->dynamic_assembly, sizeof(dynamic)) != 0 ||
        rigid_present != document->rigid_present ||
        (rigid_present && memcmp(&rigid, &document->rigid_world,
            sizeof(rigid)) != 0) ||
        (digest = connected_mechanics_sim_mixed_scene2d_digest(
            &document->mixed_scene)) == 0u) return false;
    if (digest_out != NULL) *digest_out = digest;
    return true;
}

bool connected_mechanics_sim_workspace_mixed_scene_begin_rigid_draft(
    ConnectedMechanicsAppContext *context) {
    uint64_t digest;
    if (context == NULL || !context->project_session.document.mixed_scene_present ||
        !context->sim_loop.paused || context->rigid_edit_mode ||
        !connected_mechanics_sim_workspace_mixed_scene_document_current(
            &context->project_session.document, &digest) ||
        memcmp(&context->rigid_world,
            &context->project_session.document.rigid_world,
            sizeof(context->rigid_world)) != 0) return false;
    context->rigid_draft_mixed_scene = context->project_session.document.mixed_scene;
    context->rigid_draft_mixed_scene_digest = digest;
    context->rigid_draft_mixed_scene_present = true;
    context->rigid_draft_world = context->rigid_world;
    return true;
}

bool connected_mechanics_sim_workspace_mixed_scene_apply_rigid_draft(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsMixedScene2D candidate_scene;
    ConnectedMechanicsDynamicAssembly source_dynamic;
    ConnectedMechanicsDynamicAssembly proxy_dynamic;
    ConnectedMechanicsDynamicRuntime proxy_runtime;
    ConnectedMechanicsRigidWorld source_rigid;
    ConnectedMechanicsRigidWorldState state;
    ConnectedMechanicsRigidWorldDiagnostics diagnostics;
    uint64_t digest;
    bool rigid_present;
    if (context == NULL || !context->rigid_draft_mixed_scene_present ||
        !context->rigid_draft_dirty || !context->sim_loop.paused ||
        !connected_mechanics_sim_workspace_mixed_scene_document_current(
            &context->project_session.document, &digest) ||
        digest != context->rigid_draft_mixed_scene_digest) return false;
    candidate_scene = context->rigid_draft_mixed_scene;
    candidate_scene.rigid = context->rigid_draft_world;
    if (!connected_mechanics_sim_mixed_scene2d_compile(&candidate_scene,
            &source_dynamic, &source_rigid, &rigid_present) || !rigid_present ||
        !connected_mechanics_sim_rigid_world_reset(&source_rigid, &state,
            &diagnostics) || !connected_mechanics_sim_rigid_sync_visual_proxy(
            source_dynamic.fixture_id, &source_rigid, &state, &proxy_dynamic,
            &proxy_runtime)) return false;
    context->rigid_world = source_rigid;
    context->rigid_world_state = state;
    context->rigid_world_diagnostics = diagnostics;
    context->dynamic_assembly = proxy_dynamic;
    context->dynamic_runtime = proxy_runtime;
    context->project_session.document.mixed_scene = candidate_scene;
    context->project_session.document.dynamic_assembly = source_dynamic;
    context->project_session.document.rigid_world = source_rigid;
    context->project_session.document.rigid_present = true;
    context->project_session.document.mixed_scene_present = true;
    context->project_session.dirty = true;
    context->rigid_draft_mixed_scene_present = false;
    context->rigid_draft_mixed_scene_digest = 0u;
    return true;
}

bool connected_mechanics_sim_workspace_mixed_scene_revert_rigid_draft(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL || !context->rigid_draft_mixed_scene_present ||
        !connected_mechanics_sim_mixed_scene2d_validate(
            &context->rigid_draft_mixed_scene)) return false;
    /* Restore the exact copied K14 source, never a regenerated equivalent. */
    context->rigid_draft_world = context->rigid_draft_mixed_scene.rigid;
    context->rigid_draft_mixed_scene_present = false;
    context->rigid_draft_mixed_scene_digest = 0u;
    return true;
}

static bool dynamic_document_current(const ConnectedMechanicsAppContext *context,
                                     uint64_t *digest_out) {
    if (context == NULL || context->rigid_published ||
        !connected_mechanics_sim_dynamic_assembly_validate(&context->dynamic_assembly)) return false;
    if (context->project_session.document.mixed_scene_present) {
        return connected_mechanics_sim_workspace_mixed_scene_document_current(
            &context->project_session.document, digest_out) &&
            !context->project_session.document.rigid_present;
    }
    if (context->project_session.document.rigid_present ||
        !connected_mechanics_sim_dynamic_assembly_validate(
            &context->project_session.document.dynamic_assembly) ||
        memcmp(&context->dynamic_assembly,
            &context->project_session.document.dynamic_assembly,
            sizeof(context->dynamic_assembly)) != 0) return false;
    if (digest_out != NULL) *digest_out = 0u;
    return true;
}

bool connected_mechanics_sim_workspace_mixed_scene_begin_dynamic_candidate(
    ConnectedMechanicsAppContext *context,
    const ConnectedMechanicsMixedScene2D *candidate_scene) {
    ConnectedMechanicsDynamicAssembly candidate_dynamic;
    ConnectedMechanicsRigidWorld candidate_rigid;
    ConnectedMechanicsCompiledWorld candidate_world;
    ConnectedMechanicsWorldState candidate_world_state;
    ConnectedMechanicsWorldScratch candidate_world_scratch;
    ConnectedMechanicsWorldDiagnostics candidate_world_diagnostics;
    ConnectedMechanicsDynamicRuntime candidate_runtime;
    uint64_t base_digest;
    bool rigid_present;
    if (context == NULL || candidate_scene == NULL || !context->dynamic_edit_mode ||
        !context->sim_loop.paused || !dynamic_document_current(context, &base_digest) ||
        !connected_mechanics_sim_mixed_scene2d_compile(candidate_scene,
            &candidate_dynamic, &candidate_rigid, &rigid_present) || rigid_present ||
        !connected_mechanics_sim_world_runtime_reset(&candidate_dynamic,
            &candidate_world, &candidate_world_state, &candidate_world_scratch,
            &candidate_runtime, &candidate_world_diagnostics)) return false;
    context->dynamic_draft_mixed_scene = *candidate_scene;
    context->dynamic_draft_mixed_scene_present = true;
    context->dynamic_draft_base_mixed_scene_digest = base_digest;
    context->dynamic_draft_assembly = candidate_dynamic;
    context->dynamic_draft_runtime = candidate_runtime;
    context->dynamic_draft_dirty = true;
    return true;
}

bool connected_mechanics_sim_workspace_mixed_scene_apply_dynamic_candidate(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsDynamicAssembly candidate_dynamic;
    ConnectedMechanicsRigidWorld candidate_rigid;
    ConnectedMechanicsCompiledWorld candidate_world;
    ConnectedMechanicsWorldState candidate_world_state;
    ConnectedMechanicsWorldScratch candidate_world_scratch;
    ConnectedMechanicsWorldDiagnostics candidate_world_diagnostics;
    ConnectedMechanicsDynamicRuntime candidate_runtime;
    uint64_t current_digest;
    bool rigid_present;
    if (context == NULL || !context->dynamic_edit_mode || !context->dynamic_draft_dirty ||
        !context->dynamic_draft_mixed_scene_present || !context->sim_loop.paused ||
        !dynamic_document_current(context, &current_digest) ||
        current_digest != context->dynamic_draft_base_mixed_scene_digest ||
        !connected_mechanics_sim_mixed_scene2d_compile(
            &context->dynamic_draft_mixed_scene, &candidate_dynamic,
            &candidate_rigid, &rigid_present) || rigid_present ||
        !connected_mechanics_sim_world_runtime_reset(&candidate_dynamic,
            &candidate_world, &candidate_world_state, &candidate_world_scratch,
            &candidate_runtime, &candidate_world_diagnostics)) return false;
    context->dynamic_assembly = candidate_dynamic;
    context->dynamic_runtime = candidate_runtime;
    context->dynamic_world = candidate_world;
    context->dynamic_world_state = candidate_world_state;
    context->dynamic_world_scratch = candidate_world_scratch;
    context->dynamic_world_diagnostics = candidate_world_diagnostics;
    context->project_session.document.mixed_scene = context->dynamic_draft_mixed_scene;
    context->project_session.document.mixed_scene_present = true;
    context->project_session.document.dynamic_assembly = candidate_dynamic;
    context->project_session.document.rigid_present = false;
    memset(&context->project_session.document.rigid_world, 0,
        sizeof(context->project_session.document.rigid_world));
    context->project_session.dirty = true;
    context->dynamic_draft_mixed_scene_present = false;
    context->dynamic_draft_base_mixed_scene_digest = 0u;
    connected_mechanics_sim_command_note_applied(context);
    return true;
}

void connected_mechanics_sim_workspace_mixed_scene_revert_dynamic_candidate(
    ConnectedMechanicsAppContext *context) {
    if (context == NULL) return;
    context->dynamic_draft_mixed_scene_present = false;
    context->dynamic_draft_base_mixed_scene_digest = 0u;
    memset(&context->dynamic_draft_mixed_scene, 0,
        sizeof(context->dynamic_draft_mixed_scene));
}
