#include "connected_mechanics_sim/app/app.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "connected_mechanics_sim/session/session.h"
#include <stdlib.h>
#include "connected_mechanics_sim/mechanics/mechanics_coupling.h"
#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid_presentation.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/viewport/viewport.h"

#include "core_io.h"

#include <stdio.h>
#include <string.h>

#define CONNECTED_MECHANICS_PROJECT_TEXT_CAPACITY 65536u

static ConnectedMechanicsProjectResult session_result(
    ConnectedMechanicsProjectResultCode code,
    const char *message) {
    ConnectedMechanicsProjectResult result = {code, message};
    return result;
}

static ConnectedMechanicsProjectResult session_failure(
    ConnectedMechanicsProjectSession *session,
    ConnectedMechanicsProjectResultCode code,
    const char *message) {
    if (session != NULL) {
        session->diagnostics.last_code = code;
        session->diagnostics.failed_operation_count += 1u;
    }
    return session_result(code, message);
}

static bool copy_string(char *destination, size_t capacity, const char *source) {
    int written;
    if (destination == NULL || capacity == 0u || source == NULL) {
        return false;
    }
    written = snprintf(destination, capacity, "%s", source);
    return written >= 0 && (size_t)written < capacity;
}

static bool path_is_within(const char *path, const char *root) {
    size_t path_length;
    size_t root_length;
    if (path == NULL || root == NULL || path[0] != '/' || root[0] != '/') {
        return false;
    }
    path_length = strlen(path);
    root_length = strlen(root);
    while (root_length > 1u && root[root_length - 1u] == '/') {
        root_length -= 1u;
    }
    if (path_length < root_length) {
        return false;
    }
    return strncmp(path, root, root_length) == 0 &&
           (path_length == root_length || path[root_length] == '/');
}

static bool update_display_config(
    ConnectedMechanicsProjectSession *session) {
    return core_config_table_init(
               &session->display_config,
               session->config_backing,
               CONNECTED_MECHANICS_PROJECT_CONFIG_CAPACITY) &&
           core_config_set_string(
               &session->display_config,
               "project.units",
               session->document.units) &&
           core_config_set_double(
               &session->display_config,
               "world.scale",
               session->document.world_scale) &&
           core_config_set_string(
               &session->display_config,
               "display.theme",
               session->document.theme) &&
           core_config_set_bool(
               &session->display_config,
               "display.grid",
               session->document.grid_visible);
}

bool connected_mechanics_sim_project_session_initialize(
    ConnectedMechanicsProjectSession *session,
    const ConnectedMechanicsRootState *roots) {
    const char *project_root;
    if (session == NULL || roots == NULL) {
        return false;
    }
    project_root = connected_mechanics_sim_root_get(
        roots,
        CONNECTED_MECHANICS_ROOT_PROJECT);
    if (project_root == NULL || project_root[0] == '\0' ||
        roots->resource_root[0] == '\0') {
        return false;
    }
    memset(session, 0, sizeof(*session));
    if (!copy_string(
            session->project_root,
            sizeof(session->project_root),
            project_root) ||
        !copy_string(
            session->resource_root,
            sizeof(session->resource_root),
            roots->resource_root) ||
        !core_config_table_init(
            &session->display_config,
            session->config_backing,
            CONNECTED_MECHANICS_PROJECT_CONFIG_CAPACITY)) {
        return false;
    }
    session->diagnostics.last_code = CONNECTED_MECHANICS_PROJECT_OK;
    session->initialized = true;
    return true;
}

void connected_mechanics_sim_project_session_shutdown(
    ConnectedMechanicsProjectSession *session) {
    if (session == NULL) {
        return;
    }
    memset(session, 0, sizeof(*session));
}

ConnectedMechanicsProjectResult connected_mechanics_sim_project_new(
    ConnectedMechanicsProjectSession *session,
    const char *project_id) {
    if (session == NULL || !session->initialized || project_id == NULL ||
        project_id[0] == '\0' || strchr(project_id, '\n') != NULL ||
        strchr(project_id, '=') != NULL) {
        return session_failure(
            session,
            CONNECTED_MECHANICS_PROJECT_INVALID_ARGUMENT,
            "invalid new-project identity");
    }
    memset(&session->document, 0, sizeof(session->document));
    if (!copy_string(
            session->document.project_id,
            sizeof(session->document.project_id),
            project_id) ||
        !copy_string(
            session->document.units,
            sizeof(session->document.units),
            "SI") ||
        !copy_string(
            session->document.theme,
            sizeof(session->document.theme),
            "dark")) {
        return session_failure(
            session,
            CONNECTED_MECHANICS_PROJECT_RANGE_INVALID,
            "new-project identity exceeds the foundation schema");
    }
    session->document.schema_major = CONNECTED_MECHANICS_PROJECT_SCHEMA_MAJOR;
    session->document.schema_minor = CONNECTED_MECHANICS_PROJECT_SCHEMA_MINOR;
    session->document.world_scale = 1.0;
    session->document.camera_target_x = 2.0;
    session->document.camera_target_y = 0.0;
    session->document.camera_azimuth = 1.5707963267948966;
    session->document.camera_elevation = 1.5707963267948966;
    session->document.camera_scale = 82.0;
    session->document.left_ratio = 0.18;
    session->document.right_ratio = 0.78;
    session->document.bottom_ratio = 0.96;
    session->document.grid_visible = true;
    session->document.import_policy = CONNECTED_MECHANICS_IMPORT_NONE;
    connected_mechanics_sim_model_init(&session->document.mechanics_model);
    if (!connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(
            &session->document.dynamic_assembly)) {
        return session_result(CONNECTED_MECHANICS_PROJECT_INVALID_ARGUMENT,
                              "default dynamic assembly could not be created");
    }
    session->current_path[0] = '\0';
    session->loaded = true;
    session->dirty = true;
    session->diagnostics.new_count += 1u;
    session->diagnostics.last_code = CONNECTED_MECHANICS_PROJECT_OK;
    if (!update_display_config(session)) {
        return session_failure(
            session,
            CONNECTED_MECHANICS_PROJECT_RANGE_INVALID,
            "shared display config rejected project defaults");
    }
    return session_result(CONNECTED_MECHANICS_PROJECT_OK, "ok");
}

ConnectedMechanicsProjectResult connected_mechanics_sim_project_open(
    ConnectedMechanicsProjectSession *session,
    const char *path) {
    CoreBuffer buffer;
    ConnectedMechanicsProjectDocument parsed;
    ConnectedMechanicsProjectResult result;
    if (session == NULL || !session->initialized || path == NULL ||
        path[0] != '/') {
        return session_failure(
            session,
            CONNECTED_MECHANICS_PROJECT_INVALID_ARGUMENT,
            "project open path must be absolute");
    }
    memset(&buffer, 0, sizeof(buffer));
    if (core_io_read_all(path, &buffer).code != CORE_OK) {
        return session_failure(
            session,
            CONNECTED_MECHANICS_PROJECT_IO_FAILED,
            "project read failed");
    }
    result = connected_mechanics_sim_project_parse(
        buffer.data,
        buffer.size,
        &parsed);
    core_io_buffer_free(&buffer);
    if (result.code != CONNECTED_MECHANICS_PROJECT_OK) {
        return session_failure(session, result.code, result.message);
    }
    if (!copy_string(
            session->current_path,
            sizeof(session->current_path),
            path)) {
        return session_failure(
            session,
            CONNECTED_MECHANICS_PROJECT_RANGE_INVALID,
            "project path exceeds capacity");
    }
    session->document = parsed;
    session->loaded = true;
    session->dirty = false;
    session->diagnostics.open_count += 1u;
    session->diagnostics.last_code = CONNECTED_MECHANICS_PROJECT_OK;
    if (!update_display_config(session)) {
        return session_failure(
            session,
            CONNECTED_MECHANICS_PROJECT_RANGE_INVALID,
            "shared display config rejected loaded project");
    }
    return session_result(CONNECTED_MECHANICS_PROJECT_OK, "ok");
}

static ConnectedMechanicsProjectResult write_project(
    ConnectedMechanicsProjectSession *session,
    const char *path,
    bool save_as) {
    char text[CONNECTED_MECHANICS_PROJECT_TEXT_CAPACITY];
    size_t text_size = 0u;
    ConnectedMechanicsProjectResult result;
    if (session == NULL || !session->initialized || !session->loaded) {
        return session_failure(
            session,
            CONNECTED_MECHANICS_PROJECT_NO_ACTIVE_PROJECT,
            "no active project to save");
    }
    if (path == NULL || path[0] != '/' ||
        !path_is_within(path, session->project_root) ||
        path_is_within(path, session->resource_root)) {
        return session_failure(
            session,
            CONNECTED_MECHANICS_PROJECT_ROOT_IN_RESOURCES,
            "save target must be inside project_root and outside resources");
    }
    /* Parsed older schemas have explicit defaults. Upgrade the save candidate,
     * not the live session, so failed writes preserve the original document. */
    ConnectedMechanicsProjectDocument saved_document = session->document;
    saved_document.schema_major = CONNECTED_MECHANICS_PROJECT_SCHEMA_MAJOR;
    saved_document.schema_minor = saved_document.cloth3d_source_present?25u:CONNECTED_MECHANICS_PROJECT_SCHEMA_MINOR;
    result = connected_mechanics_sim_project_serialize(
        &saved_document,
        text,
        sizeof(text),
        &text_size);
    if (result.code != CONNECTED_MECHANICS_PROJECT_OK) {
        return session_failure(session, result.code, result.message);
    }
    if (core_io_write_all_atomic(path, text, text_size).code != CORE_OK) {
        return session_failure(
            session,
            CONNECTED_MECHANICS_PROJECT_IO_FAILED,
            "atomic project write failed");
    }
    if (!copy_string(
            session->current_path,
            sizeof(session->current_path),
            path)) {
        return session_failure(
            session,
            CONNECTED_MECHANICS_PROJECT_RANGE_INVALID,
            "saved project path exceeds capacity");
    }
    session->document = saved_document;
    session->dirty = false;
    session->diagnostics.atomic_write_count += 1u;
    if (save_as) {
        session->diagnostics.save_as_count += 1u;
    } else {
        session->diagnostics.save_count += 1u;
    }
    session->diagnostics.last_code = CONNECTED_MECHANICS_PROJECT_OK;
    return session_result(CONNECTED_MECHANICS_PROJECT_OK, "ok");
}

ConnectedMechanicsProjectResult connected_mechanics_sim_project_save(
    ConnectedMechanicsProjectSession *session) {
    if (session == NULL || session->current_path[0] == '\0') {
        return session_failure(
            session,
            CONNECTED_MECHANICS_PROJECT_NO_SAVE_PATH,
            "active project has no save path");
    }
    return write_project(session, session->current_path, false);
}

ConnectedMechanicsProjectResult connected_mechanics_sim_project_save_as(
    ConnectedMechanicsProjectSession *session,
    const char *path) {
    return write_project(session, path, true);
}

static void apply_loaded_presentation(ConnectedMechanicsAppContext *context) {
    const ConnectedMechanicsProjectDocument *document = &context->project_session.document;
    if (context->viewport.initialized) {
        context->viewport.inspection_camera.target.x = document->camera_target_x;
        context->viewport.inspection_camera.target.y = document->camera_target_y;
        context->viewport.inspection_camera.target.z = document->camera_target_z;
        context->viewport.inspection_camera.orientation.azimuth_rad =
            document->camera_azimuth;
        context->viewport.inspection_camera.orientation.elevation_rad =
            document->camera_elevation;
        context->viewport.inspection_camera.scale_px_per_world_unit =
            document->camera_scale;
        context->viewport.reset_camera = context->viewport.inspection_camera;
        context->viewport.inspection_3d_active = context->cloth3d_active;
        if(context->cloth3d_active){
            context->viewport.inspection_camera.max_scale_px_per_world_unit=5000;
            context->viewport.camera=context->viewport.inspection_camera;
            const CorePaneLeafRect *pane=connected_mechanics_sim_workspace_pane(context,CONNECTED_MECHANICS_PANE_CENTER);
            if(pane)(void)connected_mechanics_sim_viewport_fit(context,pane->rect.width,pane->rect.height);
            context->viewport.reset_camera=context->viewport.camera;
        } else (void)connected_mechanics_sim_viewport_2d_activate(context);
    }
    if (context->workspace.initialized) {
        context->workspace.nodes[3].ratio_01 = (float)document->left_ratio;
        context->workspace.nodes[5].ratio_01 = (float)document->right_ratio;
        context->workspace.nodes[2].ratio_01 = (float)document->bottom_ratio;
    }
}

static void apply_loaded_document(ConnectedMechanicsAppContext *context) {
    const ConnectedMechanicsProjectDocument *document =
        &context->project_session.document;
    ConnectedMechanicsDynamicAssembly mixed_dynamic;
    ConnectedMechanicsRigidWorld mixed_rigid;
    bool mixed_rigid_present;
    context->rigid_published = false;
    if (document->schema_minor >= 8u && document->mixed_scene_present &&
        connected_mechanics_sim_mixed_scene2d_compile(&document->mixed_scene,
            &mixed_dynamic, &mixed_rigid, &mixed_rigid_present) &&
        (!mixed_rigid_present || connected_mechanics_sim_rigid_world_reset(&mixed_rigid,
            &context->rigid_world_state, &context->rigid_world_diagnostics)) &&
        connected_mechanics_sim_world_runtime_reset(&mixed_dynamic,
            &context->dynamic_world, &context->dynamic_world_state,
            &context->dynamic_world_scratch, &context->dynamic_runtime,
            &context->dynamic_world_diagnostics)) {
        context->dynamic_assembly = mixed_dynamic;
        context->rigid_world = mixed_rigid;
        context->rigid_published = mixed_rigid_present;
        context->dynamic_published = true;
        context->dynamic_edit_mode = false;
        context->dynamic_draft_dirty = false;
        if(mixed_rigid_present && !connected_mechanics_sim_coupling_active(context)) (void)connected_mechanics_sim_rigid_sync_visual_proxy(
            mixed_dynamic.fixture_id, &context->rigid_world,
            &context->rigid_world_state, &context->dynamic_assembly,
            &context->dynamic_runtime);
        connected_mechanics_sim_command_note_applied(context);
        connected_mechanics_sim_command_note_saved(context);
    } else if (document->schema_minor >= 6u && document->rigid_present &&
        connected_mechanics_sim_rigid_world_reset(&document->rigid_world,
            &context->rigid_world_state, &context->rigid_world_diagnostics)) {
        context->rigid_world = document->rigid_world;
        context->rigid_published = true;
    }
    if (!document->mixed_scene_present && context->rigid_published &&
        connected_mechanics_sim_rigid_sync_visual_proxy(document->dynamic_assembly.fixture_id,
            &context->rigid_world, &context->rigid_world_state, &context->dynamic_assembly,
            &context->dynamic_runtime)) {
        context->dynamic_published = true;
        context->dynamic_edit_mode = false;
        context->dynamic_draft_dirty = false;
        connected_mechanics_sim_command_note_applied(context);
        connected_mechanics_sim_command_note_saved(context);
    } else if (!document->mixed_scene_present && document->schema_minor >= 2u &&
        connected_mechanics_sim_dynamic_assembly_validate(
            &document->dynamic_assembly) &&
        connected_mechanics_sim_world_runtime_reset(
            &document->dynamic_assembly,
            &context->dynamic_world,
            &context->dynamic_world_state,
            &context->dynamic_world_scratch,
            &context->dynamic_runtime,
            &context->dynamic_world_diagnostics)) {
        context->dynamic_assembly = document->dynamic_assembly;
        context->dynamic_published = true;
        context->dynamic_edit_mode = false;
        context->dynamic_draft_dirty = false;
        connected_mechanics_sim_command_note_applied(context);
        connected_mechanics_sim_command_note_saved(context);
    }
    (void)connected_mechanics_sim_scalable_cloth_session_sync(context);
    apply_loaded_presentation(context);
}

ConnectedMechanicsProjectResult connected_mechanics_sim_project_execute_launch(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsProjectLaunchRequest *request;
    ConnectedMechanicsProjectResult result =
        session_result(CONNECTED_MECHANICS_PROJECT_OK, "ok");
    if (context == NULL || !context->project_session.initialized) {
        return session_result(
            CONNECTED_MECHANICS_PROJECT_INVALID_ARGUMENT,
            "project launch context is not initialized");
    }
    request = &context->project_launch;
    if (request->new_project) {
        result = connected_mechanics_sim_project_new(
            &context->project_session,
            "untitled");
    }
    if (result.code == CONNECTED_MECHANICS_PROJECT_OK &&
        request->open_path[0] != '\0') {
        result = connected_mechanics_sim_project_open(
            &context->project_session,
            request->open_path);
    }
    if (result.code == CONNECTED_MECHANICS_PROJECT_OK &&
        request->save_as_path[0] != '\0') {
        result = connected_mechanics_sim_project_save_as(
            &context->project_session,
            request->save_as_path);
    } else if (result.code == CONNECTED_MECHANICS_PROJECT_OK &&
               request->save_project) {
        result = connected_mechanics_sim_project_save(
            &context->project_session);
    }
    if (result.code == CONNECTED_MECHANICS_PROJECT_OK &&
        context->project_session.loaded) {
        apply_loaded_document(context);
    }
    return result;
}

ConnectedMechanicsProjectResult connected_mechanics_sim_project_open_interactive(
    ConnectedMechanicsAppContext *context, const char *path, bool discard_unsaved) {
    if (!context || !path || !context->sim_initialized || context->dynamic_edit_mode || context->rigid_edit_mode)
        return session_result(CONNECTED_MECHANICS_PROJECT_INVALID_ARGUMENT, "Apply or Revert the draft before Open.");
    if (context->project_session.dirty && !discard_unsaved)
        return session_result(CONNECTED_MECHANICS_PROJECT_INVALID_ARGUMENT, "Save the experiment or confirm discarding changes before Open.");
    ConnectedMechanicsAppContext *candidate = calloc(1u, sizeof(*candidate));
    if (!candidate) return session_result(CONNECTED_MECHANICS_PROJECT_IO_FAILED, "Unable to prepare the experiment.");
    connected_mechanics_sim_app_context_init(candidate);
    ConnectedMechanicsProjectResult result = session_result(CONNECTED_MECHANICS_PROJECT_IO_FAILED, "Unable to prepare project session.");
    if (!connected_mechanics_sim_project_session_initialize(&candidate->project_session, &context->roots)) goto reject;
    result = connected_mechanics_sim_project_open(&candidate->project_session, path);
    if (result.code != CONNECTED_MECHANICS_PROJECT_OK) goto reject;
    ConnectedMechanicsSessionRequest request = {CMS_SESSION_APPLY_SOURCE,
        connected_mechanics_sim_session_identity(context), 0, &candidate->project_session.document};
    ConnectedMechanicsSessionReceipt applied = connected_mechanics_sim_session_execute(context, &request);
    if (applied.code != CMS_SESSION_OK) {
        result = session_result(CONNECTED_MECHANICS_PROJECT_FORMAT_INVALID, "Experiment runtime preparation rejected.");
        goto reject;
    }
    /* Application service committed domain state; project owns its parsed
     * paths/config counters and must rebind inline config backing. */
    candidate->project_session.document = context->project_session.document;
    context->project_session = candidate->project_session;
    /* Session config entries point into their owner's inline backing. */
    (void)update_display_config(&context->project_session);
    context->mechanics_substeps_executed = 0u;
    context->pass_trace_count = 0u;
    context->finalized_trace_samples = 0u;
    context->finalized_trace_markers = 0u;
    context->mechanics_published = false;
    memset(&context->mechanics_comparison, 0, sizeof(context->mechanics_comparison));
    memset(&context->last_sim_outcome, 0, sizeof(context->last_sim_outcome));
    memset(&context->last_sim_record, 0, sizeof(context->last_sim_record));
    context->dynamic_edit_mode = false;
    context->dynamic_draft_dirty = false;
    context->dynamic_draft_mixed_scene_present = false;
    context->rigid_draft_dirty = false;
    context->rigid_draft_mixed_scene_present = false;
    context->workspace.rigid_selected_body_index = UINT32_MAX;
    context->workspace.rigid_selected_joint_index = UINT32_MAX;
    context->workspace.dynamic_connection_target_index = UINT32_MAX;
    context->workspace.dynamic_connection_available = false;
    context->viewport.drag_active = false;
    context->viewport.drag_orbit = false;
    context->workspace.dynamic_selected_node_index = UINT32_MAX;
    context->workspace.dynamic_selected_connector_index = UINT32_MAX;
    context->workspace.dynamic_drag_active = false;
    context->workspace.dynamic_drag_mode = CONNECTED_MECHANICS_DYNAMIC_DRAG_NONE;
    (void)connected_mechanics_sim_workspace_clear_spring_property_interaction(context);
    (void)connected_mechanics_sim_workspace_clear_dynamic_hover(context);
    (void)connected_mechanics_sim_command_initialize(context);
    connected_mechanics_sim_command_note_saved(context);
    apply_loaded_presentation(context);
    free(candidate); /* world/trace allocations now belong to context */
    return session_result(CONNECTED_MECHANICS_PROJECT_OK, "Experiment opened.");
reject:
    connected_mechanics_sim_scalable_cloth_session_shutdown(candidate);
    core_trace_session_reset(&candidate->sim_trace);
    free(candidate);
    return result;
}
