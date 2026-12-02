#ifndef CONNECTED_MECHANICS_SIM_PROJECT_H
#define CONNECTED_MECHANICS_SIM_PROJECT_H

#include "connected_mechanics_sim/app/app_context.h"

bool connected_mechanics_sim_roots_initialize(
    ConnectedMechanicsRootState *roots,
    const char *resource_root);
bool connected_mechanics_sim_roots_reset_defaults(
    ConnectedMechanicsRootState *roots);
bool connected_mechanics_sim_root_set(
    ConnectedMechanicsRootState *roots,
    ConnectedMechanicsRootKind kind,
    const char *path);
const char *connected_mechanics_sim_root_get(
    const ConnectedMechanicsRootState *roots,
    ConnectedMechanicsRootKind kind);
ConnectedMechanicsProjectResult connected_mechanics_sim_roots_validate(
    ConnectedMechanicsRootState *roots,
    bool require_existing);

bool connected_mechanics_sim_project_session_initialize(
    ConnectedMechanicsProjectSession *session,
    const ConnectedMechanicsRootState *roots);
void connected_mechanics_sim_project_session_shutdown(
    ConnectedMechanicsProjectSession *session);
ConnectedMechanicsProjectResult connected_mechanics_sim_project_new(
    ConnectedMechanicsProjectSession *session,
    const char *project_id);
ConnectedMechanicsProjectResult connected_mechanics_sim_project_open(
    ConnectedMechanicsProjectSession *session,
    const char *path);
ConnectedMechanicsProjectResult connected_mechanics_sim_project_open_interactive(
    ConnectedMechanicsAppContext *context, const char *path, bool discard_unsaved);
ConnectedMechanicsProjectResult connected_mechanics_sim_project_save(
    ConnectedMechanicsProjectSession *session);
ConnectedMechanicsProjectResult connected_mechanics_sim_project_save_as(
    ConnectedMechanicsProjectSession *session,
    const char *path);
ConnectedMechanicsProjectResult connected_mechanics_sim_project_serialize(
    const ConnectedMechanicsProjectDocument *document,
    char *output,
    size_t output_capacity,
    size_t *output_size);
ConnectedMechanicsProjectResult connected_mechanics_sim_project_parse(
    const void *data,
    size_t size,
    ConnectedMechanicsProjectDocument *document);
ConnectedMechanicsProjectResult connected_mechanics_sim_project_execute_launch(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_project_documents_equal(
    const ConnectedMechanicsProjectDocument *a,
    const ConnectedMechanicsProjectDocument *b);
const char *connected_mechanics_sim_import_policy_name(
    ConnectedMechanicsImportPolicy policy);

#endif
