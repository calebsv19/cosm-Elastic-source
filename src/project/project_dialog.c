#include "connected_mechanics_sim/live3d/live3d.h"
#include "connected_mechanics_sim/project/project_dialog.h"
#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include <stdio.h>
#include <string.h>

bool connected_mechanics_sim_project_save_selected(ConnectedMechanicsAppContext *context, const char *path) {
    if (context == NULL || path == NULL || path[0] == '\0') return false;
    if(context->live3d){bool ok=cms_live3d_save(context->live3d,path);if(ok){context->project_session.dirty=false;size_t length=strlen(path);if(length<sizeof(context->project_session.current_path))memmove(context->project_session.current_path,path,length+1);}snprintf(context->command_system.message,sizeof(context->command_system.message),"%s",ok?"Saved live3D restart":"Live3D save failed; state retained");return ok;}
    if(context->world2d_owner){snprintf(context->command_system.message,sizeof(context->command_system.message),"World presets cannot be saved as .cms. Use world export or checkpoint through MCP.");return false;}
    if (context->dynamic_edit_mode || context->rigid_edit_mode) {
        (void)snprintf(context->command_system.message, sizeof(context->command_system.message),
            "Apply or Revert the draft before saving.");
        return false;
    }
    char normalized[CONNECTED_MECHANICS_PATH_CAPACITY];
    int n = snprintf(normalized, sizeof(normalized), "%s", path);
    if (n < 0 || (size_t)n >= sizeof(normalized)) return false;
    size_t length = (size_t)n;
    while (length >= 8u && strcmp(normalized + length - 8u, ".cms.cms") == 0) {
        length -= 4u; normalized[length] = '\0';
    }
    ConnectedMechanicsProjectResult result = connected_mechanics_sim_project_save_as(&context->project_session, normalized);
    if (result.code != CONNECTED_MECHANICS_PROJECT_OK) {
        context->command_system.last_result = CONNECTED_MECHANICS_COMMAND_RESULT_REJECTED;
        (void)snprintf(context->command_system.message, sizeof(context->command_system.message), "%s", result.message);
        return false;
    }
    connected_mechanics_sim_command_note_saved(context);
    context->command_system.last_result = CONNECTED_MECHANICS_COMMAND_RESULT_APPLIED;
    (void)snprintf(context->command_system.message, sizeof(context->command_system.message), "Saved %s", strrchr(normalized, '/') ? strrchr(normalized, '/') + 1 : normalized);
    return true;
}

void connected_mechanics_sim_project_save_dialog(ConnectedMechanicsAppContext *context) {
    char path[CONNECTED_MECHANICS_PATH_CAPACITY];
    if (context == NULL || context->run_mode != CONNECTED_MECHANICS_RUN_MODE_INTERACTIVE) return;
    if(context->world2d_owner&&!context->live3d){snprintf(context->command_system.message,sizeof(context->command_system.message),"World presets cannot be saved as .cms. Use world export or checkpoint through MCP.");return;}
    if (context->dynamic_edit_mode || context->rigid_edit_mode) {
        (void)snprintf(context->command_system.message, sizeof(context->command_system.message), "Apply or Revert the draft before Save As.");
        return;
    }
    connected_mechanics_sim_control_pause(context);
    if (context->command_system.run_state == CONNECTED_MECHANICS_RUN_RUNNING)
        context->command_system.run_state = CONNECTED_MECHANICS_RUN_PAUSED;
    const char *name = strrchr(context->project_session.current_path, '/');
    int choice = connected_mechanics_sim_native_save_path(context->project_session.project_root,
        context->live3d?"live3d.cms":name ? name + 1 : "experiment.cms", path, sizeof(path));
    if (choice == 1) (void)connected_mechanics_sim_project_save_selected(context, path);
    else (void)snprintf(context->command_system.message, sizeof(context->command_system.message),
        "%s", choice == 0 ? "Save As cancelled; experiment unchanged." : "Save As is unavailable on this platform.");
}

void connected_mechanics_sim_project_open_dialog(ConnectedMechanicsAppContext *context) {
    char path[CONNECTED_MECHANICS_PATH_CAPACITY];
    if (!context || context->run_mode != CONNECTED_MECHANICS_RUN_MODE_INTERACTIVE) return;
    if (context->dynamic_edit_mode || context->rigid_edit_mode) {
        (void)snprintf(context->command_system.message, sizeof(context->command_system.message), "Apply or Revert the draft before Open.");
        return;
    }
    connected_mechanics_sim_control_pause(context);
    if (context->command_system.run_state == CONNECTED_MECHANICS_RUN_RUNNING)
        context->command_system.run_state = CONNECTED_MECHANICS_RUN_PAUSED;
    int choice = connected_mechanics_sim_native_open_path(context->project_session.project_root, path, sizeof(path));
    if (choice != 1) {
        (void)snprintf(context->command_system.message, sizeof(context->command_system.message), "%s",
            choice == 0 ? "Open cancelled; experiment unchanged." : "Open is unavailable on this platform.");
        return;
    }
    bool discard = false;
    if (context->project_session.dirty) {
        choice = connected_mechanics_sim_native_unsaved_choice();
        if (choice == 0) {
            (void)snprintf(context->command_system.message, sizeof(context->command_system.message), "Open cancelled; experiment unchanged.");
            return;
        }
        if (choice == 2) {
            connected_mechanics_sim_project_save_dialog(context);
            if (context->project_session.dirty) return;
        } else discard = true;
    }
    if(cms_live3d_open(context,path))return;
    ConnectedMechanicsProjectResult result = connected_mechanics_sim_project_open_interactive(context, path, discard);
    context->command_system.last_result = result.code == CONNECTED_MECHANICS_PROJECT_OK
        ? CONNECTED_MECHANICS_COMMAND_RESULT_APPLIED : CONNECTED_MECHANICS_COMMAND_RESULT_REJECTED;
    (void)snprintf(context->command_system.message, sizeof(context->command_system.message), "%s", result.message);
}

#if !defined(__APPLE__)
int connected_mechanics_sim_native_open_path(const char *root, char *path, size_t capacity) {
    (void)root; (void)path; (void)capacity; return -1;
}
int connected_mechanics_sim_native_unsaved_choice(void) { return 0; }
int connected_mechanics_sim_native_save_path(const char *root, const char *name, char *path, size_t capacity) {
    (void)root; (void)name; (void)path; (void)capacity;
    return -1;
}
#endif
