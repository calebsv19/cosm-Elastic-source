#ifndef CMS_PROJECT_DIALOG_H
#define CMS_PROJECT_DIALOG_H
#include "connected_mechanics_sim/app/app_context.h"
/* 1 chosen, 0 cancelled, -1 unavailable/failed. */
int connected_mechanics_sim_native_save_path(const char *root, const char *name, char *path, size_t capacity);
int connected_mechanics_sim_native_open_path(const char *root, char *path, size_t capacity);
int connected_mechanics_sim_native_unsaved_choice(void);
void connected_mechanics_sim_project_open_dialog(ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_project_save_selected(ConnectedMechanicsAppContext *context, const char *path);
void connected_mechanics_sim_project_save_dialog(ConnectedMechanicsAppContext *context);
#endif
