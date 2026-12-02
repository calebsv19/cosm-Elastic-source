#ifndef CMS_PROJECT_QUIT_H
#define CMS_PROJECT_QUIT_H
#include "connected_mechanics_sim/app/app_context.h"
/* 0 Cancel, 1 Discard and quit, 2 Save (apply changed draft first). */
bool connected_mechanics_sim_project_quit_pending(const ConnectedMechanicsAppContext *c);
bool connected_mechanics_sim_project_quit_resolve(ConnectedMechanicsAppContext *c,int choice,const char *save_path);
bool connected_mechanics_sim_project_request_quit(ConnectedMechanicsAppContext *c,const char *source);
int connected_mechanics_sim_native_quit_choice(bool draft, bool world);
#endif
