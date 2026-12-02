#ifndef CMS_WORKSPACE_EXPERIMENT_H
#define CMS_WORKSPACE_EXPERIMENT_H
#include "connected_mechanics_sim/app/app_context.h"
bool cms_experiment_edit_begin(ConnectedMechanicsAppContext *);
bool cms_experiment_edit_apply(ConnectedMechanicsAppContext *);
bool cms_experiment_edit_revert(ConnectedMechanicsAppContext *);
bool cms_experiment_pointer(ConnectedMechanicsAppContext *,float,float);
bool cms_experiment_text(ConnectedMechanicsAppContext *,const char *,bool,bool);
#endif
