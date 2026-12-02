#ifndef CMS_WORLD2D_SESSION_H
#define CMS_WORLD2D_SESSION_H
#include "connected_mechanics_sim/app/app_context.h"
/* Synchronous runtime-thread source boundary. Controller callers must serialize
 * queue/job admission, as with the existing session source API. Native admission uses bounded copied geometry; headless admission retains
 * the larger world capacities.
 * The owner keeps canonical source; no heap pointers enter legacy project data. */
ConnectedMechanicsSessionCode cms_world2d_session_apply(ConnectedMechanicsAppContext *,ConnectedMechanicsSessionIdentity,const CmsWorld2DDefinition *,const CmsWorld2DStepControls *);
bool cms_world2d_session_reset(ConnectedMechanicsAppContext *);
void cms_world2d_session_shutdown(ConnectedMechanicsAppContext *);
bool cms_world2d_session_tick(ConnectedMechanicsAppContext *,double);
void cms_world2d_native_present(ConnectedMechanicsAppContext *);
bool cms_world2d_native_select(ConnectedMechanicsAppContext *,size_t);
const char *cms_world2d_failure_notice(CmsWorld2DResult);
#endif
