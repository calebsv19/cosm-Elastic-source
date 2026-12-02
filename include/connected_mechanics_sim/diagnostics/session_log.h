#ifndef CMS_SESSION_LOG_H
#define CMS_SESSION_LOG_H
#include "connected_mechanics_sim/app/app_context.h"
void connected_mechanics_sim_session_log(const ConnectedMechanicsAppContext *c,
    const char *event,const char *reason,int code);
#endif
