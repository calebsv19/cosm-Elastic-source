#ifndef CMS_SESSION_INTERNAL_H
#define CMS_SESSION_INTERNAL_H
#include "connected_mechanics_sim/session/session.h"
bool connected_mechanics_sim_session_prepare_source(ConnectedMechanicsAppContext *, const ConnectedMechanicsProjectDocument *);
void connected_mechanics_sim_session_commit_runtime(ConnectedMechanicsAppContext *, ConnectedMechanicsAppContext *);
#endif
