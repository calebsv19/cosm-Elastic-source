#ifndef CMS_CONTROL_H
#define CMS_CONTROL_H
#include "connected_mechanics_sim/session/session.h"
typedef struct CmsControlHost CmsControlHost;
bool cms_control_start(ConnectedMechanicsAppContext *);
void cms_control_stop(ConnectedMechanicsAppContext *);
bool cms_control_poll(ConnectedMechanicsAppContext *);
bool cms_control_busy(const ConnectedMechanicsAppContext *);
void cms_control_cancel_ui(ConnectedMechanicsAppContext *);
ConnectedMechanicsResult cms_control_run_headless(ConnectedMechanicsAppContext *);
bool cms_control_native_source_available(const ConnectedMechanicsAppContext *);
bool cms_control_world_candidate_pending(const ConnectedMechanicsAppContext *);
bool cms_control_world_candidate_ready(const ConnectedMechanicsAppContext *);
bool cms_control_world_candidate_action(ConnectedMechanicsAppContext *,bool);
void cms_control_capacity(const ConnectedMechanicsAppContext *,char *,size_t);
bool cms_control_native_trial(ConnectedMechanicsAppContext *,char *,size_t);
size_t cms_control_comparison_rows(const ConnectedMechanicsAppContext *,char [14][160]);
bool cms_control_native_surface(ConnectedMechanicsAppContext *,char *,size_t);
void cms_control_summary(const ConnectedMechanicsAppContext *,char *,size_t);
/* Trusted-local, versioned same-source/ABI exact continuation; no live pointers. */
bool cms_checkpoint_write(const ConnectedMechanicsAppContext *,const char *);
bool cms_checkpoint_restore(ConnectedMechanicsAppContext *,const char *);
#endif
