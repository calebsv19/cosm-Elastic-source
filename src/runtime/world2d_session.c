#include "connected_mechanics_sim/live3d/live3d.h"
#include "connected_mechanics_sim/runtime/world2d_session.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/session/session.h"
#include "connected_mechanics_sim/render/world2d_view.h"
#include <stdio.h>
#include <math.h>
#include <string.h>
static bool controls_valid(const CmsWorld2DStepControls *q)
{return q&&q->substeps>0&&q->substeps<=CMS_WORLD2D_MAX_SUBSTEPS&&q->work_limit>0&&isfinite(q->maximum_displacement)&&q->maximum_displacement>0;}
void cms_world2d_session_shutdown(ConnectedMechanicsAppContext *c)
{if(!c)return;cms_world2d_destroy(c->world2d_owner);c->world2d_owner=NULL;c->world2d_label[0]=0;c->world2d_preset_id[0]=0;memset(&c->world2d_controls,0,sizeof(c->world2d_controls));memset(&c->world2d_attempt,0,sizeof(c->world2d_attempt));}
ConnectedMechanicsSessionCode cms_world2d_session_apply(ConnectedMechanicsAppContext *c,ConnectedMechanicsSessionIdentity expected,const CmsWorld2DDefinition *source,const CmsWorld2DStepControls *controls)
{
    if(!c||!c->sim_initialized||!controls_valid(controls))return CMS_SESSION_INVALID;
    if(!connected_mechanics_sim_session_identity_equal(expected,connected_mechanics_sim_session_identity(c)))return CMS_SESSION_STALE;
    if(c->sim_loop.policy.fixed_dt_seconds!=1.0/120.0)return CMS_SESSION_UNSUPPORTED;
    if(c->run_mode!=CONNECTED_MECHANICS_RUN_MODE_HEADLESS && !cms_world2d_native_source_supported(source))return CMS_SESSION_UNSUPPORTED;
    if(!c->sim_loop.paused||c->dynamic_edit_mode||c->rigid_edit_mode||core_queue_ring_size(&c->command_system.queue)||cms_world2d_frame_active(c->world2d_owner))return CMS_SESSION_BLOCKED;
    if(c->command_system.applied_revision==UINT64_MAX||c->session.run_id==UINT64_MAX||c->session.accepted_revision==UINT64_MAX)return CMS_SESSION_FAILED;
    CmsWorld2DStepControls selected=*controls;
    CmsWorld2DOwner *candidate=NULL;CmsWorld2DResult result=cms_world2d_compile(source,&candidate);if(result!=CMS_WORLD2D_OK)return result==CMS_WORLD2D_UNSUPPORTED?CMS_SESSION_UNSUPPORTED:CMS_SESSION_INVALID;
    CoreTraceSession trace={0};CoreTraceConfig config=c->sim_trace.config;
    if(core_trace_session_init(&trace,&config).code!=CORE_OK){cms_world2d_destroy(candidate);return CMS_SESSION_FAILED;}
    cms_live3d_close(c);connected_mechanics_sim_scalable_cloth_session_shutdown(c);cms_world2d_session_shutdown(c);c->world2d_owner=candidate;c->world2d_controls=selected;
    c->world2d_preset_id[0]=0;
    snprintf(c->world2d_label,sizeof(c->world2d_label),"Multi-object world 2D");
    c->experiment_ui.visible=c->experiment_ui.draft=false;c->experiment_ui.focused=-1;
    c->command_system.frame_stage=CONNECTED_MECHANICS_FRAME_STAGE_NONE;
    c->cloth3d_active=false;c->rigid_published=false;c->dynamic_published=true;c->mechanics_published=false;
    c->command_system.applied_revision++;c->command_system.running_revision=0;c->command_system.run_state=CONNECTED_MECHANICS_RUN_PAUSED;
    connected_mechanics_sim_session_note_source(c);core_trace_session_reset(&c->sim_trace);c->sim_trace=trace;c->trace_initialized=true;c->trace_finalized=false;
    (void)cms_world2d_report(c->world2d_owner,&c->world2d_attempt);return CMS_SESSION_OK;
}
bool cms_world2d_session_reset(ConnectedMechanicsAppContext *c)
{
    if(!c||!c->world2d_owner||cms_world2d_frame_active(c->world2d_owner)||c->session.run_id==UINT64_MAX||c->session.accepted_revision==UINT64_MAX)return false;
    CmsWorld2DOwner *candidate=NULL;if(cms_world2d_compile(cms_world2d_definition(c->world2d_owner),&candidate)!=CMS_WORLD2D_OK)return false;
    CoreTraceSession trace={0};CoreTraceConfig config=c->sim_trace.config;if(core_trace_session_init(&trace,&config).code!=CORE_OK){cms_world2d_destroy(candidate);return false;}
    cms_world2d_destroy(c->world2d_owner);c->world2d_owner=candidate;core_trace_session_reset(&c->sim_trace);c->sim_trace=trace;c->trace_initialized=true;c->trace_finalized=false;connected_mechanics_sim_session_note_source(c);
    c->command_system.run_state=CONNECTED_MECHANICS_RUN_PAUSED;c->command_system.running_revision=0;c->command_system.frame_stage=CONNECTED_MECHANICS_FRAME_STAGE_NONE;c->command_system.message[0]=0;(void)cms_world2d_report(c->world2d_owner,&c->world2d_attempt);return true;
}
bool cms_world2d_session_tick(ConnectedMechanicsAppContext *c,double dt)
{
    if(!c||!c->world2d_owner||dt!=1.0/120.0)return false;
    CmsWorld2DReport accepted;if(!cms_world2d_report(c->world2d_owner,&accepted)||accepted.accepted_tick!=c->sim_loop.tick_index)return false;
    if(cms_world2d_step(c->world2d_owner,&c->world2d_controls,&c->world2d_attempt)!=CMS_WORLD2D_OK)return false;
    c->mechanics_substeps_executed+=c->world2d_controls.substeps;return true;
}
