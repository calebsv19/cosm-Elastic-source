#include "connected_mechanics_sim/live3d/live3d.h"
#include "session_internal.h"
#include "connected_mechanics_sim/app/app.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/runtime/commands.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
static ConnectedMechanicsSessionReceipt receipt(ConnectedMechanicsAppContext *c, ConnectedMechanicsSessionCode code, const char *message) {
    ConnectedMechanicsSessionReceipt r={0}; r.code=code; r.before=r.after=connected_mechanics_sim_session_identity(c);
    (void)snprintf(r.message,sizeof(r.message),"%s",message?message:"result unavailable"); return r;
}
ConnectedMechanicsSessionReceipt connected_mechanics_sim_session_execute(ConnectedMechanicsAppContext *c, const ConnectedMechanicsSessionRequest *q) {
    if(!c || !q || !c->sim_initialized || (unsigned)q->operation>(unsigned)CMS_SESSION_APPLY_SOURCE)
        return receipt(c,CMS_SESSION_INVALID,"invalid session request");
    if(!connected_mechanics_sim_session_identity_equal(q->expected,connected_mechanics_sim_session_identity(c)))
        return receipt(c,CMS_SESSION_STALE,"stale session/run/source/accepted revision");
    ConnectedMechanicsSessionCapability cap=connected_mechanics_sim_session_capability(c);
    if(cap.backend==CMS_SESSION_WORLD2D&&!cap.play&&q->operation==CMS_SESSION_PLAY)return receipt(c,CMS_SESSION_UNSUPPORTED,"Headless world uses exact steps/horizons");
    if(q->operation!=CMS_SESSION_APPLY_SOURCE && q->operation!=CMS_SESSION_VALIDATE_SOURCE && cap.backend==CMS_SESSION_STATIC)
        return receipt(c,CMS_SESSION_UNSUPPORTED,cap.restriction);
    if(c->command_system.run_state==CONNECTED_MECHANICS_RUN_FAULTED &&
        q->operation!=CMS_SESSION_RESET && q->operation!=CMS_SESSION_PAUSE &&
        q->operation!=CMS_SESSION_VALIDATE_SOURCE)
        return receipt(c,CMS_SESSION_BLOCKED,"Reset is required after the original fault");
    if(c->command_system.run_state==CONNECTED_MECHANICS_RUN_FAULTED && q->operation==CMS_SESSION_PAUSE)
        return receipt(c,CMS_SESSION_OK,"Already fault-paused; Reset to recover");
    bool draft=c->dynamic_edit_mode || c->rigid_edit_mode;
    if(draft && q->operation!=CMS_SESSION_PAUSE && q->operation!=CMS_SESSION_APPLY_DRAFT && q->operation!=CMS_SESSION_VALIDATE_SOURCE)
        return receipt(c,CMS_SESSION_BLOCKED,"Apply or Revert the draft first");
    if((q->operation==CMS_SESSION_STEP || q->operation==CMS_SESSION_HORIZON) &&
        (!c->sim_loop.paused || c->sim_loop.accumulator_seconds!=0))
        return receipt(c,CMS_SESSION_BLOCKED,"Exact ticks require paused zero-backlog state");
    if(c->live3d&&q->operation==CMS_SESSION_HORIZON&&(q->ticks%2))return receipt(c,CMS_SESSION_INVALID,"Live3D horizon needs an even number of120Hz ticks");
    if(q->operation==CMS_SESSION_HORIZON && (q->ticks==0 || q->ticks>cap.maximum_horizon_ticks))
        return receipt(c,CMS_SESSION_INVALID,"horizon outside 1..1000000 ticks");
    ConnectedMechanicsSessionReceipt r=receipt(c,CMS_SESSION_OK,"accepted");
    ConnectedMechanicsResult result=connected_mechanics_sim_result_ok(CONNECTED_MECHANICS_STAGE_RUN_LOOP);
    switch(q->operation) {
        case CMS_SESSION_PLAY: connected_mechanics_sim_control_play(c);
            c->command_system.run_state=CONNECTED_MECHANICS_RUN_RUNNING;
            c->command_system.running_revision=c->command_system.applied_revision; break;
        case CMS_SESSION_PAUSE: connected_mechanics_sim_control_pause(c);
            if(c->command_system.run_state!=CONNECTED_MECHANICS_RUN_FAULTED)c->command_system.run_state=CONNECTED_MECHANICS_RUN_PAUSED; break;
        case CMS_SESSION_STEP: connected_mechanics_sim_control_request_single_step(c);
            result=connected_mechanics_sim_control_advance(c,0); if(c->live3d&&c->command_system.run_state==CONNECTED_MECHANICS_RUN_FAULTED){r.code=CMS_SESSION_FAILED;snprintf(r.message,sizeof(r.message),"%.127s",c->session.fault);} break;
        case CMS_SESSION_HORIZON:
            if(c->live3d){uint64_t begin=c->sim_loop.tick_index;for(uint64_t i=0;i<q->ticks/2;i++){connected_mechanics_sim_control_request_single_step(c);cms_live3d_advance(c);if(c->command_system.run_state==CONNECTED_MECHANICS_RUN_FAULTED){r.code=CMS_SESSION_FAILED;snprintf(r.message,sizeof(r.message),"%.127s",c->session.fault);break;}}r.horizon.start_tick=begin;r.horizon.end_tick=c->sim_loop.tick_index;r.horizon.fixed_dt_seconds=1./120;r.horizon.requested_ticks=q->ticks;r.horizon.executed_ticks=c->sim_loop.tick_index-begin;r.horizon.requested_physical_time_seconds=(double)q->ticks/120;r.horizon.simulation_time_advanced_seconds=(double)r.horizon.executed_ticks/120;r.horizon.exact=r.horizon.executed_ticks==q->ticks;break;}
            result=connected_mechanics_sim_control_run_offline_horizon(c,q->ticks,&r.horizon); break;
        case CMS_SESSION_RESET: result=connected_mechanics_sim_control_reset(c); break;
        case CMS_SESSION_APPLY_DRAFT:
            if((!cap.edit_draft && !(c->cloth3d_active && c->experiment_ui.draft)) || !connected_mechanics_sim_workspace_apply_dynamic_draft(c)) {
                r.code=cap.edit_draft?CMS_SESSION_INVALID:CMS_SESSION_UNSUPPORTED;
                (void)snprintf(r.message,sizeof(r.message),"draft Apply rejected");
            } break;
        case CMS_SESSION_VALIDATE_SOURCE:
        case CMS_SESSION_APPLY_SOURCE: {
            if(!q->source) return receipt(c,CMS_SESSION_INVALID,"missing source");
            if(q->source->active_system==CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH &&
                q->source->scalable_cloth_source_present &&
                connected_mechanics_sim_scalable_cloth_source_validate(&q->source->scalable_cloth_source) &&
                (q->source->scalable_cloth_source.tier!=CONNECTED_MECHANICS_SCALABLE_CLOTH_TIER_A ||
                 q->source->scalable_cloth_source.quality==CONNECTED_MECHANICS_SCALABLE_CLOTH_QUALITY_HIGH))
                return receipt(c,CMS_SESSION_UNSUPPORTED,"Application supports Tier A structural/standard; tool-only source remains separate");
            if(q->operation==CMS_SESSION_APPLY_SOURCE && !c->sim_loop.paused)
                return receipt(c,CMS_SESSION_BLOCKED,"Pause before source Apply");
            ConnectedMechanicsAppContext *p=calloc(1,sizeof(*p));
            if(!p)return receipt(c,CMS_SESSION_FAILED,"source candidate allocation failed");
            connected_mechanics_sim_app_context_init(p);
            bool ok=connected_mechanics_sim_session_prepare_source(p,q->source);
            if(ok && q->operation==CMS_SESSION_APPLY_SOURCE) {
                connected_mechanics_sim_session_commit_runtime(c,p);
                c->project_session.document=p->project_session.document;
                c->project_session.dirty=true;
                c->dynamic_edit_mode=c->rigid_edit_mode=false;
                c->experiment_ui.draft=false;c->experiment_ui.focused=-1;
                snprintf(c->experiment_ui.message,sizeof(c->experiment_ui.message),"Applied source reset; accepted clock and retained trial readback are separate.");
                c->dynamic_draft_dirty=c->rigid_draft_dirty=false;
                c->dynamic_draft_mixed_scene_present=c->rigid_draft_mixed_scene_present=false;
                c->workspace.dynamic_selected_node_index=c->workspace.dynamic_selected_connector_index=UINT32_MAX;
                c->workspace.rigid_selected_body_index=c->workspace.rigid_selected_joint_index=UINT32_MAX;
                connected_mechanics_sim_command_note_applied(c);
            } else {
                connected_mechanics_sim_scalable_cloth_session_shutdown(p);
                core_trace_session_reset(&p->sim_trace);
            }
            free(p);
            if(!ok) { r.code=CMS_SESSION_INVALID;
                (void)snprintf(r.message,sizeof(r.message),"unsupported or invalid source; accepted state retained"); }
            break;
        }
    }
    if(!connected_mechanics_sim_result_is_ok(result)) {
        r.code=CMS_SESSION_FAILED;
        (void)snprintf(r.message,sizeof(r.message),"%s",result.message);
    }
    r.after=connected_mechanics_sim_session_identity(c);
    if(q->operation==CMS_SESSION_PAUSE && c->session.timings[CMS_PROFILE_SOLVE].samples>0) {
        (void)fprintf(stderr,"CMS_SESSION_PROFILE 1.0 session=%llu run=%llu source=%llu accepted=%llu tick=%llu time=%.17g backlog=%.9g",
            (unsigned long long)r.after.session_id,(unsigned long long)r.after.run_id,
            (unsigned long long)r.after.source_revision,(unsigned long long)r.after.accepted_revision,
            (unsigned long long)c->sim_loop.tick_index,c->sim_loop.simulation_time_seconds,c->time_diagnostics.backlog_seconds);
        for(ConnectedMechanicsSessionProfileStage stage=CMS_PROFILE_CHECKPOINT;stage<CMS_PROFILE_STAGE_COUNT;stage++) {
            const ConnectedMechanicsSessionTiming *cost=&c->session.timings[stage];
            (void)fprintf(stderr," %s_samples=%llu %s_mean_ms=%.6g %s_max_ms=%.6g",
                connected_mechanics_sim_session_profile_name(stage),(unsigned long long)cost->samples,
                connected_mechanics_sim_session_profile_name(stage),cost->samples?(double)cost->total_ns/(double)cost->samples/1e6:0,
                connected_mechanics_sim_session_profile_name(stage),(double)cost->maximum_ns/1e6);
        }
        (void)fprintf(stderr,"\n");
    }
    return r;
}
