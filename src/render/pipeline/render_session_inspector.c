#include "connected_mechanics_sim/render/render_pipeline.h"
#include <stdio.h>
CoreResult connected_mechanics_sim_render_session_inspector(ConnectedMechanicsRenderPipelineState *p,
    KitRenderFrame *f,KitRenderRect *rect,float bottom) {
    const ConnectedMechanicsSessionReadback *s=&p->snapshot.session;
    char text[CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    CoreResult r = core_result_ok();
    bool details = p->snapshot.diagnostics_overlay_mode != CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_OFF;
    (void)snprintf(text, sizeof(text), "%s · t %.3f s", s->paused ? "Paused" : "Running", s->accepted_time_seconds);
    r = connected_mechanics_sim_render_inspector_row(p, f, rect, bottom, text);
    if (r.code != CORE_OK) return r;
    if (details) {
    (void)snprintf(text,sizeof(text),"Session %llu / run %llu / source %llu / accepted %llu",
        (unsigned long long)s->identity.session_id,(unsigned long long)s->identity.run_id,
        (unsigned long long)s->identity.source_revision,(unsigned long long)s->identity.accepted_revision);
    r=connected_mechanics_sim_render_inspector_row(p,f,rect,bottom,text);
    if(r.code!=CORE_OK)return r;
    if(p->snapshot.agent_control[0]) {
        r=connected_mechanics_sim_render_inspector_row(p,f,rect,bottom,p->snapshot.agent_control);
        if(r.code!=CORE_OK)return r;
    }
    }
    uint32_t point=p->snapshot.dynamic_selected_node_index;
    uint32_t body=p->snapshot.rigid_selected_body_index;
    if(details && !p->snapshot.cloth3d_active && (!p->snapshot.rigid_published || p->snapshot.coupled) && point<p->snapshot.dynamic_assembly.node_count) {
        (void)snprintf(text,sizeof(text),"Selection ID: source %llu / point %u",(unsigned long long)s->identity.source_revision,point);
        r=connected_mechanics_sim_render_inspector_row(p,f,rect,bottom,text);
        if(r.code!=CORE_OK)return r;
    } else if(details && p->snapshot.rigid_published && body<p->snapshot.rigid_world.body_count) {
        (void)snprintf(text,sizeof(text),"Selection ID: source %llu / body %u",(unsigned long long)s->identity.source_revision,body);
        r=connected_mechanics_sim_render_inspector_row(p,f,rect,bottom,text);
        if(r.code!=CORE_OK)return r;
    }
    if(s->run_state==CONNECTED_MECHANICS_RUN_FAULTED) {
        (void)snprintf(text,sizeof(text),"Original fault: %s. Reset to recover.",s->fault);
        r=connected_mechanics_sim_render_inspector_row(p,f,rect,bottom,text);
        if(r.code!=CORE_OK)return r;
    }
    if(s->energy.available)(void)snprintf(text,sizeof(text),"Energy: %.6g J (instantaneous)",s->energy.value);
    else (void)snprintf(text,sizeof(text),"Energy unavailable: %s",s->energy.reason);
    r=connected_mechanics_sim_render_inspector_row(p,f,rect,bottom,text);
    if(r.code!=CORE_OK)return r;
    if(details && s->timings[CMS_PROFILE_SOLVE].samples>0) {
        (void)snprintf(text,sizeof(text),"Last costs: solve %.2f / copy %.2f / present %.2f ms",
            (double)s->timings[CMS_PROFILE_SOLVE].last_ns/1e6,
            (double)s->timings[CMS_PROFILE_CHECKPOINT].last_ns/1e6,
            (double)s->timings[CMS_PROFILE_PRESENT].last_ns/1e6);
        r=connected_mechanics_sim_render_inspector_row(p,f,rect,bottom,text);
    }
    return r;
}
