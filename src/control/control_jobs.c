#include "control_internal.h"
#include "core_time.h"
#include "connected_mechanics_sim/project/project.h"
#include <stdio.h>
#include <string.h>
bool cms_control_busy(const ConnectedMechanicsAppContext *c){return c && c->control_host && c->control_host->active;}
void cms_job_json(const CmsJob *j,CmsOutput *o) {
    cms_out(o,"{\"code\":\"ok\",\"job_id\":\"%llu\",\"state\":",(unsigned long long)j->id);cms_string(o,j->state);cms_out(o,",\"reason\":");cms_string(o,j->reason);
    cms_out(o,",\"requested_ticks\":\"%llu\",\"completed_ticks\":\"%llu\",\"start_tick\":\"%llu\",\"admission\":",(unsigned long long)j->requested,(unsigned long long)j->completed,(unsigned long long)j->start_tick);cms_identity_json(o,j->admission);
    cms_out(o,",\"current\":");cms_identity_json(o,j->current);cms_out(o,",\"end_tick\":\"%llu\",\"end_time_s\":%.17g",(unsigned long long)j->current_tick,j->current_time);
    cms_out(o,",\"source_digest\":\"%016llx\",\"fixed_dt_s\":%.17g,\"start_time_s\":%.17g,\"profile\":",(unsigned long long)j->source_digest,j->fixed_dt,j->start_time);cms_string(o,j->profile);cms_out(o,",\"probe\":");cms_string(o,j->probe);cms_out(o,",\"mechanics_substeps_per_tick\":%u",j->substeps);
    cms_out(o,",\"world_controls\":");if(j->world_work_limit)cms_out(o,"{\"work_limit\":\"%llu\",\"maximum_displacement_m\":%.17g}",(unsigned long long)j->world_work_limit,j->world_maximum_displacement);else cms_out(o,"null");
    cms_out(o,",\"qualification\":");cms_string(o,j->qualification);cms_out(o,",\"qualified_end_tick\":\"%llu\"",(unsigned long long)j->qualified_end_tick);
    cms_out(o,",\"baseline_artifact\":%u,\"terminal_artifact\":%u,\"report_artifact\":%u,\"samples\":[",j->baseline_artifact,j->terminal_artifact,j->report_artifact);
    for(size_t i=0;i<j->sample_count;i++){const CmsSample *s=&j->samples[i];if(i)cms_out(o,",");cms_out(o,"{\"tick\":\"%llu\",\"time_s\":%.17g,\"energy_j\":",(unsigned long long)s->tick,s->time);if(s->energy_available)cms_out(o,"%.17g",s->energy);else cms_out(o,"null");cms_out(o,",\"probe_y_m\":");if(s->probe_available)cms_out(o,"%.17g",s->probe_y);else cms_out(o,"null");cms_out(o,"}");}cms_out(o,"]}");
}
static void sample(ConnectedMechanicsAppContext *c,CmsJob *j) {
    if(j->sample_count>=CMS_CTL_SAMPLES)return;
    if(j->sample_count && j->samples[j->sample_count-1].tick==c->sim_loop.tick_index)return;
    ConnectedMechanicsSessionReadback r;if(!connected_mechanics_sim_session_read(c,&r))return;
    CmsSample s={0};s.tick=r.accepted_tick;s.time=r.accepted_time_seconds;s.energy=r.energy.value;s.energy_available=r.energy.available;
    if(c->world2d_owner) {
        const CmsWorld2DDefinition *d=cms_world2d_definition(c->world2d_owner);
        if(d->point_count){for(size_t i=0;i<d->point_count;i++){CmsWorld2DPointState p;if(!cms_world2d_point_state(c->world2d_owner,d->points[i].key,&p))return;s.probe_y+=p.y;}s.probe_y/=(double)d->point_count;s.probe_available=true;}
        else if(d->object_count){for(size_t i=0;i<d->object_count;i++){CmsWorld2DBodyState p;if(!cms_world2d_body_state(c->world2d_owner,d->objects[i].id,&p))return;s.probe_y+=p.y;}s.probe_y/=(double)d->object_count;s.probe_available=true;}
    } else if(c->cloth3d_active) {
        for(unsigned i=0;i<c->cloth3d_world.point_count;i++)s.probe_y+=c->cloth3d_world.position[i].y;
        s.probe_y/=(double)c->cloth3d_world.point_count;s.probe_available=true;
    } else if(c->scalable_cloth_active && c->scalable_cloth_world.point_count) {
        for(size_t i=0;i<c->scalable_cloth_world.point_count;i++)s.probe_y+=c->scalable_cloth_world.points[i].y_m;
        s.probe_y/=(double)c->scalable_cloth_world.point_count;s.probe_available=true;
    } else if(c->project_session.document.mixed_scene_present&&c->project_session.document.mixed_scene.version==6u&&c->dynamic_world.particle_count){
        for(size_t i=0;i<c->dynamic_world.particle_count;++i)s.probe_y+=c->dynamic_world_state.particles[i].position_y_m;
        s.probe_y/=(double)c->dynamic_world.particle_count;s.probe_available=true;
    } else if(!c->rigid_published && c->dynamic_published && c->dynamic_assembly.node_count>1) {
        s.probe_y=c->dynamic_runtime.nodes[1].position_y_m;s.probe_available=true;
    }
    j->samples[j->sample_count++]=s;
}
void cms_job_finish(ConnectedMechanicsAppContext *c,const char *state,const char *reason) {
    CmsControlHost *h=c->control_host;CmsJob *j=h->active;if(!j)return;
    (void)snprintf(j->state,sizeof(j->state),"%s",state);(void)snprintf(j->reason,sizeof(j->reason),"%s",reason);bool same=connected_mechanics_sim_session_identity_equal(j->current,connected_mechanics_sim_session_identity(c));
    if(same)sample(c,j);
    bool snapshot=same && cms_artifact_save(c,j->terminal_artifact,NULL);
    if(!snapshot)(void)snprintf(j->reason,sizeof(j->reason),"%s; checkpoint delivery failed; accepted work retained",reason);
    char text[32768];CmsOutput o={text,0,sizeof(text),true};cms_job_json(j,&o);
    if(!o.valid || !cms_artifact_save(c,j->report_artifact,text))
        (void)snprintf(j->reason,sizeof(j->reason),"%s; report delivery failed; accepted work retained",reason);
    if(strstr(c->experiment_ui.message,"admitted: reset +"))
        snprintf(c->experiment_ui.message,sizeof(c->experiment_ui.message),"Trial %llu %s: %llu/%llu ticks. Compare trials for retained results.",(unsigned long long)j->id,j->state,(unsigned long long)j->completed,(unsigned long long)j->requested);
    h->active=NULL;
}
void cms_control_cancel_ui(ConnectedMechanicsAppContext *c) {if(cms_control_busy(c))cms_job_finish(c,"cancelled","manual control superseded the agent job at an accepted boundary");}
bool cms_job_tick(ConnectedMechanicsAppContext *c) {
    CmsControlHost *h=c->control_host;CmsJob *j=h->active;if(!j)return false;
    if(!connected_mechanics_sim_session_identity_equal(j->current,connected_mechanics_sim_session_identity(c)) || !c->sim_loop.paused || c->dynamic_edit_mode || c->rigid_edit_mode){cms_job_finish(c,"conflict","manual/source/draft changes ended this job; no further job tick");return true;}
    if(core_time_now_ns()>=j->deadline_ns){cms_job_finish(c,"deadline","wall deadline reached at an accepted boundary");return true;}
    if(!j->sample_count)sample(c,j);
    uint64_t before=c->sim_loop.tick_index;
    ConnectedMechanicsSessionRequest q={CMS_SESSION_STEP,j->current,0,NULL};ConnectedMechanicsSessionReceipt r=connected_mechanics_sim_session_execute(c,&q);
    j->completed+=c->sim_loop.tick_index-before;j->current=r.after;j->current_tick=c->sim_loop.tick_index;j->current_time=c->sim_loop.simulation_time_seconds;
    if(j->completed%j->sample_every==0 || j->completed==j->requested)sample(c,j);
    if(r.code!=CMS_SESSION_OK)cms_job_finish(c,"failed",r.message);
    else if(j->completed==j->requested)cms_job_finish(c,"completed","exact requested horizon reached");
    return true;
}
void cms_control_summary(const ConnectedMechanicsAppContext *c,char *out,size_t capacity) {
    out[0]='\0';if(!c || !c->control_host)return;const CmsControlHost *h=c->control_host;
    if(h->active)(void)snprintf(out,capacity,"Agent job: %llu/%llu ticks. Play/Pause stops the job.",(unsigned long long)h->active->completed,(unsigned long long)h->active->requested);
    else if(h->world_draft){
        if(!connected_mechanics_sim_session_identity_equal(h->world_draft_base,connected_mechanics_sim_session_identity(c)))
            (void)snprintf(out,capacity,"Agent world candidate stale; scene changed. Revert, then author from current source.");
        else (void)snprintf(out,capacity,"Agent world %llu: %s",(unsigned long long)h->world_draft_revision,h->world_draft_notice);
    }
    else if(h->draft)(void)snprintf(out,capacity,"Agent candidate %llu pending; native edits take priority.",(unsigned long long)h->draft_revision);
    else (void)snprintf(out,capacity,"Local agent control ready; manual and agent share this session.");
}

void cms_job_start(ConnectedMechanicsAppContext *c,uint64_t ticks,uint64_t deadline_ms,CmsOutput *o) {
    if(c->control_host->world_draft){cms_error(o,"draft_conflict","Discard/review the world candidate before job admission");return;}

    CmsControlHost *h=c->control_host;ConnectedMechanicsSessionIdentity now=connected_mechanics_sim_session_identity(c);
    ConnectedMechanicsSessionCapability cap=connected_mechanics_sim_session_capability(c);
            if(!cap.exact_horizon || c->sim_loop.accumulator_seconds!=0 || c->command_system.run_state==CONNECTED_MECHANICS_RUN_FAULTED){cms_error(o,"blocked","Job requires an eligible paused zero-backlog, nonfaulted world");return;}
            if(ticks<1 || ticks>65536 || ticks>cap.maximum_horizon_ticks || deadline_ms<1 || deadline_ms>60000){cms_error(o,"invalid","Job bounds: 1..65536 ticks; 1..60000 deadline ms");return;}
            if(c->cloth3d_active && (c->sim_loop.tick_index>cap.maximum_horizon_ticks || ticks>cap.maximum_horizon_ticks-c->sim_loop.tick_index)){cms_error(o,"invalid","Cloth job must end within its source-qualified absolute horizon");return;}
            if(h->job_count>=CMS_CTL_JOBS || h->artifact_count>CMS_CTL_ARTIFACTS-3){cms_error(o,"quota","Job/artifact capacity exhausted before effects");return;}
            uint64_t world_digest=UINT64_C(14695981039346656037);
            if(c->world2d_owner){unsigned char bytes[4096];size_t total=cms_world2d_source_size(c->world2d_owner);
                for(size_t offset=0;offset<total;){size_t count=0;if(!cms_world2d_source_range(c->world2d_owner,offset,bytes,sizeof(bytes),&count)||count==0){cms_error(o,"failed","World source identity unavailable before admission");return;}
                    for(size_t i=0;i<count;i++){world_digest^=bytes[i];world_digest*=UINT64_C(1099511628211);}offset+=count;}}
            CmsJob *j=&h->jobs[h->job_count];memset(j,0,sizeof(*j));j->id=(uint64_t)h->job_count+1;j->admission=j->current=now;j->requested=ticks;j->sample_every=(j->requested+127)/128;j->start_tick=j->current_tick=c->sim_loop.tick_index;j->current_time=c->sim_loop.simulation_time_seconds;
            j->baseline_artifact=cms_artifact_reserve(c,1);j->terminal_artifact=cms_artifact_reserve(c,1);j->report_artifact=cms_artifact_reserve(c,3);
            if(!j->baseline_artifact || !j->terminal_artifact || !j->report_artifact || !cms_artifact_save(c,j->baseline_artifact,NULL)){cms_error(o,"failed","Job artifact preparation failed; no physics advanced");return;}
            if(c->world2d_owner){j->world_work_limit=c->world2d_controls.work_limit;j->world_maximum_displacement=c->world2d_controls.maximum_displacement;}
            j->qualified_end_tick=cap.maximum_horizon_ticks;snprintf(j->qualification,sizeof(j->qualification),"%s",c->cloth3d_active?cms_c3_qualified_case(&c->cloth3d_world.source):"selected_legacy_matrix_only");
            if(cap.source_version==6u)snprintf(j->qualification,sizeof(j->qualification),"BE1_profile; finite sources pending secondary audit");
            if(c->world2d_owner)snprintf(j->qualification,sizeof(j->qualification),"BE2_edited_world_unqualified");
            j->substeps=c->world2d_owner?c->world2d_controls.substeps:c->cloth3d_active?c->cloth3d_world.source.substeps:c->mechanics_substeps_per_tick;j->start_time=c->sim_loop.simulation_time_seconds;j->fixed_dt=c->sim_loop.policy.fixed_dt_seconds;
            if(c->cloth3d_active)(void)snprintf(j->profile,sizeof(j->profile),"%.70s; it=%u",cap.profile,c->cloth3d_world.source.iterations);
            else if(c->scalable_cloth_active)
                (void)snprintf(j->profile,sizeof(j->profile),"%.70s; it=%u",cap.profile,c->scalable_cloth_world.source.solve_profile.projection_iterations_per_substep);
            else (void)snprintf(j->profile,sizeof(j->profile),"%s",cap.profile);
            (void)snprintf(j->probe,sizeof(j->probe),"%s",(c->scalable_cloth_active || c->cloth3d_active)?"mean cloth point y (m)":cap.source_version==6u?"mean deformable point y (m)":"point 1 y (m)");
            if(c->world2d_owner)(void)snprintf(j->probe,sizeof(j->probe),"%s",cms_world2d_definition(c->world2d_owner)->point_count?"mean world point y (m)":"mean rigid center y (m)");
            char authored[65536];size_t authored_bytes=0;j->source_digest=UINT64_C(14695981039346656037);
            if(c->world2d_owner)j->source_digest=world_digest;
            else if(connected_mechanics_sim_project_serialize(&c->project_session.document,authored,sizeof(authored),&authored_bytes).code==CONNECTED_MECHANICS_PROJECT_OK)
                for(size_t k=0;k<authored_bytes;k++){j->source_digest^=(unsigned char)authored[k];j->source_digest*=UINT64_C(1099511628211);}
            else j->source_digest=0;
            j->deadline_ns=core_time_now_ns()+deadline_ms*UINT64_C(1000000);(void)snprintf(j->state,sizeof(j->state),"running");h->job_count++;h->active=j;
            cms_out(o,"{\"code\":\"ok\",\"job_id\":\"%llu\",\"requested_ticks\":\"%llu\",\"baseline_artifact\":%u,\"message\":\"Job admitted; immutable receipt, live job status separate\"}",(unsigned long long)j->id,(unsigned long long)j->requested,j->baseline_artifact);
}
