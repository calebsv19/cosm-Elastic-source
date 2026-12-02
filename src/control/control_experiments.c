#include "control_internal.h"
#include "connected_mechanics_sim/experiment/experiment.h"
#include "connected_mechanics_sim/project/project.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static void fields(const ConnectedMechanicsProjectDocument *d,CmsOutput *o) {
    CmsPhysicalField f[CMS_EXPERIMENT_FIELDS];size_t n=cms_experiment_fields(d,f);cms_out(o,"[");
    for(size_t i=0;i<n;i++){if(i)cms_out(o,",");cms_out(o,"{\"index\":%zu,\"name\":",i);cms_string(o,f[i].name);cms_out(o,",\"units\":");cms_string(o,f[i].unit);cms_out(o,",\"value\":%.17g,\"minimum\":%.17g,\"maximum\":%.17g}",f[i].value,f[i].minimum,f[i].maximum);}cms_out(o,"]");
}
void cms_experiment_json(const ConnectedMechanicsAppContext *c,const CmsWireRequest *q,CmsOutput *o) {
    const CmsControlHost *h=c->control_host;
    if(q->args[0]<1 || q->args[0]>16 || q->args[1]<1 || q->args[1]>128 || q->args[2]>64){cms_error(o,"invalid","Preflight requires 1..16 jobs and 1..128 planned mutations, 0..64 extra artifacts");return;}
    bool capacity=q->args[0]<=CMS_CTL_JOBS-h->job_count && 3*q->args[0]+q->args[2]<=CMS_CTL_ARTIFACTS-h->artifact_count && q->args[1]<=CMS_CTL_RECEIPTS-h->receipt_count;
    ConnectedMechanicsSessionCapability capability=connected_mechanics_sim_session_capability(c);
    bool eligible=capability.exact_horizon && !h->closing && c->sim_loop.paused && !h->active && !h->draft && !c->dynamic_edit_mode && !c->rigid_edit_mode && c->sim_loop.accumulator_seconds==0 && c->command_system.run_state!=CONNECTED_MECHANICS_RUN_FAULTED;
    cms_out(o,"{\"code\":\"ok\",\"examples\":[\"Spring reference\",\"Hanging cloth\",\"Tension rope\",\"3D cloth ripple\",\"3D plane drop\"],\"qualification\":\"Selected matrix v1 only; edited combinations require their own evidence. No generic contact/coupling qualification.\",\"mass_policy\":\"Held points included. 2D: authored point mass; 3D: areal density times rest triangle area\",\"damping_policy\":\"2D cloth retention rescales with dt. 3D drag is exp(-rate*dt), rate 1/s. Spring/external point drag use N s/m; none is viscosity\",\"fields\":");fields(&c->project_session.document,o);
    if(c->cloth3d_active){const CmsCloth3dSource *source=&c->project_session.document.cloth3d_source;
        cms_out(o,",\"cloth_object\":{\"schema\":\"cms_cloth_object/v1\",\"object_id\":\"cms_cloth_surface_v1\",\"units\":\"SI\",\"span_m\":%.17g,\"rest_area_m2\":%.17g,\"total_mass_kg\":%.17g,\"anchor_count\":%u,\"rest_layout\":",source->span_m,source->span_m*source->span_m,source->density_kg_m2*source->span_m*source->span_m,source->anchors==0?0u:source->anchors==1?2u:source->grid);cms_string(o,source->orientation?"horizontal_XZ":"vertical_XY");
        cms_out(o,",\"qualification\":");cms_string(o,cms_c3_qualified_case(source));cms_out(o,",\"bounded_horizon_ticks\":\"%llu\",\"export_end_tick\":\"%llu\",\"syntactic_admission\":\"typed fields/source validity; does not imply physical qualification\",\"mass_policy\":\"areal density times rest triangle area; includes held points\",\"load_policy\":\"rest-area vector pressure; Pa; not current-normal pressure\",\"optics\":\"unbound scene policy\"}",(unsigned long long)cms_c3_horizon(source),(unsigned long long)cms_c3_export_horizon(source));
    }
    cms_out(o,",\"candidate_fields\":");ConnectedMechanicsProjectDocument d;
    if(c->experiment_ui.draft)fields(&c->experiment_ui.candidate,o);
    else if(h->draft && connected_mechanics_sim_project_parse(h->draft,h->draft_bytes,&d).code==CONNECTED_MECHANICS_PROJECT_OK)fields(&d,o);else cms_out(o,"[]");
    cms_out(o,",\"candidate_origin\":");cms_string(o,c->experiment_ui.draft?"native":h->draft?"agent":"none");
    cms_out(o,",\"thickness_m\":null,\"contact_policy\":\"3D plane drop uses one frictionless endpoint plane. Other selected examples are noncontact. Skin is not volumetric thickness. No self-contact, CCD, calibrated fabric or general coupling qualification.\"");
    cms_out(o,",\"preflight\":{\"capacity_available\":%s,\"eligible_now\":%s,\"jobs_remaining\":%zu,\"artifacts_remaining\":%zu,\"receipts_remaining\":%zu,\"planned_jobs\":\"%llu\",\"planned_mutations\":\"%llu\",\"note\":\"Read-only estimate, no reservation; recheck at admission. J=jobs, A=artifacts, R=receipts. Three artifacts per job plus extra_artifacts; include rejected edits, cancellation, checkpoints and saves in mutation planning\"}}",capacity?"true":"false",eligible?"true":"false",CMS_CTL_JOBS-h->job_count,CMS_CTL_ARTIFACTS-h->artifact_count,CMS_CTL_RECEIPTS-h->receipt_count,(unsigned long long)q->args[0],(unsigned long long)q->args[1]);
}
void cms_parameter_mutate(ConnectedMechanicsAppContext *c,const CmsWireRequest *q,CmsOutput *o) {
    CmsControlHost *h=c->control_host;ConnectedMechanicsProjectDocument d;
    if(q->op==113) {
        d=c->project_session.document;
        if(h->draft){cms_error(o,"draft_conflict","Discard agent candidate before example replacement");return;}
        if(!cms_experiment_example((size_t)q->args[0],&d)){cms_error(o,"invalid","Unknown experiment example");return;}
        ConnectedMechanicsSessionRequest r={CMS_SESSION_APPLY_SOURCE,connected_mechanics_sim_session_identity(c),0,&d};
        ConnectedMechanicsSessionReceipt v=connected_mechanics_sim_session_execute(c,&r);
        cms_error(o,v.code==CMS_SESSION_OK?"ok":"invalid",v.message);return;
    }
    if(!h->draft || q->args[0]!=h->draft_revision || !connected_mechanics_sim_session_identity_equal(h->draft_base,connected_mechanics_sim_session_identity(c))) {cms_error(o,"stale","Retain a current candidate and its exact revision first");return;}
    if(connected_mechanics_sim_project_parse(h->draft,h->draft_bytes,&d).code!=CONNECTED_MECHANICS_PROJECT_OK){cms_error(o,"invalid","Correct invalid project text before typed editing");return;}
    char text[96];if(!q->bytes || q->bytes>=sizeof(text) || memchr(q->payload,0,q->bytes)){cms_error(o,"invalid","Expected bounded numeric text");return;}
    memcpy(text,q->payload,q->bytes);text[q->bytes]=0;char *end;double value=strtod(text,&end);
    if(end==text || *end || !cms_experiment_set(&d,(size_t)q->args[1],value)){cms_error(o,"invalid","Parameter/unit/domain rejected; prior candidate and applied state retained");return;}
    char *source=malloc(CMS_CTL_INPUT+1);size_t bytes=0;
    if(!source || connected_mechanics_sim_project_serialize(&d,source,CMS_CTL_INPUT+1,&bytes).code!=CONNECTED_MECHANICS_PROJECT_OK){free(source);cms_error(o,"failed","Candidate serialization failed; prior retained");return;}
    free(h->draft);h->draft=(unsigned char *)source;h->draft_bytes=bytes;h->draft_revision++;
    cms_out(o,"{\"code\":\"ok\",\"draft_revision\":\"%llu\",\"message\":\"Typed candidate edited; validate/apply remain explicit\"}",(unsigned long long)h->draft_revision);
}
void cms_comparison_json(const CmsControlHost *h,uint64_t a,uint64_t b,CmsOutput *o) {
    if(a<1 || b<1 || a>h->job_count || b>h->job_count){cms_error(o,"not_found","Two retained job IDs required");return;}
    const CmsJob *x=&h->jobs[a-1],*y=&h->jobs[b-1];
    if(strcmp(x->probe,y->probe) || x->fixed_dt!=y->fixed_dt){cms_error(o,"unsupported","Probe or cadence differs; no implicit interpolation or unit conversion");return;}
    cms_out(o,"{\"code\":\"ok\",\"job_a\":\"%llu\",\"job_b\":\"%llu\",\"state_a\":",(unsigned long long)a,(unsigned long long)b);cms_string(o,x->state);cms_out(o,",\"state_b\":");cms_string(o,y->state);
    cms_out(o,",\"partial\":%s,\"source_a\":\"%016llx\",\"source_b\":\"%016llx\",\"probe\":",(strcmp(x->state,"completed") || strcmp(y->state,"completed"))?"true":"false",(unsigned long long)x->source_digest,(unsigned long long)y->source_digest);cms_string(o,x->probe);cms_out(o,",\"profile_a\":");cms_string(o,x->profile);cms_out(o,",\"profile_b\":");cms_string(o,y->profile);
    cms_out(o,",\"requested_a\":\"%llu\",\"completed_a\":\"%llu\",\"requested_b\":\"%llu\",\"completed_b\":\"%llu\",\"rows\":[",(unsigned long long)x->requested,(unsigned long long)x->completed,(unsigned long long)y->requested,(unsigned long long)y->completed);
    size_t count=0;for(size_t i=0;i<x->sample_count;i++)for(size_t k=0;k<y->sample_count;k++) {
        uint64_t tx=x->samples[i].tick-x->start_tick,ty=y->samples[k].tick-y->start_tick;if(tx!=ty)continue;
        if(count++)cms_out(o,",");cms_out(o,"{\"elapsed_s\":%.17g,\"a_y_m\":",(double)tx*x->fixed_dt);
        if(x->samples[i].probe_available)cms_out(o,"%.17g",x->samples[i].probe_y);else cms_out(o,"null");cms_out(o,",\"b_y_m\":");
        if(y->samples[k].probe_available)cms_out(o,"%.17g",y->samples[k].probe_y);else cms_out(o,"null");cms_out(o,"}");
    }
    cms_out(o,"],\"matched_samples\":%zu,\"policy\":\"Exact common elapsed physical times only; missing samples are not zero or interpolated. See each job for requested/completed ticks, profile and accepted identities.\"}",count);
}

bool cms_control_native_source_available(const ConnectedMechanicsAppContext *c) {
    return c && (!c->control_host || (!c->control_host->draft && !c->control_host->world_draft && !c->control_host->active && !c->control_host->closing));
}
void cms_control_capacity(const ConnectedMechanicsAppContext *c,char *text,size_t size) {
    if(!c || !c->control_host){snprintf(text,size,"Local experiment control unavailable");return;}
    const CmsControlHost *h=c->control_host;
    snprintf(text,size,"Left: J%zu / A%zu / R%zu",CMS_CTL_JOBS-h->job_count,CMS_CTL_ARTIFACTS-h->artifact_count,CMS_CTL_RECEIPTS-h->receipt_count);
}
bool cms_control_native_trial(ConnectedMechanicsAppContext *c,char *message,size_t capacity) {
    if(!c || !c->control_host)return false;
    CmsControlHost *h=c->control_host;
    ConnectedMechanicsSessionCapability capability=connected_mechanics_sim_session_capability(c);
    if(!capability.exact_horizon || !cms_control_native_source_available(c) || !c->sim_loop.paused || h->active || h->draft || c->dynamic_edit_mode || c->rigid_edit_mode || h->job_count>=CMS_CTL_JOBS || h->artifact_count>CMS_CTL_ARTIFACTS-3) {
        snprintf(message,capacity,"Trial blocked: pause, finish/discard drafts and check remaining job/artifact capacity.");return false;
    }
    ConnectedMechanicsSessionRequest q={CMS_SESSION_RESET,connected_mechanics_sim_session_identity(c),0,NULL};
    if(connected_mechanics_sim_session_execute(c,&q).code!=CMS_SESSION_OK)return false;
    char result[4096];CmsOutput o={result,0,sizeof(result),true};uint64_t ticks=c->cloth3d_active&&cms_c3_horizon(&c->cloth3d_world.source)==600?600u:120u;cms_job_start(c,ticks,60000,&o);
    if(!h->active){snprintf(message,capacity,"Trial not admitted: %.100s",result);return false;}
    snprintf(message,capacity,"Trial %llu admitted: reset + %llu ticks, one tick per pump. Play/Pause cancels.",(unsigned long long)h->active->id,(unsigned long long)ticks);return true;
}
size_t cms_control_comparison_rows(const ConnectedMechanicsAppContext *c,char rows[14][160]) {
    if(!c || !c->control_host)return 0;const CmsControlHost *h=c->control_host;
    if(h->job_count<2){
        snprintf(rows[0],160,"Capacity left: %zu jobs, %zu artifacts, %zu agent receipts.",16-h->job_count,64-h->artifact_count,128-h->receipt_count);
        if(!h->job_count){snprintf(rows[1],160,"Run two trials to compare at common elapsed physical times.");return 2;}
        const CmsJob *j=&h->jobs[0];snprintf(rows[1],160,"Trial 1: %s; %llu/%llu ticks; %.6g s",j->state,(unsigned long long)j->completed,(unsigned long long)j->requested,j->current_time);
        snprintf(rows[2],160,"Source %016llx; %.50s",(unsigned long long)j->source_digest,j->profile);return 3;
    }
    const CmsJob *a=&h->jobs[h->job_count-2],*b=&h->jobs[h->job_count-1];
    snprintf(rows[0],160,"Trials %llu (%s %llu/%llu) / %llu (%s %llu/%llu)",(unsigned long long)a->id,a->state,(unsigned long long)a->completed,(unsigned long long)a->requested,(unsigned long long)b->id,b->state,(unsigned long long)b->completed,(unsigned long long)b->requested);
    snprintf(rows[1],160,"Sources %016llx / %016llx; common elapsed seconds / y metres",(unsigned long long)a->source_digest,(unsigned long long)b->source_digest);
    if(strcmp(a->probe,b->probe) || a->fixed_dt!=b->fixed_dt){snprintf(rows[2],160,"Probe/cadence differs: comparison unavailable. No implicit interpolation.");return 3;}
    snprintf(rows[2],160,"Profiles %.65s / %.65s",a->profile,b->profile);
    snprintf(rows[3],160,"Probe %.40s; %.6g Hz; substeps %u/%u",a->probe,1./a->fixed_dt,a->substeps,b->substeps);
    snprintf(rows[4],160,"Accepted run:revision %llu:%llu / %llu:%llu; sample subset",(unsigned long long)a->current.run_id,(unsigned long long)a->current.accepted_revision,(unsigned long long)b->current.run_id,(unsigned long long)b->current.accepted_revision);
    size_t count=5;size_t every=(a->sample_count+6)/7;
    for(size_t i=0;i<a->sample_count && count<14;i+=every)for(size_t k=0;k<b->sample_count;k++) {
        uint64_t tx=a->samples[i].tick-a->start_tick,ty=b->samples[k].tick-b->start_tick;
        if(tx!=ty)continue;
        if(a->samples[i].probe_available && b->samples[k].probe_available)snprintf(rows[count++],160,"%.4g s | %.6g m | %.6g m",(double)tx*a->fixed_dt,a->samples[i].probe_y,b->samples[k].probe_y);
        else snprintf(rows[count++],160,"%.4g s | unavailable measurements",(double)tx*a->fixed_dt);
    }
    return count;
}
