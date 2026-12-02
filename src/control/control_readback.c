#include "control_internal.h"
#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include <stdio.h>
#include <string.h>
#include <unistd.h>
void cms_out(CmsOutput *o,const char *format,...) {
    if(!o->valid || o->length>=o->capacity)return;
    va_list ap;va_start(ap,format);int n=vsnprintf(o->data+o->length,o->capacity-o->length,format,ap);va_end(ap);
    if(n<0 || (size_t)n>=o->capacity-o->length){o->valid=false;return;}o->length+=(size_t)n;
}
void cms_string(CmsOutput *o,const char *s) {
    cms_out(o,"\"");
    for(const unsigned char *v=(const unsigned char *)s;*v;v++) {
        if(*v=='"' || *v=='\\')cms_out(o,"\\%c",*v);
        else if(*v<32)cms_out(o,"\\u%04x",(unsigned)*v);else cms_out(o,"%c",*v);
    }
    cms_out(o,"\"");
}
void cms_identity_json(CmsOutput *o,ConnectedMechanicsSessionIdentity id) {
    cms_out(o,"{\"session_id\":\"%llu\",\"run_id\":\"%llu\",\"source_revision\":\"%llu\",\"accepted_revision\":\"%llu\"}",
        (unsigned long long)id.session_id,(unsigned long long)id.run_id,(unsigned long long)id.source_revision,(unsigned long long)id.accepted_revision);
}
void cms_error(CmsOutput *o,const char *code,const char *message) {
    cms_out(o,"{\"code\":");cms_string(o,code);cms_out(o,",\"message\":");cms_string(o,message);cms_out(o,"}");
}
static void metric(CmsOutput *o,const ConnectedMechanicsSessionMetric *m) {
    cms_out(o,"{\"available\":%s,\"value\":",m->available?"true":"false");
    if(m->available)cms_out(o,"%.17g",m->value);else cms_out(o,"null");
    cms_out(o,",\"units\":");cms_string(o,m->units);cms_out(o,",\"reason\":");cms_string(o,m->reason);cms_out(o,"}");
}
void cms_status_json(const ConnectedMechanicsAppContext *c,CmsOutput *o) {
    ConnectedMechanicsSessionReadback s;
    if(!connected_mechanics_sim_session_read(c,&s)){cms_error(o,"invalid","Session unavailable");return;}
    const CmsControlHost *h=c->control_host;
    cms_out(o,"{\"code\":\"ok\",\"schema\":\"cms-control/v1\",\"instance_id\":");cms_string(o,h->instance);
    cms_out(o,",\"pid\":%ld,\"ownership\":\"%s\",\"identity\":",(long)getpid(),h->headless?"headless_runtime":"desktop_runtime");cms_identity_json(o,s.identity);
    cms_out(o,",\"tick\":\"%llu\",\"time_s\":%.17g,\"paused\":%s,\"ui_draft_active\":%s,\"agent_draft_revision\":\"%llu\",\"backend\":",
        (unsigned long long)s.accepted_tick,s.accepted_time_seconds,s.paused?"true":"false",s.draft_active?"true":"false",(unsigned long long)h->draft_revision);
    cms_string(o,s.capability.backend_name);cms_out(o,",\"capabilities\":{\"play\":%s,\"step\":%s,\"reset\":%s,\"apply_source\":%s,\"edit_draft\":%s,\"profile\":",
        s.capability.play && !h->headless?"true":"false",s.capability.step?"true":"false",s.capability.reset?"true":"false",s.capability.apply_source?"true":"false",s.capability.edit_draft?"true":"false");
    cms_string(o,s.capability.profile);cms_out(o,",\"restriction\":");cms_string(o,s.capability.restriction);cms_out(o,",\"calibration\":");cms_string(o,s.capability.calibration);
    cms_out(o,",\"source_version\":%u,\"contact_mode\":%u,\"point_capacity\":%zu,\"body_capacity\":%zu,\"connection_capacity\":%zu,\"constraint_capacity\":%zu,\"joint_capacity\":%zu},\"energy\":",
        s.capability.source_version,s.capability.contact_mode,s.capability.point_capacity,s.capability.body_capacity,s.capability.connection_capacity,s.capability.constraint_capacity,s.capability.joint_capacity);
    if(c->cloth3d_active) {
        const CmsCloth3dDiagnostics *d=&c->cloth3d_world.diagnostics;
        cms_out(o,"{\"available\":true,\"value\":%.17g,\"units\":\"J\",\"reason\":\"\",\"kinetic_j\":%.17g,\"elastic_j\":%.17g,\"gravity_j\":%.17g,\"external_work_j\":%.17g,\"damping_loss_j\":%.17g,\"integration_defect_j\":%.17g,\"projection_position_work_j\":%.17g,\"projection_velocity_work_j\":%.17g,\"contact_position_work_j\":%.17g,\"contact_velocity_loss_j\":%.17g,\"contact_impulse_ns\":%.17g,\"ledger_residual_j\":%.17g}",d->total_j,d->kinetic_j,d->elastic_j,d->gravity_j,d->external_work_j,d->damping_loss_j,d->integration_defect_j,d->projection_position_work_j,d->projection_velocity_work_j,d->contact_position_work_j,d->contact_velocity_loss_j,d->contact_impulse_ns,d->ledger_residual_j);
        cms_out(o,",\"surface3d_diagnostics\":{\"maximum_depth_m\":%.17g,\"normal_variation\":%.17g,\"minimum_area_m2\":%.17g,\"anchor_error_m\":%.17g,\"anchor_reaction_n\":%.17g,\"worst_triangle\":%u,\"worst_hinge\":%u,\"last_substep_work\":%u}",d->maximum_depth_m,d->normal_variation,d->minimum_area_m2,d->anchor_error_m,d->anchor_reaction_n,d->worst_triangle,d->worst_hinge,d->work);
    } else metric(o,&s.energy);cms_out(o,",\"maximum_residual\":");metric(o,&s.maximum_residual);cms_out(o,",\"maximum_penetration\":");metric(o,&s.maximum_penetration);cms_out(o,",\"active_contacts\":");metric(o,&s.active_contacts);
    cms_out(o,",\"family_residuals\":[");for(size_t i=0;i<6;i++){if(i)cms_out(o,",");metric(o,&s.family_residuals[i]);}cms_out(o,"],\"fault\":");cms_string(o,s.fault);cms_out(o,",\"recovery\":");cms_string(o,s.recovery);
    cms_out(o,",\"attempted_ticks\":%u,\"attempted_substeps\":\"%llu\",\"backlog_s\":%.17g,\"published_cloth_step\":\"%llu\",\"timings\":[",s.advance.attempted_ticks_completed,(unsigned long long)s.advance.attempted_substeps_completed,s.time.backlog_seconds,(unsigned long long)s.published_cloth_step);
    for(unsigned i=0;i<CMS_PROFILE_STAGE_COUNT;i++){const ConnectedMechanicsSessionTiming *t=&s.timings[i];if(i)cms_out(o,",");cms_out(o,"{\"stage\":");cms_string(o,connected_mechanics_sim_session_profile_name((ConnectedMechanicsSessionProfileStage)i));cms_out(o,",\"samples\":\"%llu\",\"last_ns\":\"%llu\",\"total_ns\":\"%llu\",\"max_ns\":\"%llu\"}",(unsigned long long)t->samples,(unsigned long long)t->last_ns,(unsigned long long)t->total_ns,(unsigned long long)t->maximum_ns);}
    cms_out(o,"],\"run_state\":%u,\"presentation_fault\":%u,\"advance_failed_stage\":%u,\"render_sequence\":\"%llu\",\"draft_token\":\"%llu\",\"pending_native_commands\":%zu,\"trace_samples\":%zu,\"trace_markers\":%zu,\"trace_finalized\":%s",(unsigned)s.run_state,(unsigned)s.presentation_fault,(unsigned)s.advance.failed_stage,(unsigned long long)s.render_sequence,(unsigned long long)s.draft_token,core_queue_ring_size(&c->command_system.queue),c->sim_trace.sample_count,c->sim_trace.marker_count,c->sim_trace.finalized?"true":"false");
    cms_out(o,",\"limits\":{\"direct_ticks\":32,\"job_ticks\":65536,\"deadline_ms\":60000,\"query_rows\":32,\"receipts\":128,\"receipts_used\":%zu,\"jobs\":16,\"artifacts\":64,\"artifact_bytes\":2097152,\"artifact_read_bytes\":32768,\"receipt_lifetime\":\"this owner process; no eviction\"},\"active_job\":",h->receipt_count);
    if(h->active)cms_job_json(h->active,o);else cms_out(o,"null");
    cms_out(o,",\"world_candidate\":");CmsWireRequest world={.op=14};cms_world2d_query(c,&world,o);cms_out(o,"}");
}
void cms_catalog_json(const ConnectedMechanicsAppContext *c,CmsOutput *o) {
    (void)c;cms_out(o,"{\"code\":\"ok\",\"presets\":[");
    for(size_t i=0;i<connected_mechanics_sim_mechanics_preset_count();i++) {
        const ConnectedMechanicsMechanicsPreset *p=connected_mechanics_sim_mechanics_preset_at(i);
        if(i)cms_out(o,",");cms_out(o,"{\"index\":%zu,\"scalable\":false,\"id\":",i);cms_string(o,p->id);cms_out(o,",\"name\":");cms_string(o,p->label);cms_out(o,"}");
    }
    for(size_t i=0;i<connected_mechanics_sim_scalable_cloth_preset_count();i++) {
        ConnectedMechanicsScalableClothSource s;if(!connected_mechanics_sim_scalable_cloth_preset_at(i,&s))continue;
        cms_out(o,",{\"index\":%zu,\"scalable\":true,\"id\":",i);cms_string(o,s.scene_id);cms_out(o,"}");
    }
    cms_out(o,"],\"source_format\":\"CMS authored project: legacy 1.24, cloth 3D 1.25, coupled 2D 1.26; source text is distinct from exact checkpoint\",\"checkpoint_format\":\"CMS exact v1 in core_pack; trusted local, identical source/ABI only\"}");
}
void cms_query_json(const ConnectedMechanicsAppContext *c,const CmsWireRequest *q,CmsOutput *o) {
    if(q->args[0]>CMS_SESSION_CONTACTS || q->args[2]>32){cms_error(o,"invalid","Query exceeds bounded collection/32 rows");return;}
    if(q->args[0]==CMS_SESSION_CONTACTS && c->project_session.document.mixed_scene_present && c->project_session.document.mixed_scene.version==6u){cms_coupled_query_json(c,q,o);return;}
    ConnectedMechanicsSessionEntity rows[32];
    ConnectedMechanicsSessionQueryReceipt r=connected_mechanics_sim_session_query(c,(ConnectedMechanicsSessionCollection)q->args[0],(size_t)q->args[1],rows,(size_t)q->args[2]);
    cms_out(o,"{\"code\":\"%s\",\"identity\":",r.available?"ok":"unsupported");cms_identity_json(o,r.identity);
    cms_out(o,",\"tick\":\"%llu\",\"time_s\":%.17g,\"total\":%zu,\"returned\":%zu,\"truncated\":%s,\"reason\":",(unsigned long long)r.accepted_tick,r.accepted_time_seconds,r.total,r.returned,r.truncated?"true":"false");cms_string(o,r.reason);cms_out(o,",\"rows\":[");
    for(size_t i=0;i<r.returned;i++) {const ConnectedMechanicsSessionEntity *v=&rows[i];if(i)cms_out(o,",");
        cms_out(o,"{\"id\":{\"session_id\":\"%llu\",\"source_revision\":\"%llu\",\"kind\":%u,\"index\":%zu},\"name\":",(unsigned long long)v->id.session_id,(unsigned long long)v->id.source_revision,(unsigned)v->id.kind,v->id.index);cms_string(o,v->name);cms_out(o,",\"family\":");cms_string(o,v->family);cms_out(o,",\"fixed\":%s,\"endpoints\":[",v->fixed?"true":"false");
        for(size_t j=0;j<v->endpoint_count;j++){if(j)cms_out(o,",");cms_out(o,"{\"session_id\":\"%llu\",\"source_revision\":\"%llu\",\"kind\":%u,\"index\":%zu}",(unsigned long long)v->endpoints[j].session_id,(unsigned long long)v->endpoints[j].source_revision,(unsigned)v->endpoints[j].kind,v->endpoints[j].index);}cms_out(o,"]");
#define FIELD(n) cms_out(o,",\"" #n "\":");metric(o,&v->n)
        FIELD(x);FIELD(y);FIELD(z);FIELD(velocity_x);FIELD(velocity_y);FIELD(velocity_z);FIELD(mass);FIELD(angle);FIELD(rest);FIELD(compliance);FIELD(residual);
#undef FIELD
        cms_out(o,"}");
    }cms_out(o,"]}");
}
void cms_source_json(const ConnectedMechanicsAppContext *c,CmsOutput *o) {
    if(c&&c->world2d_owner){cms_error(o,"unsupported","World binary source export integration pending; legacy document is not world authority");return;}
    char data[CMS_CTL_INPUT];size_t bytes=0;
    if(connected_mechanics_sim_project_serialize(&c->project_session.document,data,sizeof(data),&bytes).code!=CONNECTED_MECHANICS_PROJECT_OK){cms_error(o,"failed","Source serialization failed");return;}
    cms_out(o,"{\"code\":\"ok\",\"identity\":");cms_identity_json(o,connected_mechanics_sim_session_identity(c));cms_out(o,",\"text\":");cms_string(o,data);cms_out(o,"}");
}
void cms_base64(CmsOutput *o,const unsigned char *s,size_t n) {
    static const char b[]="ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";cms_out(o,"\"");
    for(size_t i=0;i<n;i+=3){uint32_t v=(uint32_t)s[i]<<16;if(i+1<n)v|=(uint32_t)s[i+1]<<8;if(i+2<n)v|=s[i+2];cms_out(o,"%c%c%c%c",b[(v>>18)&63],b[(v>>12)&63],i+1<n?b[(v>>6)&63]:'=',i+2<n?b[v&63]:'=');}cms_out(o,"\"");
}
