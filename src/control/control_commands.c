#include "connected_mechanics_sim/live3d/live3d.h"
#include "control_internal.h"
#include "connected_mechanics_sim/project/project.h"
#include "core_time.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>
static uint64_t get64(const unsigned char *p){uint64_t v=0;for(unsigned i=0;i<8;i++)v|=(uint64_t)p[i]<<(i*8);return v;}
static uint32_t get32(const unsigned char *p){uint32_t v=0;for(unsigned i=0;i<4;i++)v|=(uint32_t)p[i]<<(i*8);return v;}
static const char *code(ConnectedMechanicsSessionCode c){static const char *const names[]={"ok","invalid","stale","unsupported","blocked","failed"};return (unsigned)c<6?names[c]:"failed";}
static CmsJob *job(CmsControlHost *h,uint64_t id){for(size_t i=0;i<h->job_count;i++)if(h->jobs[i].id==id)return &h->jobs[i];return NULL;}
static bool parse_source(const unsigned char *data,size_t size,ConnectedMechanicsProjectDocument *d){return data && size && connected_mechanics_sim_project_parse(data,size,d).code==CONNECTED_MECHANICS_PROJECT_OK;}
static void mutate(ConnectedMechanicsAppContext *c,const CmsWireRequest *q,CmsOutput *o) {
    CmsControlHost *h=c->control_host;ConnectedMechanicsSessionIdentity now=connected_mechanics_sim_session_identity(c);
    /* Cancellation uses immutable admission identity; progress cannot stale it. */
    if(q->op==107){CmsJob *j=job(h,q->args[0]);
        if(!j){cms_error(o,"not_found","Unknown job");return;}
        if(!connected_mechanics_sim_session_identity_equal(q->expected,j->admission)){cms_error(o,"stale","Cancellation must use original admission identity");return;}
        if(h->active==j)cms_job_finish(c,"cancelled","explicit cancellation at an accepted boundary");
        cms_out(o,"{\"code\":\"ok\",\"job_id\":\"%llu\",\"state\":",(unsigned long long)j->id);cms_string(o,j->state);cms_out(o,"}");return;}
    if(!connected_mechanics_sim_session_identity_equal(q->expected,now)){cms_error(o,"stale","Expected session/run/source/accepted identity differs");return;}
    if(h->closing){cms_error(o,"closing","Owner close was admitted; no new effects");return;}
    if(core_queue_ring_size(&c->command_system.queue)){cms_error(o,"ui_conflict","Pending native commands take priority; inspect again after their boundary");return;}
    if(h->active){cms_error(o,"busy","An admitted job owns advancement; inspect or cancel with admission identity");return;}
    if(c->dynamic_edit_mode || c->rigid_edit_mode){cms_error(o,"ui_conflict","Apply or Revert the native draft first");return;}
    if(c->live3d&&q->op!=100&&q->op!=101){cms_error(o,"unsupported","Live3D: use session steps and .cms restart; legacy authoring/export is unavailable");return;}
    if(c->review.active){cms_error(o,"review_read_only","Close saved-result review before changing the parked simulation");return;}
    if(q->op==100){
        if(q->args[0]>CMS_SESSION_RESET || q->args[0]==CMS_SESSION_APPLY_DRAFT ||
            (q->args[0]==CMS_SESSION_HORIZON && (q->args[1]<1 || q->args[1]>32))){cms_error(o,"invalid","Direct step limit is 1..32; use a job for larger work");return;}
        if(h->headless && q->args[0]==CMS_SESSION_PLAY){cms_error(o,"unsupported","Headless uses exact steps/jobs; Play requires an attached desktop");return;}
        uint64_t before=c->sim_loop.tick_index;ConnectedMechanicsSessionRequest r={(ConnectedMechanicsSessionOperation)q->args[0],now,q->args[1],NULL};
        ConnectedMechanicsSessionReceipt result=connected_mechanics_sim_session_execute(c,&r);
        cms_out(o,"{\"code\":");cms_string(o,code(result.code));cms_out(o,",\"message\":");cms_string(o,result.message);
        cms_out(o,",\"completed_ticks\":\"%llu\",\"tick\":\"%llu\",\"time_s\":%.17g}",(unsigned long long)(c->sim_loop.tick_index>=before?c->sim_loop.tick_index-before:0),(unsigned long long)c->sim_loop.tick_index,c->sim_loop.simulation_time_seconds);return;
    }
    if(!c->sim_loop.paused){cms_error(o,"blocked","Pause before authoring/checkpoint/job operations");return;}
    if(q->op>=115&&q->op<=119){cms_world2d_mutate(c,q,o);return;}
    if(h->world_draft&&(q->op==101||(q->op>=102&&q->op<=105)||q->op==112||q->op==113)){cms_error(o,"draft_conflict","Discard the world candidate before legacy source editing");return;}
    switch(q->op) {
        case 120:cms_world2d_export(c,o);break;
        case 114:cms_surface_export(c,o);break;
        case 112:
        case 113:cms_parameter_mutate(c,q,o);break;
        case 101:
            if(q->args[0]>1 || !connected_mechanics_sim_session_select_preset(c,q->args[0]!=0,(size_t)q->args[1]))cms_error(o,"invalid","Preset selection rejected; applied state retained");
            else cms_error(o,"ok","Preset source applied");break;
        case 102:{
            if(!q->bytes || memchr(q->payload,0,q->bytes)){cms_error(o,"invalid","Candidate text must be nonempty UTF-8 without NUL");break;}
            unsigned char *text=malloc(q->bytes+1);if(!text){cms_error(o,"failed","Candidate capacity unavailable");break;}
            memcpy(text,q->payload,q->bytes);text[q->bytes]=0;free(h->draft);h->draft=text;h->draft_bytes=q->bytes;h->draft_revision++;h->draft_base=now;
            cms_out(o,"{\"code\":\"ok\",\"draft_revision\":\"%llu\",\"bytes\":%zu,\"message\":\"Candidate retained separately; validation/apply are explicit\"}",(unsigned long long)h->draft_revision,h->draft_bytes);break;}
        case 103:
        case 104:{
            if(!h->draft || q->args[0]!=h->draft_revision){cms_error(o,"stale","Candidate revision missing or changed");break;}
            if(q->op==104 && !connected_mechanics_sim_session_identity_equal(h->draft_base,now)){cms_error(o,"stale","Candidate base changed; replace/review it before applying");break;}
            ConnectedMechanicsProjectDocument d;
            if(!parse_source(h->draft,h->draft_bytes,&d)){cms_error(o,"invalid","Candidate project grammar/validation failed; applied state retained");break;}
            ConnectedMechanicsSessionRequest r={q->op==103?CMS_SESSION_VALIDATE_SOURCE:CMS_SESSION_APPLY_SOURCE,now,0,&d};
            ConnectedMechanicsSessionReceipt result=connected_mechanics_sim_session_execute(c,&r);cms_error(o,code(result.code),result.message);
            if(q->op==104 && result.code==CMS_SESSION_OK){free(h->draft);h->draft=NULL;h->draft_bytes=0;}break;}
        case 105:
            if(q->args[0]!=h->draft_revision){cms_error(o,"stale","Candidate revision differs");break;}
            free(h->draft);h->draft=NULL;h->draft_bytes=0;cms_error(o,"ok","Candidate discarded; applied source retained");break;
        case 106:cms_job_start(c,q->args[0],q->args[1],o);break;
        case 108:
        case 110:{
            uint32_t id=cms_artifact_reserve(c,q->op==108?1u:2u);
            if(!id){cms_error(o,"quota","Artifact capacity unavailable before save");break;}
            if(!cms_artifact_save(c,id,NULL)){cms_error(o,"failed","Artifact save failed; accepted state retained");break;}
            cms_out(o,"{\"code\":\"ok\",\"artifact\":");cms_artifact_json(&h->artifacts[id-1],o);cms_out(o,"}");break;}
        case 109:{
            uint64_t raw=q->args[0];if(raw<1 || raw>h->artifact_count || h->artifacts[raw-1].kind!=1 || !cms_artifact_verify(h,(uint32_t)raw)){cms_error(o,"invalid","Exact artifact missing/changed/unavailable");break;}
            if(h->draft||h->world_draft){cms_error(o,"draft_conflict","Discard/review the agent candidate before restore");break;}
            char path[1024];cms_artifact_path(h,(uint32_t)raw,"data",path,sizeof(path));
            if(!cms_checkpoint_restore(c,path)){cms_error(o,"invalid","Checkpoint incompatible/invalid; accepted state retained");break;}
            cms_out(o,"{\"code\":\"ok\",\"origin\":");cms_artifact_json(&h->artifacts[raw-1],o);cms_out(o,"}");break;}
        case 111:
            if(!h->headless)cms_error(o,"unsupported","Native lifetime belongs to the user; close via its window");
            else {h->closing=true;cms_error(o,"ok","Headless owner will close normally after reply");}break;
        default:cms_error(o,"invalid","Unknown operation");break;
    }
}
void cms_control_dispatch(ConnectedMechanicsAppContext *c,const unsigned char *packet,size_t bytes,CmsOutput *o) {
    CmsControlHost *h=c->control_host;CmsWireRequest q={0};
    if(bytes<CMS_CTL_HEADER || memcmp(packet,"CMQ1",4)!=0 || get32(packet+104)>CMS_CTL_INPUT || bytes!=CMS_CTL_HEADER+(size_t)get32(packet+104) || get32(packet+108)!=0){cms_error(o,"invalid","Invalid bounded control frame");return;}
    q.op=get32(packet+4);q.request_id=get64(packet+8);q.expected=(ConnectedMechanicsSessionIdentity){get64(packet+16),get64(packet+24),get64(packet+32),get64(packet+40)};
    for(unsigned i=0;i<3;i++)q.args[i]=get64(packet+48+i*8);memcpy(q.instance,packet+72,32);q.instance[32]=0;q.payload=packet+CMS_CTL_HEADER;q.bytes=bytes-CMS_CTL_HEADER;
    if(strcmp(q.instance,h->instance)!=0){cms_error(o,"wrong_instance","Original instance differs; no automatic new-owner retry");return;}
    if(q.op>=100){
        if(q.op>120 || !q.request_id){cms_error(o,"invalid","Mutation requires known operation and nonzero request ID");return;}
        for(size_t i=0;i<h->receipt_count;i++){CmsReceipt *r=&h->receipts[i];if(r->id!=q.request_id)continue;
            if(r->bytes!=bytes || memcmp(r->request,packet,bytes)!=0)cms_error(o,"conflict","Request ID reused with different admitted arguments");else cms_out(o,"%s",r->result);return;}
        if(h->receipt_count==CMS_CTL_RECEIPTS){cms_error(o,"quota","Receipt ledger full; no eviction/reexecution in this instance");return;}
        unsigned char *copy=malloc(bytes);if(!copy){cms_error(o,"failed","Receipt capacity unavailable before effects");return;}memcpy(copy,packet,bytes);
        CmsReceipt *r=&h->receipts[h->receipt_count++];r->id=q.request_id;r->request=copy;r->bytes=bytes;
        /* Fixed result capacity is reserved with the ledger before effects. */
        char result[4096];CmsOutput inner={result,0,sizeof(result),true};ConnectedMechanicsSessionIdentity before=connected_mechanics_sim_session_identity(c);
        mutate(c,&q,&inner);CmsOutput stored={r->result,0,sizeof(r->result),true};
        cms_out(&stored,"{\"request_id\":\"%llu\",\"before\":",(unsigned long long)q.request_id);cms_identity_json(&stored,before);cms_out(&stored,",\"after\":");cms_identity_json(&stored,connected_mechanics_sim_session_identity(c));cms_out(&stored,",\"outcome\":%s}",inner.valid?result:"{\"code\":\"outcome_unknown\",\"message\":\"admitted; recover original identity\"}");
        cms_out(o,"%s",r->result);return;
    }
    switch(q.op){
        case 16:cms_world2d_readback(c,&q,o);break;
        case 14:
        case 15:cms_world2d_query(c,&q,o);break;
        case 12:cms_surface_json(c,o);break;
        case 10:cms_experiment_json(c,&q,o);break;
        case 11:cms_comparison_json(h,q.args[0],q.args[1],o);break;
        case 1:cms_status_json(c,o);break;
        case 2:cms_catalog_json(c,o);break;
        case 3:cms_query_json(c,&q,o);break;
        case 4:cms_source_json(c,o);break;
        case 5:{bool found=false;for(size_t i=0;i<h->receipt_count;i++)if(h->receipts[i].id==q.args[0]){cms_out(o,"%s",h->receipts[i].result);found=true;break;}if(!found)cms_error(o,"not_found","Request not admitted in this instance; no effect inferred");break;}
        case 6:cms_out(o,"{\"code\":\"ok\",\"draft_revision\":\"%llu\",\"base\":",(unsigned long long)h->draft_revision);cms_identity_json(o,h->draft_base);cms_out(o,",\"text\":");cms_string(o,h->draft?(const char *)h->draft:"");cms_out(o,"}");break;
        case 7:{CmsJob *j=job(h,q.args[0]);if(j)cms_job_json(j,o);else cms_error(o,"not_found","Unknown job");break;}
        case 8:cms_out(o,"{\"code\":\"ok\",\"retention\":\"private control root until explicit user cleanup; no automatic expiry\",\"artifacts\":[");for(size_t i=0;i<h->artifact_count;i++){if(i)cms_out(o,",");CmsArtifact view=h->artifacts[i];if(view.ready && !cms_artifact_verify(h,(uint32_t)i+1))view.ready=0;cms_artifact_json(&view,o);}cms_out(o,"]}");break;
        case 9:{
            if(q.args[0]<1 || q.args[0]>h->artifact_count || q.args[2]<1 || q.args[2]>32768 || !cms_artifact_verify(h,(uint32_t)q.args[0])){cms_error(o,"invalid","Artifact changed/unavailable or read quota exceeded");break;}
            const CmsArtifact *a=&h->artifacts[q.args[0]-1];if(q.args[1]>a->bytes){cms_error(o,"invalid","Read offset past artifact");break;}
            char path[1024];cms_artifact_path(h,a->index,"data",path,sizeof(path));int fd=open(path,O_RDONLY|O_NOFOLLOW);FILE *f=fd>=0?fdopen(fd,"rb"):NULL;if(fd>=0 && !f)close(fd);unsigned char data[32768];size_t want=(size_t)(a->bytes-q.args[1]);if(want>q.args[2])want=(size_t)q.args[2];
            if(!f || fseek(f,(long)q.args[1],SEEK_SET)!=0 || fread(data,1,want,f)!=want){if(f)fclose(f);cms_error(o,"failed","Artifact read failed");break;}fclose(f);
            cms_out(o,"{\"code\":\"ok\",\"artifact\":");cms_artifact_json(a,o);cms_out(o,",\"offset\":\"%llu\",\"returned\":%zu,\"data_base64\":",(unsigned long long)q.args[1],want);cms_base64(o,data,want);cms_out(o,"}");break;}
        default:cms_error(o,"invalid","Unknown read operation");break;
    }
}
