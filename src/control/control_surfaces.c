#include "control_internal.h"
#include "connected_mechanics_sim/surface/surface.h"
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>
void cms_surface_json(const ConnectedMechanicsAppContext *c,CmsOutput *o) {
    char message[160];bool available=cms_surface_preflight(c,message,sizeof(message));const CmsControlHost *h=c->control_host;
    bool admission=available && h && !h->active && !h->closing && !h->draft && !core_queue_ring_size(&c->command_system.queue) && CMS_CTL_ARTIFACTS-h->artifact_count>=2 && CMS_CTL_RECEIPTS-h->receipt_count>=1;
    uint64_t end=c->cloth3d_active?cms_c3_export_horizon(&c->cloth3d_world.source):120u;
    cms_out(o,"{\"code\":\"ok\",\"available\":%s,\"admission_available\":%s,\"slots_required\":2,\"artifact_slots_free\":%zu,\"sequence_frames\":13,\"sequence_ticks\":\"%s\",\"sequence_policy\":\"offline independent frames; no interpolation; guarded steps advance\",\"units\":\"meters\",\"message\":",available?"true":"false",admission?"true":"false",h?CMS_CTL_ARTIFACTS-h->artifact_count:0,end==600?"0,50,...,600":"0,10,...,120");cms_string(o,message);cms_out(o,",\"export_end_tick\":\"%llu\",\"full_sequence_slots_required\":26,\"full_sequence_capacity_available\":%s}",(unsigned long long)end,h&&CMS_CTL_ARTIFACTS-h->artifact_count>=26?"true":"false");
}
void cms_surface_export(ConnectedMechanicsAppContext *c,CmsOutput *o) {
    CmsControlHost *h=c->control_host;char message[160];
    if(!cms_surface_preflight(c,message,sizeof(message))){cms_error(o,"unsupported",message);return;}
    if(h->draft || h->active || h->closing || core_queue_ring_size(&c->command_system.queue)){cms_error(o,"blocked","Finish pending agent/native operations before surface export");return;}
    if(CMS_CTL_ARTIFACTS-h->artifact_count<2){cms_error(o,"quota","Two artifact slots required; accepted state and artifact ledger retained");return;}
    char stage[1024],manifest[65536];cms_artifact_path(h,(uint32_t)h->artifact_count+1,"surface-stage",stage,sizeof(stage));
    if(access(stage,F_OK)==0){cms_error(o,"blocked","Existing surface staging file retained; inspect owner output before retry");return;}
    if(!cms_surface_write(c,stage,manifest,sizeof(manifest))){(void)unlink(stage);cms_error(o,"invalid","Surface capture failed; accepted state retained");return;}
    FILE *f=fopen(stage,"rb");char mesh[65536];size_t bytes=f?fread(mesh,1,sizeof(mesh)-1,f):0;bool ok=f && !ferror(f) && feof(f);if(f)fclose(f);(void)unlink(stage);mesh[bytes]=0;
    size_t before=h->artifact_count;uint32_t a=0,b=0;
    if(ok){a=cms_artifact_reserve(c,4);if(a)b=cms_artifact_reserve(c,c->cloth3d_active?6u:5u);ok=a && b && cms_artifact_save(c,a,mesh) && cms_artifact_save(c,b,manifest);}
    if(!ok){for(size_t i=before;i<h->artifact_count;i++){char path[1024];const char *suffixes[]={"meta","data","tmp"};for(size_t j=0;j<3;j++){cms_artifact_path(h,(uint32_t)i+1,suffixes[j],path,sizeof(path));(void)unlink(path);}memset(&h->artifacts[i],0,sizeof(h->artifacts[i]));}h->artifact_count=before;cms_error(o,"failed","Surface publication rolled back; accepted state and artifact slots retained");return;}
    char frame_sha[65];cms_surface_sha256(manifest,strlen(manifest),frame_sha);
    cms_out(o,"{\"code\":\"ok\",\"frame_sha256\":\"%s\",\"mesh\":",frame_sha);cms_artifact_json(&h->artifacts[a-1],o);cms_out(o,",\"frame\":");cms_artifact_json(&h->artifacts[b-1],o);cms_out(o,"}");
}
bool cms_control_native_surface(ConnectedMechanicsAppContext *c,char *message,size_t size) {
    if(!c || !c->control_host){snprintf(message,size,"Surface owner unavailable");return false;}
    char output[4096];CmsOutput o={output,0,sizeof(output),true};cms_surface_export(c,&o);
    bool ok=o.valid && strstr(output,"\"code\":\"ok\"");
    if(ok)snprintf(message,size,"Exported cloth at tick %llu; meters; mesh/frame artifacts %zu/%zu. A outputs; geometry only.",(unsigned long long)c->sim_loop.tick_index,c->control_host->artifact_count-1,c->control_host->artifact_count);
    else snprintf(message,size,"Surface export rejected. Pause supported cloth within its source export horizon, finish drafts; needs 2 free artifact slots.");return ok;
}
