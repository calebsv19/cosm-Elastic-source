#include "control_internal.h"
#include "connected_mechanics_sim/runtime/world2d_session.h"
#include "connected_mechanics_sim/session/session.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
void cms_world2d_draft_clear(CmsControlHost *h)
{free(h->world_draft);h->world_draft=NULL;h->world_draft_bytes=h->world_draft_received=0;h->world_draft_validated=false;h->world_draft_notice[0]=0;}
void cms_world2d_query(const ConnectedMechanicsAppContext *c,const CmsWireRequest *q,CmsOutput *o)
{
    const CmsControlHost *h=c->control_host;
    if(q->op==14){cms_out(o,"{\"code\":\"ok\",\"present\":%s,\"revision\":\"%llu\",\"bytes\":%zu,\"received\":%zu,\"base\":",h->world_draft?"true":"false",(unsigned long long)h->world_draft_revision,h->world_draft_bytes,h->world_draft_received);cms_identity_json(o,h->world_draft_base);cms_out(o,",\"validated\":%s,\"base_current\":%s,\"notice\":",h->world_draft_validated?"true":"false",connected_mechanics_sim_session_identity_equal(h->world_draft_base,connected_mechanics_sim_session_identity(c))?"true":"false");cms_string(o,h->world_draft_notice);cms_out(o,"}");return;}
    if(!c->world2d_owner){cms_error(o,"unsupported","Select a world source first");return;}
    if(q->args[2]!=0||q->args[1]<1||q->args[1]>32768||q->args[0]>cms_world2d_source_size(c->world2d_owner)){cms_error(o,"invalid","Source range requires offset and 1..32768 byte capacity");return;}
    unsigned char data[32768];size_t n=0;
    if(!cms_world2d_source_range(c->world2d_owner,(size_t)q->args[0],data,(size_t)q->args[1],&n)){cms_error(o,"invalid","Source range outside canonical bytes");return;}
    cms_out(o,"{\"code\":\"ok\",\"schema\":\"CMSW2D%u\",\"source_bytes\":%zu,\"offset\":\"%llu\",\"returned\":%zu,\"identity\":",cms_world2d_definition(c->world2d_owner)->schema,cms_world2d_source_size(c->world2d_owner),(unsigned long long)q->args[0],n);cms_identity_json(o,connected_mechanics_sim_session_identity(c));cms_out(o,",\"controls\":{\"substeps\":%u,\"work_limit\":\"%llu\",\"maximum_displacement_m\":%.17g},\"data_base64\":",c->world2d_controls.substeps,(unsigned long long)c->world2d_controls.work_limit,c->world2d_controls.maximum_displacement);cms_base64(o,data,n);cms_out(o,"}");
}
void cms_world2d_mutate(ConnectedMechanicsAppContext *c,const CmsWireRequest *q,CmsOutput *o)
{
    CmsControlHost *h=c->control_host;
    if(h->draft){cms_error(o,"draft_conflict","Discard the legacy candidate before world authoring");return;}
    if(q->op==115){
        if(h->world_draft){cms_error(o,"draft_conflict","Discard the current world candidate explicitly before beginning another");return;}
        if(q->args[0]<80||q->args[0]>CMS_CTL_FILE_LIMIT||q->args[1]<1||q->args[1]>CMS_WORLD2D_MAX_SUBSTEPS||q->args[2]==0||q->bytes!=8||h->world_draft_revision==UINT64_MAX){cms_error(o,"invalid","Invalid world source size or solver controls");return;}
        uint64_t bits=0;for(size_t i=0;i<8;i++)bits=(bits<<8)|q->payload[i];double displacement;memcpy(&displacement,&bits,8);
        if(!isfinite(displacement)||displacement<=0){cms_error(o,"invalid","Maximum displacement must be finite positive meters");return;}
        unsigned char *data=malloc((size_t)q->args[0]);if(!data){cms_error(o,"failed","World candidate capacity unavailable before effects");return;}
        h->world_draft_validated=false;snprintf(h->world_draft_notice,sizeof(h->world_draft_notice),"Uploading separate world candidate.");
        h->world_draft=data;h->world_draft_bytes=(size_t)q->args[0];h->world_draft_received=0;h->world_draft_revision++;
        h->world_draft_base=connected_mechanics_sim_session_identity(c);h->world_draft_controls=(CmsWorld2DStepControls){(uint32_t)q->args[1],q->args[2],displacement};
        cms_out(o,"{\"code\":\"ok\",\"revision\":\"%llu\",\"bytes\":%zu}",(unsigned long long)h->world_draft_revision,h->world_draft_bytes);return;
    }
    if(!h->world_draft||q->args[0]!=h->world_draft_revision){cms_error(o,"stale","World candidate revision missing or changed");return;}
    if(q->op==119){cms_world2d_draft_clear(h);cms_error(o,"ok","World candidate discarded; accepted source retained");return;}
    if(!connected_mechanics_sim_session_identity_equal(h->world_draft_base,connected_mechanics_sim_session_identity(c))){cms_error(o,"stale","World candidate base changed; discard/review before applying");return;}
    if(q->op==116){
        if(q->args[1]!=h->world_draft_received||q->args[2]!=0||q->bytes<1||q->bytes>32768||q->bytes>h->world_draft_bytes-h->world_draft_received){cms_error(o,"invalid","Append requires exact next offset and bounded remaining bytes");return;}
        h->world_draft_validated=false;
        memcpy(h->world_draft+h->world_draft_received,q->payload,q->bytes);h->world_draft_received+=q->bytes;
        cms_out(o,"{\"code\":\"ok\",\"revision\":\"%llu\",\"received\":%zu}",(unsigned long long)h->world_draft_revision,h->world_draft_received);return;
    }
    if(q->args[1]!=0||q->args[2]!=0||q->bytes!=0||h->world_draft_received!=h->world_draft_bytes){cms_error(o,"invalid","World source must be complete before validation or apply");return;}
    if(q->op==118&&!h->headless&&!cms_control_world_candidate_ready(c)){cms_error(o,"blocked","Validate this current native candidate before Apply; accepted scene retained");return;}
    CmsWorld2DOwner *candidate=NULL;CmsWorld2DResult result=cms_world2d_source_read(h->world_draft,h->world_draft_bytes,&candidate);
    if(result!=CMS_WORLD2D_OK){h->world_draft_validated=false;snprintf(h->world_draft_notice,sizeof(h->world_draft_notice),"Invalid world source; accepted scene retained. Revert to discard.");cms_error(o,"invalid",h->world_draft_notice);return;}
    if(q->op==117)cms_world2d_candidate_validate(c,candidate,o);
    else if(q->op==118)cms_world2d_candidate_apply(c,candidate,o);
    else cms_error(o,"invalid","Unknown world operation");
    cms_world2d_destroy(candidate);
}
