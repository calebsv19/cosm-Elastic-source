#include "control_internal.h"
#include "connected_mechanics_sim/runtime/world2d_session.h"
#include "connected_mechanics_sim/render/world2d_view.h"
#include <stdio.h>

bool cms_control_world_candidate_pending(const ConnectedMechanicsAppContext *c) {
    return c&&c->control_host&&c->control_host->world_draft;
}
bool cms_control_world_candidate_ready(const ConnectedMechanicsAppContext *c) {
    return cms_control_world_candidate_pending(c)&&c->control_host->world_draft_validated&&
        connected_mechanics_sim_session_identity_equal(c->control_host->world_draft_base,connected_mechanics_sim_session_identity(c));
}
void cms_world2d_candidate_validate(ConnectedMechanicsAppContext *c,CmsWorld2DOwner *candidate,CmsOutput *o) {
    CmsControlHost *h=c->control_host;h->world_draft_validated=false;
    const CmsWorld2DStorage *s=cms_world2d_storage(candidate);uint64_t work=0;
    if(!h->headless) {
        if(!cms_world2d_native_source_supported(cms_world2d_definition(candidate))||c->sim_loop.policy.fixed_dt_seconds!=1.0/120.0) {
            snprintf(h->world_draft_notice,sizeof(h->world_draft_notice),"Candidate exceeds native geometry or cadence limits; accepted scene retained.");
            cms_error(o,"unsupported",h->world_draft_notice);return;
        }
        CmsWorld2DReport preview={0};CmsWorld2DResult result=cms_world2d_step(candidate,&h->world_draft_controls,&preview);
        work=preview.attempted_work;
        if(result!=CMS_WORLD2D_OK) {
            const char *reason=result==CMS_WORLD2D_WORK_LIMIT?"work limit":result==CMS_WORLD2D_MOTION_LIMIT?"motion limit":
                result==CMS_WORLD2D_MATERIAL_LIMIT?"material limit":result==CMS_WORLD2D_CONSTRAINT_LIMIT?"constraint limit":"invalid numerical state";
            snprintf(h->world_draft_notice,sizeof(h->world_draft_notice),"Candidate preview rejected: %s. Accepted scene retained; Revert to discard.",reason);
            cms_out(o,"{\"code\":\"invalid\",\"preview_result\":%u,\"attempted_work\":\"%llu\",\"message\":",(unsigned)result,(unsigned long long)work);
            cms_string(o,h->world_draft_notice);cms_out(o,"}");return;
        }
    }
    h->world_draft_validated=true;
    snprintf(h->world_draft_notice,sizeof(h->world_draft_notice),"Candidate validated; Apply to replace, Revert to discard. Wider behavior unqualified.");
    cms_out(o,"{\"code\":\"ok\",\"allocation_bytes\":%zu,\"checkpoint_bytes\":%zu,\"preview_ticks\":%u,\"attempted_work\":\"%llu\",\"physical_qualification\":\"edited_world_unqualified\"}",s->allocation_bytes,s->checkpoint_payload_bytes,h->headless?0u:1u,(unsigned long long)work);
}
void cms_world2d_candidate_apply(ConnectedMechanicsAppContext *c,CmsWorld2DOwner *candidate,CmsOutput *o) {
    CmsControlHost *h=c->control_host;
    ConnectedMechanicsSessionCode code=cms_world2d_session_apply(c,h->world_draft_base,cms_world2d_definition(candidate),&h->world_draft_controls);
    if(code!=CMS_SESSION_OK){cms_error(o,code==CMS_SESSION_UNSUPPORTED?"unsupported":code==CMS_SESSION_STALE?"stale":"blocked","World owner rejected candidate; accepted scene retained");return;}
    cms_world2d_draft_clear(h);
    if(!h->headless) {
        snprintf(c->world2d_label,sizeof(c->world2d_label),"Agent world variation");
        cms_world2d_native_present(c);
        snprintf(c->command_system.message,sizeof(c->command_system.message),"Agent variation applied paused at tick zero; wider behavior unqualified.");
    }
    cms_error(o,"ok","World candidate applied paused at tick zero through the application owner");
}
bool cms_control_world_candidate_action(ConnectedMechanicsAppContext *c,bool apply) {
    if(!cms_control_world_candidate_pending(c))return false;
    CmsControlHost *h=c->control_host;
    if(!apply){cms_world2d_draft_clear(h);return true;}
    if(!cms_control_world_candidate_ready(c)||!c->sim_loop.paused||h->active||h->closing||c->dynamic_edit_mode||c->rigid_edit_mode)return false;
    CmsWorld2DOwner *candidate=NULL;
    if(cms_world2d_source_read(h->world_draft,h->world_draft_bytes,&candidate)!=CMS_WORLD2D_OK)return false;
    char text[512];CmsOutput o={text,0,sizeof(text),true};
    cms_world2d_candidate_apply(c,candidate,&o);cms_world2d_destroy(candidate);
    return o.valid&&!h->world_draft;
}
