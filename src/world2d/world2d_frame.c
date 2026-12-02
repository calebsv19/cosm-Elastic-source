#include "world2d_internal.h"
#include <string.h>
bool cms_world2d_frame_active(const CmsWorld2DOwner *w){return w!=NULL&&w->frame_active;}
bool cms_world2d_frame_begin(CmsWorld2DOwner *w)
{
    if(w==NULL||w->frame_active)return false;
    memcpy(w->rollback,w->accepted,w->storage.state_bytes);
    w->frame=(CmsWorld2DFrameSnapshot){.tick=w->accepted_tick,.contact_count=w->contact_count,.time=w->accepted_time,.damping_loss_j=w->damping_loss_j,.integration_defect_j=w->integration_defect_j,.external_work_j=w->external_work_j,.contact_loss_j=w->contact_loss_j};
    if(w->source.schema>=CMS_WORLD2D_HISTORY_SCHEMA){
        memcpy(w->history_rollback,w->history,CMS_WORLD2D_HISTORY_CAPACITY*sizeof(*w->history));w->history_frame=w->history_state;
    }
    memcpy(w->frame.ledger,w->ledger,sizeof(w->ledger));
    memcpy(w->frame.body_impulse,w->body_impulse,sizeof(w->body_impulse));w->frame_active=true;return true;
}
bool cms_world2d_frame_commit(CmsWorld2DOwner *w)
{
  if (w == NULL || !w->frame_active)
    return false;
  w->frame_active = false;
  return true;
}
bool cms_world2d_frame_rollback(CmsWorld2DOwner *w)
{
    if(w==NULL||!w->frame_active)return false;
    memcpy(w->accepted,w->rollback,w->storage.state_bytes);
    w->accepted_tick=w->frame.tick;w->contact_count=w->frame.contact_count;w->accepted_time=w->frame.time;
    w->damping_loss_j=w->frame.damping_loss_j;w->integration_defect_j=w->frame.integration_defect_j;
    w->external_work_j=w->frame.external_work_j;w->contact_loss_j=w->frame.contact_loss_j;
    if(w->source.schema>=CMS_WORLD2D_HISTORY_SCHEMA){
        memcpy(w->history,w->history_rollback,CMS_WORLD2D_HISTORY_CAPACITY*sizeof(*w->history));w->history_state=w->history_frame;
    }
    memcpy(w->ledger,w->frame.ledger,sizeof(w->ledger));
    memcpy(w->body_impulse,w->frame.body_impulse,sizeof(w->body_impulse));w->frame_active=false;return true;
}
