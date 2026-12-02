#include "connected_mechanics_sim/review/review.h"
#include "connected_mechanics_sim/review/review3d.h"
#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/control/control.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
void cms_review_close(ConnectedMechanicsAppContext *c) {
    if(!c)return;
    cms_ui_controls_cancel(c);
    KitUiInteractionEvent event={.type=KIT_UI_INTERACTION_CANCEL};KitUiInteractionResult result;
    (void)kit_ui_surface_route(&c->review.surface,&event,&result);c->review.scrubbing=false;c->review.space_held=false;
    if(c->review.library_count){for(size_t i=0;i<c->review.library_count;i++){cms_review_run_free(c->review.library[i]);c->review.library[i]=NULL;}}
    else for(size_t i=0;i<c->review.count;i++)cms_review_run_free(c->review.runs[i]);
    memset(c->review.runs,0,sizeof(c->review.runs));c->review.library_count=0;c->review.comparing=false;
    c->review.outcome_count=0;c->review.count=0;c->review.index=0;c->review.active=false;c->review.playing=false;c->review.elapsed=0;
    if(c->sim_initialized)connected_mechanics_sim_control_pause(c);
    snprintf(c->command_system.message,sizeof(c->command_system.message),"Returned to paused experiment; source unchanged");
}
void cms_review_seek(ConnectedMechanicsAppContext *c,size_t index) {
    if(!c||!c->review.active)return;
    c->review.playing=false;connected_mechanics_sim_control_pause(c);
    size_t count=c->review.runs[0]->count;c->review.index=index<count?index:count-1;
    c->review.elapsed=(double)c->review.runs[0]->samples[c->review.index].tick/(double)c->review.runs[0]->rate;
}
void cms_review_step(ConnectedMechanicsAppContext *c,int direction) {
    if(!c||!c->review.active)return;
    size_t index=c->review.index;
    if(direction<0){if(index)index--;}else if(index+1<c->review.runs[0]->count)index++;
    cms_review_seek(c,index);
}
void cms_review_advance(ConnectedMechanicsAppContext *c,double dt) {
    if(!c||!c->review.active||!c->review.playing||!isfinite(dt)||dt<0)return;
    CmsReviewState *s=&c->review;CmsReviewRun *r=s->runs[0];
    s->elapsed+=fmin(dt,.25)*(s->library_count?.1:1);
    while(s->index+1<r->count&&(double)r->samples[s->index+1].tick/(double)r->rate<=s->elapsed)s->index++;
    if(s->index+1==r->count)s->playing=false;
}
void cms_review_copy(ConnectedMechanicsAppContext *c,CmsReviewFrame *out) {
    memset(out,0,sizeof(*out));if(!c->review.active)return;
    CmsReviewState *s=&c->review;out->active=true;out->paused=!s->playing;
    out->count=s->count;out->index=s->index;out->total=s->runs[0]->count;out->rate=s->runs[0]->rate;
    out->outcome_count=s->outcome_count;memcpy(out->outcomes,s->outcomes,sizeof(out->outcomes));
    out->tick=s->runs[0]->samples[s->index].tick;
    snprintf(out->message,sizeof(out->message),"%s",s->message);
    for(size_t i=0;i<s->count;i++){out->info[i]=*s->runs[i];out->info[i].samples=NULL;out->info[i].samples3d=NULL;
        if(!s->library_count)out->sample[i]=s->runs[i]->samples[s->index];}
    if(s->library_count)cms_review3d_copy(c,out);
    for(uint32_t i=0;i<s->surface.count;i++) {
        KitUiButtonState b=kit_ui_interaction_button_state(&s->surface.interaction,&s->surface.controls[i],0);
        if(b.hovered)out->hovered=s->surface.keys[i];if(b.pressed)out->pressed=s->surface.keys[i];
        if(b.focused)out->focused=s->surface.keys[i];
    }
}
