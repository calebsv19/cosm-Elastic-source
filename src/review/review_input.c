#include "connected_mechanics_sim/review/review.h"
#include "connected_mechanics_sim/review/review3d.h"
#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "kit_ui_interaction_sdl.h"
KitRenderRect cms_review_button(size_t i,float w,float h) {
    (void)w;(void)h;static const float widths[]={64,88,64,60,68,72};float x=12;
    for(size_t k=0;k<i&&k<6;k++)x+=widths[k]+6;
    return (KitRenderRect){x,12,i<6?widths[i]:0,28};
}
KitRenderRect cms_review_timeline(float w,float h){return (KitRenderRect){20,h-54,w-40,24};}
static bool inside(KitRenderRect r,float x,float y){return x>=r.x&&x<r.x+r.width&&y>=r.y&&y<r.y+r.height;}
static void seek(ConnectedMechanicsAppContext *c,float x) {
    KitRenderRect r=cms_review_timeline((float)c->viewport_width,(float)c->viewport_height);
    double f=(double)(x-r.x)/(double)r.width;if(f<0)f=0;if(f>1)f=1;
    cms_review_seek(c,(size_t)(f*(double)(c->review.runs[0]->count-1)+.5));
}
static void surface(ConnectedMechanicsAppContext *c) {
    CmsReviewState *s=&c->review;float w=(float)c->viewport_width,h=(float)c->viewport_height;
    if(s->width!=w||s->height!=h){s->epoch++;s->width=w;s->height=h;s->scrubbing=false;}
    kit_ui_surface_begin(&s->surface,s->epoch?s->epoch:1);
    for(size_t i=0;i<6;i++)(void)kit_ui_surface_register(&s->surface,(KitUiSurfaceKey){42,i+1},cms_review_button(i,w,h),NULL,i!=1||s->count<4,NULL);
    (void)kit_ui_surface_end(&s->surface);
}
static void action(ConnectedMechanicsAppContext *c,size_t id) {
    switch(id){
    case 1:cms_review_dialog(c,false);break;
    case 2:cms_review_dialog(c,true);break;
    case 3:if(!c->review.playing){if(c->review.index+1==c->review.runs[0]->count)cms_review_seek(c,0);c->review.playing=true;}else c->review.playing=false;break;
    case 4:cms_review_step(c,1);break;
    case 5:cms_review_seek(c,0);break;
    case 6:cms_review_close(c);break;
    default:break;
    }
}
int cms_review_event(ConnectedMechanicsAppContext *c,const SDL_Event *event) {
    if(event->type==SDL_KEYDOWN&&!event->key.repeat&&event->key.keysym.sym==SDLK_o&&
       (event->key.keysym.mod&(KMOD_GUI|KMOD_CTRL))&&(event->key.keysym.mod&KMOD_SHIFT)) {
        cms_review_dialog(c,false);return 1;
    }
    if(!c->review.active)return 0;
    if(c->review.library_count&&cms_review3d_event(c,event))return 1;
    surface(c);
    if(event->type==SDL_WINDOWEVENT){
        KitUiInteractionEvent e={.type=KIT_UI_INTERACTION_CANCEL};KitUiInteractionResult r;
        (void)kit_ui_surface_route(&c->review.surface,&e,&r);c->review.scrubbing=false;c->review.space_held=false;
        c->review.playing=false;return 0;
    }
    if(event->type==SDL_QUIT)return 0;
    if((event->type==SDL_KEYDOWN||event->type==SDL_KEYUP)&&event->key.keysym.sym==SDLK_SPACE) {
        if(event->type==SDL_KEYDOWN&&!event->key.repeat)c->review.space_held=true;
        if(event->type==SDL_KEYUP){bool held=c->review.space_held;c->review.space_held=false;if(held)action(c,3);}
        return 1;
    }
    if(event->type==SDL_KEYDOWN&&!event->key.repeat) {
        switch(event->key.keysym.sym){
        case SDLK_LEFT:cms_review_step(c,-1);return 1;
        case SDLK_RIGHT:cms_review_step(c,1);return 1;
        case SDLK_HOME:cms_review_seek(c,0);return 1;
        case SDLK_END:cms_review_seek(c,c->review.runs[0]->count-1);return 1;
        case SDLK_ESCAPE:cms_review_close(c);return 1;
        default:break;
        }
    }
    if(event->type==SDL_MOUSEBUTTONDOWN&&event->button.button==SDL_BUTTON_LEFT&&
       inside(cms_review_timeline((float)c->viewport_width,(float)c->viewport_height),(float)event->button.x,(float)event->button.y)) {
        c->review.scrubbing=true;seek(c,(float)event->button.x);return 1;
    }
    if(event->type==SDL_MOUSEMOTION&&c->review.scrubbing){seek(c,(float)event->motion.x);return 1;}
    if(event->type==SDL_MOUSEBUTTONUP&&c->review.scrubbing){c->review.scrubbing=false;return 1;}
    KitUiInteractionEvent e;KitUiInteractionResult r;
    if(kit_ui_interaction_event_from_sdl(event,&e)&&kit_ui_surface_route(&c->review.surface,&e,&r).code==CORE_OK&&r.activated_id) {
        for(uint32_t i=0;i<c->review.surface.count;i++)if(c->review.surface.controls[i].id==r.activated_id) {
            size_t id=(size_t)c->review.surface.keys[i].value;
            (void)kit_ui_surface_take_activation(&c->review.surface,r.activated_id);action(c,id);break;
        }
    }
    /* All review input is consumed: never edits or advances the parked world. */
    return 1;
}
