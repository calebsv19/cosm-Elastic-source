#include "connected_mechanics_sim/review/review.h"
#include "connected_mechanics_sim/review/review3d.h"
#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/ui/workspace_visual.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static CoreResult label(ConnectedMechanicsRenderPipelineState *p,KitRenderFrame *f,KitRenderRect r,const char *text) {
    KitUiContext metrics=p->derive_ui;
    if(p->vulkan_attached)metrics.render_ctx=&p->vulkan_context;
    CoreFontTextSizeTier tiers[]={CORE_FONT_TEXT_SIZE_CAPTION};KitUiTextFitResult fit;char fitted[96];
    CoreResult result=kit_ui_fit_text_to_rect(&metrics,text,CORE_FONT_ROLE_UI_REGULAR,tiers,1,
        fmaxf(r.width-2*metrics.style.padding,1),r.height,fitted,sizeof(fitted),&fit);
    if(result.code!=CORE_OK)return result;
    char *stored=connected_mechanics_sim_render_store_frame_text(p,fitted);
    if(!stored)return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"review text capacity"};
    return kit_ui_draw_label_custom(&p->derive_ui,f,r,stored,CORE_THEME_COLOR_TEXT_PRIMARY,CORE_FONT_ROLE_UI_REGULAR,fit.text_tier);
}
static CoreResult line(KitRenderFrame *f,float ax,float ay,float bx,float by,KitRenderColor color,float width) {
    KitRenderLineCommand l={{ax,ay},{bx,by},width,color,kit_render_identity_transform()};return kit_render_push_line(f,&l);
}
static const KitRenderColor colors[]={{46,120,220,255},{213,119,44,255},{34,156,112,255},{156,93,198,255}};
CoreResult cms_review_render(ConnectedMechanicsRenderPipelineState *p,KitRenderFrame *f) {
    const CmsReviewFrame *s=&p->snapshot.review;if(s->library_count)return cms_review3d_render(p,f);float w=(float)p->snapshot.width_px,h=(float)p->snapshot.height_px;
    CoreResult result=core_result_ok();
    const char *labels[]={"Open","Compare",s->paused?"Play":"Pause","Step","Reset","Close"};
    for(size_t i=0;i<6;i++) {
        KitRenderRect rect=cms_review_button(i,w,h);KitUiButtonSpec spec;char *button_text=connected_mechanics_sim_render_store_frame_text(p,labels[i]);
        if(!button_text)return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"review text capacity"};
        kit_ui_button_spec_init(&spec,button_text);
        KitUiSurfaceKey key={42,i+1};spec.state=(KitUiButtonState){s->hovered.domain==42&&s->hovered.value==key.value,false,
            s->pressed.domain==42&&s->pressed.value==key.value,i==1&&s->count>=4,s->focused.domain==42&&s->focused.value==key.value};
        KitUiButtonAppearance appearance;KitUiButtonLayout layout;
        (void)kit_ui_button_appearance_preset(KIT_UI_BUTTON_APPEARANCE_COMPACT_ROUNDED,&appearance);
        kit_ui_button_layout_from_appearance(&appearance,&layout);layout.text_offset_y=rect.height*.5f;
        result=kit_ui_draw_button_spec_appearance(&p->derive_ui,f,rect,&spec,&layout,&appearance);if(result.code!=CORE_OK)return result;
    }
    char text[96];snprintf(text,sizeof(text),"Verified result review - %.5g s - tick %llu",(double)s->tick/(double)s->rate,(unsigned long long)s->tick);
    result=label(p,f,(KitRenderRect){18,58,w-36,24},text);if(result.code!=CORE_OK)return result;
    bool oblique=s->count>0&&s->info[0].oblique;
    float details=w>=900&&h>=600?(oblique?360:260):0;
    float offset=(float)s->outcome_count*22;
    for(size_t i=0;i<s->outcome_count;i++) {
        result=label(p,f,(KitRenderRect){18,84+(float)i*22,w-36,22},s->outcomes[i]);
        if(result.code!=CORE_OK)return result;
    }
    float plot_y=(details>0?96:96+(float)s->count*22)+offset;
    if(oblique&&details==0)plot_y+=s->info[0].centre?164:144;
    KitRenderRect area={20,plot_y,w-40-details,h-plot_y-100};if(area.height<20)area.height=20;
    /* Common fixed metric projection for the bounded admitted topology, no
     * interpolation and no simulation call. Cloth base spans exactly 1m. */
    float scale=fminf(area.width/2.0f,area.height/1.75f);
    float cx=area.x+area.width*.5f,base=area.y+area.height;
    result=kit_render_push_set_clip(f,area);if(result.code!=CORE_OK)return result;
    result=line(f,area.x,base-.5f*scale,area.x+area.width,base-.5f*scale,(KitRenderColor){180,187,196,255},1);
    for(size_t i=0;i<s->count&&result.code==CORE_OK;i++) {
        const CmsReviewSample *a=&s->sample[i];KitRenderColor color=colors[i];
        if(s->info[i].centre)result=cms_review_centre_render(f,a,cx,base,scale,color,s->info[i].contact);
        else if(s->info[i].edge)result=cms_review_edge_render(f,a,cx,base,scale,color,s->info[i].contact);
        else for(size_t j=0;j<3&&result.code==CORE_OK;j++) {
            size_t k=(j+1)%3;result=line(f,cx+(float)a->cloth[2*j]*scale,base-(float)a->cloth[2*j+1]*scale,
                cx+(float)a->cloth[2*k]*scale,base-(float)a->cloth[2*k+1]*scale,color,2);
        }
        if(s->info[i].oblique&&result.code==CORE_OK)result=cms_review_oblique_witness(f,a,cx,base,scale);
        for(int j=0;j<48&&result.code==CORE_OK;j++) {
            double theta=(double)j*6.283185307179586/48.0,next=(double)(j+1)*6.283185307179586/48.0;
            result=line(f,cx+(float)(a->disc[0]+.15*cos(theta))*scale,base-(float)(a->disc[1]+.15*sin(theta))*scale,
                cx+(float)(a->disc[0]+.15*cos(next))*scale,base-(float)(a->disc[1]+.15*sin(next))*scale,color,2);
        }
    }
    if(result.code==CORE_OK)result=kit_render_push_clear_clip(f);if(result.code!=CORE_OK)return result;
    float x=details>0?w-details:18,y=details>0?98+offset:h-108;
    if(details>0)for(size_t i=0;i<s->count;i++) {
        const CmsReviewRun *r=&s->info[i];const CmsReviewSample *a=&s->sample[i];
        if(r->oblique&&y+(r->centre?286:266)>h-100) {
            result=label(p,f,(KitRenderRect){x,y,details-12,24},"More compared runs: open separately for details");break;
        }
        result=line(f,x,y+10,x+12,y+10,colors[i],4);if(result.code!=CORE_OK)return result;
        snprintf(text,sizeof(text),"%.30s",r->id);result=label(p,f,(KitRenderRect){x+18,y,details-24,24},text);y+=26;
        if(r->oblique) {
            result=cms_review_oblique_details(p,f,r,a,x,&y,details-12,false);if(result.code!=CORE_OK)return result;
            y+=12;continue;
        }
        snprintf(text,sizeof(text),"%s - contact %s",cms_review_status(r),r->contact?"on":"off");
        result=label(p,f,(KitRenderRect){x,y,details-12,24},text);y+=24;
        snprintf(text,sizeof(text),"h %.2gm - v %.2gm/s - E %.0fPa",r->height,r->speed,r->young);
        result=label(p,f,(KitRenderRect){x,y,details-12,24},text);y+=24;
        snprintf(text,sizeof(text),"%s y %.4g - disc vy %.4g",r->edge?"edge":"cloth",r->edge?(a->cloth[5]+a->cloth[7])*.5:a->cloth[5],a->disc[2]);
        result=label(p,f,(KitRenderRect){x,y,details-12,24},text);y+=24;
        snprintf(text,sizeof(text),"%s - %.50s",r->reason,strcmp(r->notice,"none")?r->notice:"no fault");
        result=label(p,f,(KitRenderRect){x,y,details-12,24},text);y+=34;
        if(y>h-150)break;
    }
    if(details==0)for(size_t i=0;i<s->count;i++) {
        const CmsReviewRun *r=&s->info[i];float row=86+offset+(float)i*22;
        result=line(f,18,row+10,30,row+10,colors[i],4);if(result.code!=CORE_OK)return result;
        snprintf(text,sizeof(text),"%.18s E%.0f h%.2g v%.2g %s %s",r->id,r->young,r->height,r->speed,
            r->contact?"on":"off",cms_review_status(r));
        result=label(p,f,(KitRenderRect){38,row,w-56,22},text);
    }
    if(oblique&&details==0) {
        float top=98+offset+(float)s->count*22;
        result=cms_review_oblique_details(p,f,&s->info[0],&s->sample[0],18,&top,w-36,true);
        if(result.code!=CORE_OK)return result;
    }
    snprintf(text,sizeof(text),"Sample %zu/%zu - arrows: step - Home/End - Esc: close",s->index+1,s->total);
    result=label(p,f,(KitRenderRect){18,h-84,w-36,24},text);
    KitRenderRect timeline=cms_review_timeline(w,h);float fraction=s->total>1?(float)s->index/(float)(s->total-1):0;
    result=line(f,timeline.x,timeline.y+12,timeline.x+timeline.width,timeline.y+12,(KitRenderColor){180,187,196,255},3);
    if(result.code==CORE_OK)result=line(f,timeline.x+fraction*timeline.width,timeline.y+2,timeline.x+fraction*timeline.width,timeline.y+22,colors[0],5);
    if(result.code==CORE_OK)result=label(p,f,(KitRenderRect){18,h-28,w-36,24},s->message);
    return result;
}
static CoreResult review_entry(ConnectedMechanicsRenderPipelineState *p,KitRenderFrame *f,KitRenderRect rect,const char *title,uint64_t key) {
    KitUiButtonSpec spec;char *text=connected_mechanics_sim_render_store_frame_text(p,title);
    if(!text)return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"review text capacity"};
    kit_ui_button_spec_init(&spec,text);
    spec.state=cms_ui_control_state(&p->snapshot.ordinary,(KitUiSurfaceKey){42,key},!p->snapshot.dynamic_edit_mode&&!p->snapshot.rigid_edit_mode,false);
    KitUiButtonAppearance a;KitUiButtonLayout l;(void)kit_ui_button_appearance_preset(KIT_UI_BUTTON_APPEARANCE_COMPACT_ROUNDED,&a);
    kit_ui_button_layout_from_appearance(&a,&l);l.text_offset_y=rect.height*.5f;
    return kit_ui_draw_button_spec_appearance(&p->derive_ui,f,rect,&spec,&l,&a);
}

CoreResult cms_review_open_button(ConnectedMechanicsRenderPipelineState *p,KitRenderFrame *f,KitRenderRect rect) {
 CoreResult result=review_entry(p,f,rect,"Review results",1);
 if(result.code!=CORE_OK)return result;
 rect.y+=30;return review_entry(p,f,rect,"Saved 3D results",2);
}
