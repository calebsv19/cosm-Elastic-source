#include "connected_mechanics_sim/review/review.h"
#include "connected_mechanics_sim/render/render_pipeline.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static CoreResult label(ConnectedMechanicsRenderPipelineState *p,KitRenderFrame *f,float x,float y,float w,const char *text) {
    KitUiContext metrics=p->derive_ui;if(p->vulkan_attached)metrics.render_ctx=&p->vulkan_context;
    CoreFontTextSizeTier tiers[]={CORE_FONT_TEXT_SIZE_CAPTION};KitUiTextFitResult fit;char fitted[160];
    CoreResult result=kit_ui_fit_text_to_rect(&metrics,text,CORE_FONT_ROLE_UI_REGULAR,tiers,1,
        fmaxf(w-2*metrics.style.padding,1),20,fitted,sizeof(fitted),&fit);
    if(result.code!=CORE_OK)return result;
    char *stored=connected_mechanics_sim_render_store_frame_text(p,fitted);
    if(!stored)return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"oblique review text capacity"};
    return kit_ui_draw_label_custom(&p->derive_ui,f,(KitRenderRect){x,y,w,20},stored,CORE_THEME_COLOR_TEXT_PRIMARY,CORE_FONT_ROLE_UI_REGULAR,fit.text_tier);
}
CoreResult cms_review_oblique_details(ConnectedMechanicsRenderPipelineState *p,KitRenderFrame *f,
    const CmsReviewRun *r,const CmsReviewSample *a,float x,float *y,float w,bool compact) {
    char rows[13][160];size_t n=0;bool geometry=r->contact&&a->tick>0;
    if(r->centre)snprintf(rows[n++],160,"Centre mesh | area-lumped 4 kg (8 kg/m2)");
    if(compact) {
        snprintf(rows[n++],160,"Selected: %.28s | %s",r->id,cms_review_status(r));
        snprintf(rows[n++],160,"Disc v (%.4g, %.4g) | edge v (%.4g, %.4g) m/s",a->disc_velocity[0],a->disc_velocity[1],a->edge_velocity[0],a->edge_velocity[1]);
        if(geometry)snprintf(rows[n++],160,"Closest (%.4g, %.4g) m | n (%.3g, %.3g)",a->witness[0],a->witness[1],a->normal[0],a->normal[1]);
        else snprintf(rows[n++],160,"Contact geometry: unavailable (initial/contact off)");
        snprintf(rows[n++],160,"A/B %.3g/%.3g | gap %.3g m | cum contacts %llu",a->weights[0],a->weights[1],a->gap,(unsigned long long)a->contacts);
        snprintf(rows[n++],160,"Window J A (%.3g, %.3g) B (%.3g, %.3g) Ns",a->endpoint_impulses[0],a->endpoint_impulses[1],a->endpoint_impulses[2],a->endpoint_impulses[3]);
        snprintf(rows[n++],160,"Sample CMS E %.4g J | window work %.4g J",a->energy,a->work);
        snprintf(rows[n++],160,"%s | %.70s",r->reason,strcmp(r->notice,"none")?r->notice:"recorded samples only");
    } else {
        snprintf(rows[n++],160,"%s | contact %s",cms_review_status(r),r->contact?"on":"off");
        snprintf(rows[n++],160,"Initial vx %.3g m/s | E %.0f Pa",r->horizontal_speed,r->young);
        snprintf(rows[n++],160,"Disc velocity (%.5g, %.5g) m/s",a->disc_velocity[0],a->disc_velocity[1]);
        snprintf(rows[n++],160,"Edge witness v (%.5g, %.5g) m/s",a->edge_velocity[0],a->edge_velocity[1]);
        if(geometry) {
            snprintf(rows[n++],160,"Closest point (%.5g, %.5g) m",a->witness[0],a->witness[1]);
            snprintf(rows[n++],160,"Normal disc-to-edge (%.4g, %.4g)",a->normal[0],a->normal[1]);
            snprintf(rows[n++],160,"Gap %.5g m (negative = penetration)",a->gap);
        } else {
            snprintf(rows[n++],160,"Contact geometry: unavailable");
            snprintf(rows[n++],160,"Initial sample / contact disabled");
        }
        snprintf(rows[n++],160,"Weights A/B %.4g / %.4g | cum count %llu",a->weights[0],a->weights[1],(unsigned long long)a->contacts);
        snprintf(rows[n++],160,"Window J A (%.5g, %.5g) Ns",a->endpoint_impulses[0],a->endpoint_impulses[1]);
        snprintf(rows[n++],160,"Window J B (%.5g, %.5g) Ns",a->endpoint_impulses[2],a->endpoint_impulses[3]);
        snprintf(rows[n++],160,"Sample CMS E %.5g J | work %.5g J/window",a->energy,a->work);
        snprintf(rows[n++],160,"%s | %.70s",r->reason,strcmp(r->notice,"none")?r->notice:"no fault");
    }
    for(size_t i=0;i<n;i++) {CoreResult result=label(p,f,x,*y,w,rows[i]);if(result.code!=CORE_OK)return result;*y+=20;}
    return core_result_ok();
}
CoreResult cms_review_oblique_witness(KitRenderFrame *f,const CmsReviewSample *a,float cx,float base,float scale) {
    if(hypot(a->normal[0],a->normal[1])<.5)return core_result_ok();
    float x=cx+(float)a->witness[0]*scale,y=base-(float)a->witness[1]*scale;
    KitRenderColor color={220,190,55,255};
    KitRenderLineCommand line={{x-3,y},{x+3,y},2,color,kit_render_identity_transform()};
    CoreResult result=kit_render_push_line(f,&line);if(result.code!=CORE_OK)return result;
    line.p0=(KitRenderVec2){x,y-3};line.p1=(KitRenderVec2){x,y+3};result=kit_render_push_line(f,&line);if(result.code!=CORE_OK)return result;
    line.p0=(KitRenderVec2){x,y};line.p1=(KitRenderVec2){x+(float)a->normal[0]*scale*.12f,y-(float)a->normal[1]*scale*.12f};
    return kit_render_push_line(f,&line);
}
