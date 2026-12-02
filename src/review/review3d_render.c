#include "connected_mechanics_sim/review/review3d.h"
#include "connected_mechanics_sim/render/render_pipeline.h"
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
static CoreResult label(ConnectedMechanicsRenderPipelineState *,KitRenderFrame *,float,float,float,const char *,...) __attribute__((format(printf,6,7)));
static CoreResult label(ConnectedMechanicsRenderPipelineState *p,KitRenderFrame *f,float x,float y,float width,const char *format,...){
 char text[192],fitted[192];va_list args;va_start(args,format);vsnprintf(text,sizeof(text),format,args);va_end(args);
 KitUiContext metrics=p->derive_ui;if(p->vulkan_attached)metrics.render_ctx=&p->vulkan_context;
 CoreFontTextSizeTier tier=CORE_FONT_TEXT_SIZE_CAPTION;KitUiTextFitResult fit;
 CoreResult r=kit_ui_fit_text_to_rect(&metrics,text,CORE_FONT_ROLE_UI_REGULAR,&tier,1,fmaxf(width-8,1),22,fitted,sizeof(fitted),&fit);if(r.code!=CORE_OK)return r;
 char *stored=connected_mechanics_sim_render_store_frame_text(p,fitted);if(!stored)return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"3D review text"};
 return kit_ui_draw_label_custom(&p->derive_ui,f,(KitRenderRect){x,y,width,22},stored,CORE_THEME_COLOR_TEXT_PRIMARY,CORE_FONT_ROLE_UI_REGULAR,fit.text_tier);
}
CoreResult cms_review3d_render(ConnectedMechanicsRenderPipelineState *p,KitRenderFrame *f){
 const CmsReviewFrame *s=&p->snapshot.review;float w=(float)p->snapshot.width_px,h=(float)p->snapshot.height_px;CoreResult r=core_result_ok();
#define TEXT(x,y,width,...) do{r=label(p,f,x,y,width,__VA_ARGS__);if(r.code!=CORE_OK)return r;}while(0)
 const char *names[]={"Open",s->comparing?"Single":"Compare",s->paused?"Play":"Pause","Step","Reset","Close"};
 for(size_t i=0;i<6;i++){
  KitRenderRect rect=cms_review_button(i,w,h);char *name=connected_mechanics_sim_render_store_frame_text(p,names[i]);if(!name)return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"3D button text"};
  KitUiButtonSpec spec;kit_ui_button_spec_init(&spec,name);spec.state=(KitUiButtonState){s->hovered.domain==42&&s->hovered.value==i+1,false,s->pressed.domain==42&&s->pressed.value==i+1,false,s->focused.domain==42&&s->focused.value==i+1};
  KitUiButtonAppearance appearance;KitUiButtonLayout layout;(void)kit_ui_button_appearance_preset(KIT_UI_BUTTON_APPEARANCE_COMPACT_ROUNDED,&appearance);kit_ui_button_layout_from_appearance(&appearance,&layout);layout.text_offset_y=rect.height*.5f;
  r=kit_ui_draw_button_spec_appearance(&p->derive_ui,f,rect,&spec,&layout,&appearance);if(r.code!=CORE_OK)return r;
 }
 TEXT(18,52,w-36,"SEALED 3D REVIEW | %.6f s | tick %llu/120 | recorded sample %zu/%zu",(double)s->tick/120,(unsigned long long)s->tick,s->index+1,s->total);
 TEXT(18,76,w-36,"%s",s->message);
 bool full=w>=1100&&h>=800;float left=full?190:18,details=full?344:0;
 if(full){TEXT(14,112,170,"SEALED HISTORIES (1-8)");for(size_t i=0;i<s->library_count;i++){
  KitRenderRectCommand row={{12,144+(float)i*32,170,30},5,i==s->selected?(KitRenderColor){43,84,131,255}:(KitRenderColor){27,31,39,255},kit_render_identity_transform()};r=kit_render_push_rect(f,&row);if(r.code!=CORE_OK)return r;
  TEXT(18,148+(float)i*32,160,"%zu  %s",i+1,s->library_labels[i]);
 }TEXT(14,426,170,"Orange squares: anchors");TEXT(14,450,170,"Orange edges: tri 10");TEXT(14,474,170,"Purple: normal / witness");TEXT(14,498,170,"Green: velocity x 0.5 s");TEXT(14,522,170,"Impulse arrows x3 m/Ns");TEXT(14,558,170,"Right drag: orbit");TEXT(14,582,170,"Middle drag: pan");TEXT(14,606,170,"Wheel: zoom | F: fit");}
 float plot_bottom=h-170,plot_top=166;float total_width=w-left-details-18;
 KitRenderColor colors[2]={{42,105,180,255},{187,88,33,255}};
 for(size_t i=0;i<s->count;i++){
  float pw=total_width/(float)s->count;KitRenderRect area={left+(float)i*pw,plot_top,pw-8,plot_bottom-plot_top};if(area.height<32)area.height=32;
  const CmsReviewRun *run=&s->info[i];TEXT(area.x,100,area.width,"%s | contact %s | %s",run->label,run->contact?"ON":"OFF",cms_review_status(run));
  TEXT(area.x,122,area.width,"Accepted end %.6f / horizon %.6f s",(double)run->accepted_tick/120,(double)run->end_tick/120);
  if(!s->sample_available[i]){TEXT(area.x,146,area.width,"No recorded sample at %.6f s",(double)s->tick/120);continue;}
  TEXT(area.x,144,area.width,"Radius %.3f m | vY %.6g m/s",s->sample3d[i].radius,s->sample3d[i].sphere_velocity[1]);
  CoreViewport3DState camera=s->camera3d;camera.scale_px_per_world_unit*=fmin((double)area.width/1.6,(double)area.height/1.4);camera.min_scale_px_per_world_unit=.01;camera.max_scale_px_per_world_unit=1e6;
  r=cms_review3d_geometry(f,&s->sample3d[i],area,&camera,colors[i]);if(r.code!=CORE_OK)return r;
  TEXT(area.x,plot_bottom+4,area.width,"%s",run->failed?"INJECTED failure: accepted prefix verified":run->complete?"Complete accepted history":"Partial accepted history");
  TEXT(area.x,plot_bottom+26,area.width,"%s",run->reason);
 }
 const CmsReviewRun *run=&s->info[0];const CmsReview3dSample *a=&s->sample3d[0];
 if(full){float x=w-details,y=104;TEXT(x,y,details-10,"SOURCE XYZ READBACK | m, m/s, Ns");y+=26;
  TEXT(x,y,details-10,"%s | contact %s",run->label,run->contact?"ON":"OFF");y+=22;
  TEXT(x,y,details-10,"Recorded %.6f to %.6f s",(double)run->begin_tick/120,(double)run->accepted_tick/120);y+=22;
  TEXT(x,y,details-10,"Sphere p [%.6g, %.6g, %.6g] m",a->sphere[0],a->sphere[1],a->sphere[2]);y+=22;
  TEXT(x,y,details-10,"Sphere v [%.6g, %.6g, %.6g] m/s",a->sphere_velocity[0],a->sphere_velocity[1],a->sphere_velocity[2]);y+=22;
  static const unsigned ids[3]={6,12,7};for(unsigned i=0;i<3;i++){const double *v=a->velocities[ids[i]];TEXT(x,y,details-10,"Node %u v [%.5g, %.5g, %.5g] m/s",ids[i],v[0],v[1],v[2]);y+=22;}
  if(a->geometry){
   TEXT(x,y,details-10,"Tri 10 | %s | gap %.8g m",a->feature==3?"face":a->feature==2?"edge":"vertex",a->gap);y+=22;
   TEXT(x,y,details-10,"Witness [%.5g, %.5g, %.5g] m",a->closest[0],a->closest[1],a->closest[2]);y+=22;
   TEXT(x,y,details-10,"Normal [%.5g, %.5g, %.5g] (unit)",a->normal[0],a->normal[1],a->normal[2]);y+=22;
   TEXT(x,y,details-10,"Weights [%.6g, %.6g, %.6g]",a->weights[0],a->weights[1],a->weights[2]);y+=22;
  }else {TEXT(x,y,details-10,"Geometry %s",a->recorded?"unavailable: contact OFF":"unrecorded at initial sample");y+=22;}
  if(a->recorded){TEXT(x,y,details-10,"Window normal impulse %.8g Ns",a->impulse);y+=22;for(unsigned i=0;i<3;i++){TEXT(x,y,details-10,"Node %u J [%.4g, %.4g, %.4g] Ns",ids[i],a->impulses[i][0],a->impulses[i][1],a->impulses[i][2]);y+=22;}TEXT(x,y,details-10,"Window cloth work %.8g J",a->window_work);y+=22;}
  TEXT(x,y,details-10,"Sample energy %.8g J",a->energy);y+=22;TEXT(x,y,details-10,"Sample cumulative work %.8g J",a->external_work);y+=22;TEXT(x,y,details-10,"Sample ledger residual %.4g J",a->ledger);y+=24;
  if(run->failed){TEXT(x,y,details-10,"INJECTED NOTICE; no natural-failure claim");y+=22;}
  TEXT(x,y,details-10,"No interpolation or missing-prefix joins");
 }else {TEXT(18,h-118,w-36,"%s | gap %s | widen for XYZ/weights/impulses",run->label,a->geometry?"recorded":"unavailable");}
 TEXT(18,h-108,w-36,"Source: XYZ meters, Y-up | display (x,-z,y), Z-up | geometry has no exaggeration");
 TEXT(18,h-84,w-36,"1-8 / [ ]: history | C: compare | arrows / Home / End: sample | Space: play 0.1x | Esc: close");
 KitRenderRect timeline=cms_review_timeline(w,h);float fraction=s->total>1?(float)s->index/(float)(s->total-1):0;
 KitRenderLineCommand line={{timeline.x,timeline.y+12},{timeline.x+timeline.width,timeline.y+12},3,{180,187,196,255},kit_render_identity_transform()};r=kit_render_push_line(f,&line);if(r.code!=CORE_OK)return r;
 line.p0=(KitRenderVec2){timeline.x+fraction*timeline.width,timeline.y+2};line.p1=(KitRenderVec2){line.p0.x,timeline.y+22};line.color=colors[0];return kit_render_push_line(f,&line);
#undef TEXT
}
