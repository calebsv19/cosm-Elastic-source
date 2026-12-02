#include "connected_mechanics_sim/render/render_pipeline.h"
#include <stdio.h>
static CoreResult button(ConnectedMechanicsRenderPipelineState *p,KitRenderFrame *f,KitRenderRect r,const char *value,bool enabled) {
    char *text=connected_mechanics_sim_render_store_frame_text(p,value);
    if(!text)return (CoreResult){CORE_ERR_OUT_OF_MEMORY,"experiment text"};
    return kit_ui_draw_button(&p->derive_ui,f,r,text,enabled?KIT_UI_STATE_NORMAL:KIT_UI_STATE_DISABLED);
}
CoreResult cms_render_experiment(ConnectedMechanicsRenderPipelineState *p,KitRenderFrame *f,const CorePaneLeafRect *pane) {
    const ConnectedMechanicsFrameSnapshot *s=&p->snapshot;
    KitRenderRect r={pane->rect.x+12,pane->rect.y+64,pane->rect.width-24,26};
    bool editable=s->paused && s->experiment_available && !s->dynamic_edit_mode && !s->rigid_edit_mode;
    KitRenderRect identity={pane->rect.x+12,pane->rect.y+38,pane->rect.width-24,20};
    CoreResult heading=connected_mechanics_sim_render_inspector_row(p,f,&identity,pane->rect.y+64,s->experiment_identity);if(heading.code!=CORE_OK)return heading;
    KitRenderRect capacity={pane->rect.x+12,pane->rect.y+250,pane->rect.width-24,16};
    heading=connected_mechanics_sim_render_inspector_row(p,f,&capacity,pane->rect.y+270,s->experiment_capacity);if(heading.code!=CORE_OK)return heading;
    const char *labels[]={"Spring reference","Hanging cloth","Tension rope","Reset + run 1 second","Edit physical parameters"};
    for(size_t i=0;i<5;i++){
        r.y=pane->rect.y+64+(i<3?30*(float)i:i==3?124:156);
        if(i==3){r.width=(pane->rect.width-28)*.5f;CoreResult v=button(p,f,r,s->cloth3d_active&&cms_c3_horizon(&s->cloth3d_world.source)==600?"Reset + run 5s":"Reset + run 1s",editable);if(v.code!=CORE_OK)return v;
            r.x=pane->rect.x+pane->rect.width*.5f+2;v=button(p,f,r,"Compare trials",true);if(v.code!=CORE_OK)return v;r.x=pane->rect.x+12;r.width=pane->rect.width-24;
        } else if(i==4){r.width=(pane->rect.width-28)*.5f;CoreResult v=button(p,f,r,"Edit parameters",editable);if(v.code!=CORE_OK)return v;
            r.x=pane->rect.x+pane->rect.width*.5f+2;v=button(p,f,r,"Export cloth frame",editable && (s->scalable_cloth_active || s->cloth3d_active));if(v.code!=CORE_OK)return v;r.x=pane->rect.x+12;r.width=pane->rect.width-24;
        } else {CoreResult v=button(p,f,r,labels[i],editable);if(v.code!=CORE_OK)return v;}
    }
    r.y=pane->rect.y+154;r.width=(pane->rect.width-28)*.5f;
    CoreResult extra=button(p,f,r,"3D cloth ripple",editable);if(extra.code!=CORE_OK)return extra;
    r.x=pane->rect.x+pane->rect.width*.5f+2;extra=button(p,f,r,"3D plane drop",editable);if(extra.code!=CORE_OK)return extra;
    r.x=pane->rect.x+12;r.width=pane->rect.width-24;
    if(s->experiment_comparison_visible){
        r.y=pane->rect.y+270;r.height=20;
        for(size_t i=0;i<s->experiment_comparison_count;i++){CoreResult v=connected_mechanics_sim_render_inspector_row(p,f,&r,pane->rect.y+pane->rect.height-8,s->experiment_comparison[i]);if(v.code!=CORE_OK)return v;}return core_result_ok();
    }
    r.y=pane->rect.y+224;r.height=20;
    for(size_t i=0;i<s->experiment_field_count;i++) {
        char text[160];const CmsPhysicalField *field=&s->experiment_fields[i];
        const char *name=field->name;
        if(s->scalable_cloth_active){static const char *const names[]={"Gravity Y","Point mass","Total mass*","Area density*","Stretch","Shear","Distance bend","Retention /480Hz","Correction","Rest kind","Curtain span","Iterations"};name=names[i];}
        if(s->cloth3d_active){static const char *const names[]={"Gravity Y","Area density","Warp","Weft","Shear","Bend","Drag","Load Z","Wave","Grid (5 or 9)","Substeps","Iterations","Span","Anchors 0/1/2","Rest layout 0/1","Top Y"};name=names[i];}
        if(s->cloth3d_active)snprintf(text,sizeof(text),"%.5g %s",field->value,field->unit);
        if(s->cloth3d_active && i==9)snprintf(text,sizeof(text),"%u",(unsigned)field->value);
        if(s->cloth3d_active && i==13)snprintf(text,sizeof(text),"%u %s",(unsigned)field->value,field->value==0?"free":field->value==1?"corners":"top row");
        if(s->cloth3d_active && i==14)snprintf(text,sizeof(text),"%u %s",(unsigned)field->value,field->value==0?"vertical XY":"horizontal XZ");
        if(!s->cloth3d_active)snprintf(text,sizeof(text),"%s: %.6g %s",name,field->value,field->unit);
        if(s->experiment_focused==(int)i)snprintf(text,sizeof(text),"%s",s->experiment_input);
        r.y=pane->rect.y+270+(s->cloth3d_active?36:32)*(float)(s->cloth3d_active?i/2:i);
        if(s->cloth3d_active){r.width=(pane->rect.width-28)*.5f;r.x=pane->rect.x+12+(i%2?pane->rect.width*.5f-10:0);r.height=18;
            KitRenderRect label=r;CoreResult label_result=connected_mechanics_sim_render_inspector_row(p,f,&label,r.y+18,name);if(label_result.code!=CORE_OK)return label_result;r.y+=18;}if(r.y+26>pane->rect.y+pane->rect.height-8)break;
        CoreResult v=button(p,f,r,text,s->experiment_draft);if(v.code!=CORE_OK)return v;
    }
    r.x=pane->rect.x+12;r.width=pane->rect.width-24;
    r.y=pane->rect.y+270+(s->cloth3d_active?36:32)*(float)(s->cloth3d_active?(s->experiment_field_count+1)/2:s->experiment_field_count)+8;
    float bottom=pane->rect.y+pane->rect.height-8;
    CoreResult v=connected_mechanics_sim_render_inspector_row(p,f,&r,bottom,s->experiment_message);if(v.code!=CORE_OK)return v;
    v=connected_mechanics_sim_render_inspector_row(p,f,&r,bottom,s->cloth3d_active&&cms_c3_export_horizon(&s->cloth3d_world.source)==600?"Qualified export 0..600 ticks; 13 samples at 50 ticks; offline index.":"Export 0..120 ticks. Edited cloth combinations are unqualified.");if(v.code!=CORE_OK)return v;
    v=connected_mechanics_sim_render_inspector_row(p,f,&r,bottom,"J trials; A outputs; R agent receipts. * All held points included; density uses nominal grid area. Discrete model; selected qualification only.");if(v.code!=CORE_OK)return v;
    for(size_t i=0;i<s->experiment_comparison_count;i++){v=connected_mechanics_sim_render_inspector_row(p,f,&r,bottom,s->experiment_comparison[i]);if(v.code!=CORE_OK)return v;}
    return core_result_ok();
}
