#include "connected_mechanics_sim/workspace/workspace_mixed_editor.h"
#include "connected_mechanics_sim/render/render_pipeline.h"
#include <stdio.h>
CoreResult connected_mechanics_sim_render_mixed_editor(ConnectedMechanicsRenderPipelineState *p,
    KitRenderFrame *frame,const ConnectedMechanicsFrameSnapshot *s,const CorePaneLeafRect *pane) {
    float bottom=pane->rect.y+pane->rect.height-8;
    KitRenderRect rect={pane->rect.x+12,pane->rect.y+s->pane_style.header_height+40,pane->rect.width-24,20};
    CoreResult result=connected_mechanics_sim_render_inspector_row(p,frame,&rect,bottom,"Mixed contact experiment");
    if(result.code!=CORE_OK)return result;
    double x,y;size_t count=connected_mechanics_sim_mixed_load_totals(&s->dynamic_assembly,&x,&y);
    bool materials=s->dynamic_assembly.contact_materials.version==1;
    for(int row=0;row<CMS_MIXED_PROPERTY_COUNT;++row) {
        char label[128];float top=pane->rect.y+s->pane_style.header_height+CMS_MIXED_EDITOR_TOP_PX+(float)row*CMS_MIXED_EDITOR_ROW_PX;
        if(row==0)snprintf(label,sizeof(label),"Response: %s",materials?"Material boundaries":s->mixed_contact_mode==3?"Coulomb friction":"normal only");
        else if(row==1)snprintf(label,sizeof(label),"%s friction: %.2f%s",materials?"Fallback":"Edge",s->mixed_edge_friction,s->mixed_contact_mode==3?"":" (enable Coulomb)");
        else snprintf(label,sizeof(label),"Total %s load: %.3g N (%zu free)",row==2?"X":"Y",row==2?x:y,count);
        rect.y=top-35;result=connected_mechanics_sim_render_inspector_row(p,frame,&rect,bottom,label);
        if(result.code!=CORE_OK)return result;
        if(top+26>bottom)continue;
        KitRenderRect button={pane->rect.x+12,top,(pane->rect.width-28)*.5f,26};
        bool enabled=row==0?!materials:(row==1?s->mixed_contact_mode==3:count>0);
        KitUiWidgetState state=enabled?KIT_UI_STATE_NORMAL:KIT_UI_STATE_DISABLED;
        result=kit_ui_draw_button(&p->derive_ui,frame,button,row==0?"Normal only":"-",state);
        if(result.code!=CORE_OK)return result;
        button.x=pane->rect.x+pane->rect.width*.5f+2;
        result=kit_ui_draw_button(&p->derive_ui,frame,button,row==0?"Coulomb":"+",state);
        if(result.code!=CORE_OK)return result;
    }
    rect.y=pane->rect.y+s->pane_style.header_height+CMS_MIXED_EDITOR_TOP_PX+CMS_MIXED_PROPERTY_COUNT*CMS_MIXED_EDITOR_ROW_PX;
    return connected_mechanics_sim_render_inspector_row(p,frame,&rect,bottom,"Apply restarts both bodies; Revert keeps the live state.");
}
