#include "connected_mechanics_sim/runtime/world2d_session.h"
#include "connected_mechanics_sim/world2d/world2d_presets.h"
#include "connected_mechanics_sim/control/control.h"
#include "connected_mechanics_sim/viewport/viewport.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include <stdio.h>
#include <stdint.h>
bool cms_world2d_native_select(ConnectedMechanicsAppContext *c,size_t index) {
    const CmsWorld2DPreset *p=cms_world2d_preset_at(index);
    if(!c||!p)return false;
    if(!cms_control_native_source_available(c)){
        snprintf(c->command_system.message,sizeof(c->command_system.message),"Finish or discard the pending agent work before selecting a world.");return false;
    }
    ConnectedMechanicsSessionCode code=cms_world2d_session_apply(c,connected_mechanics_sim_session_identity(c),&p->source,&p->controls);
    if(code!=CMS_SESSION_OK){snprintf(c->command_system.message,sizeof(c->command_system.message),"Pause and finish drafts before selecting a world; current scene retained.");return false;}
    snprintf(c->world2d_preset_id,sizeof(c->world2d_preset_id),"%s",p->id);
    snprintf(c->world2d_label,sizeof(c->world2d_label),"%s",p->label);
    snprintf(c->command_system.message,sizeof(c->command_system.message),"%s ready. Space Play/Pause; period Step; R Reset; F Fit.",p->label);
    cms_world2d_native_present(c);
    return true;
}
void cms_world2d_native_present(ConnectedMechanicsAppContext *c) {
    c->workspace.dynamic_selected_node_index=c->workspace.dynamic_selected_connector_index=UINT32_MAX;
    c->workspace.rigid_selected_body_index=c->workspace.rigid_selected_joint_index=UINT32_MAX;
    (void)connected_mechanics_sim_workspace_clear_dynamic_hover(c);
    (void)connected_mechanics_sim_workspace_clear_spring_property_interaction(c);
    if(c->viewport.initialized){
        c->viewport.inspection_3d_active=false;
        (void)connected_mechanics_sim_viewport_2d_activate(c);
        const CorePaneLeafRect *pane=connected_mechanics_sim_workspace_pane(c,CONNECTED_MECHANICS_PANE_CENTER);
        if(pane)(void)connected_mechanics_sim_viewport_fit(c,pane->rect.width,pane->rect.height);
    }
}
const char *cms_world2d_failure_notice(CmsWorld2DResult result) {
    switch(result){
    case CMS_WORLD2D_WORK_LIMIT:return "Work limit reached. Last accepted state kept. Reset to restart.";
    case CMS_WORLD2D_MOTION_LIMIT:return "Motion too fast for safe contact. State kept. Reset to restart.";
    case CMS_WORLD2D_MATERIAL_LIMIT:return "Deformation exceeds this material. State kept. Reset to restart.";
    case CMS_WORLD2D_CONSTRAINT_LIMIT:return "Contacts or attachments did not converge. State kept. Reset.";
    case CMS_WORLD2D_NONFINITE:return "Invalid numerical state rejected. State kept. Reset to restart.";
    default:return "World step rejected. Last accepted state kept. Reset to restart.";
    }
}
