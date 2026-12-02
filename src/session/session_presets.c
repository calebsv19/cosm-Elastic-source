#include "connected_mechanics_sim/session/session.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "connected_mechanics_sim/mechanics/mechanics_coupling.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid_presentation.h"
#include <string.h>
bool connected_mechanics_sim_session_select_preset(ConnectedMechanicsAppContext *c,bool scalable,size_t index) {
    if(!c || !c->sim_initialized || !c->sim_loop.paused || c->dynamic_edit_mode || c->rigid_edit_mode)return false;
    ConnectedMechanicsProjectDocument doc=c->project_session.document;
    doc.cloth3d_source_present=false;memset(&doc.cloth3d_source,0,sizeof(doc.cloth3d_source));doc.schema_minor=24u;
    if(scalable) {
        if(!connected_mechanics_sim_scalable_cloth_preset_at(index,&doc.scalable_cloth_source))return false;
        doc.scalable_cloth_source_present=true;
        doc.active_system=CONNECTED_MECHANICS_ACTIVE_SYSTEM_SCALABLE_CLOTH;
    } else {
        const ConnectedMechanicsMechanicsPreset *preset=connected_mechanics_sim_mechanics_preset_at(index);
        if(!preset)return false;
        doc.active_system=CONNECTED_MECHANICS_ACTIVE_SYSTEM_ORIGINAL;
        doc.rigid_present=preset->rigid_seed!=NULL;
        memset(&doc.rigid_world,0,sizeof(doc.rigid_world));
        if(preset->seed) {
            if(!preset->seed(&doc.dynamic_assembly))return false;
        } else if(preset->rigid_seed) {
            ConnectedMechanicsRigidWorldState state; ConnectedMechanicsRigidWorldDiagnostics diagnostics;
            ConnectedMechanicsDynamicRuntime proxy;
            if(!preset->rigid_seed(&doc.rigid_world) ||
                !connected_mechanics_sim_rigid_world_reset(&doc.rigid_world,&state,&diagnostics) ||
                !connected_mechanics_sim_rigid_sync_visual_proxy(preset->id,&doc.rigid_world,&state,&doc.dynamic_assembly,&proxy))return false;
        } else return false;
        if(preset->rigid_seed && preset->seed && !preset->rigid_seed(&doc.rigid_world))return false;
        if(!connected_mechanics_sim_mixed_scene2d_from_preset(preset->id,preset->label,
            &doc.dynamic_assembly,doc.rigid_present?&doc.rigid_world:NULL,&doc.mixed_scene))return false;
        if(preset->rigid_seed && preset->seed && !connected_mechanics_sim_coupling_configure_preset(&doc.mixed_scene))return false;
        doc.mixed_scene_present=true;
    }
    ConnectedMechanicsSessionRequest q={CMS_SESSION_APPLY_SOURCE,connected_mechanics_sim_session_identity(c),0,&doc};
    return connected_mechanics_sim_session_execute(c,&q).code==CMS_SESSION_OK;
}
