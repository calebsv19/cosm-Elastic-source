#include "connected_mechanics_sim/mechanics/mechanics_mass.h"
#include "connected_mechanics_sim/workspace/workspace_deformable_editor.h"
#include "connected_mechanics_sim/mechanics/mechanics_preset.h"
#include "connected_mechanics_sim/render/render_pipeline.h"
#include <math.h>
#include <stdio.h>
bool connected_mechanics_sim_render_has_deformable_readback(const ConnectedMechanicsDynamicAssembly *a) {
    size_t areas=0;bool fixed=false;
    for(size_t i=0;i<a->node_count;++i)fixed|=a->nodes[i].fixed;
    for(size_t i=0;i<a->constraint_count;++i) {
        if(a->constraints[i].kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION || a->constraints[i].kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_ANGLE)return true;
        areas+=a->constraints[i].kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA;
    }
    return areas>0 && !fixed && a->connector_count==0;
}
CoreResult connected_mechanics_sim_render_deformable_inspector(ConnectedMechanicsRenderPipelineState *p,
 KitRenderFrame *frame,const ConnectedMechanicsFrameSnapshot *snapshot,KitRenderRect rect,float bottom) {
    const ConnectedMechanicsDynamicAssembly *a=&snapshot->dynamic_assembly;
    const ConnectedMechanicsDynamicRuntime *s=&snapshot->dynamic_runtime;
    size_t ropes=0,slack=0,bends=0,areas=0,inverted=0;double extension=0,angle_error=0,area=0,rest=0,min_ratio=1,angle_rest=0;
    for(size_t i=0;i<a->constraint_count;++i) {
        const ConnectedMechanicsDynamicConstraint *c=&a->constraints[i];
        if(c->kind!=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION && c->kind!=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_ANGLE && c->kind!=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA)continue;
        const ConnectedMechanicsRuntimeNodeState *n=&s->nodes[c->node_a_index],*m=&s->nodes[c->node_b_index],*d=c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION ? n : &s->nodes[c->node_c_index];
        double ux=m->position_x_m-n->position_x_m,uy=m->position_y_m-n->position_y_m;
        if(c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION) {++ropes;double e=hypot(ux,uy)-c->rest_length_m;slack+=e< -1e-5;extension=fmax(extension,e);}
        if(c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_ANGLE) {++bends;double vx=d->position_x_m-m->position_x_m,vy=d->position_y_m-m->position_y_m;
            angle_error=fmax(angle_error,fabs(remainder(atan2(ux*vy-uy*vx,ux*vx+uy*vy)-c->rest_angle_rad,6.283185307179586)));angle_rest=c->rest_angle_rad;}
        if(c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA) {++areas;double ar=.5*(ux*(d->position_y_m-n->position_y_m)-uy*(d->position_x_m-n->position_x_m));area+=ar;rest+=c->rest_area_m2;inverted+=ar<=0;min_ratio=fmin(min_ratio,ar/c->rest_area_m2);}
    }
    char rows[32][CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];size_t count=0;
    const ConnectedMechanicsMechanicsPreset *preset=connected_mechanics_sim_mechanics_preset_find(a->fixture_id);
    if(preset) {snprintf(rows[count++],sizeof(rows[0]),"%s",preset->label);snprintf(rows[count++],sizeof(rows[0]),"%s",preset->summary);}
    snprintf(rows[count++],sizeof(rows[0]),"Family: %s",ropes ? "tension-only rope" : bends ? "angular bending strand" : areas ? "closed soft patch" : "distance-linked assembly");
    snprintf(rows[count++],sizeof(rows[0]),"Time: %.3f s | gravity %.3g m/s2",s->measurements.simulation_time_s,a->gravity_y_m_per_s2);
    snprintf(rows[count++],sizeof(rows[0]),"Work: 4 substeps / %u iterations",snapshot->mixed_contact_mode?20:a->constraint_iterations);
    if(snapshot->mixed_contact_mode)snprintf(rows[count-1],sizeof(rows[0]),"Work: 4 x %u microsteps / 20 iter",snapshot->rigid_world_state.mixed_contact.microsteps?snapshot->rigid_world_state.mixed_contact.microsteps:4);
    snprintf(rows[count++],sizeof(rows[0]),"Particles: %zu | constraints %zu",a->node_count,a->constraint_count);
    if(ropes) {snprintf(rows[count++],sizeof(rows[0]),"Rope: %zu slack / %zu links",slack,ropes);snprintf(rows[count++],sizeof(rows[0]),"Stretch: max %.5g m",extension);snprintf(rows[count++],sizeof(rows[0]),"Rest: explicit link lengths; no compression force");}
    if(bends) {snprintf(rows[count++],sizeof(rows[0]),"Bends: %zu | rest %.4g rad",bends,angle_rest);snprintf(rows[count++],sizeof(rows[0]),"Angle error: max %.5g rad",angle_error);snprintf(rows[count++],sizeof(rows[0]),"Rest: signed turning angles; stretch stays bilateral");}
    if(areas) {snprintf(rows[count++],sizeof(rows[0]),"Area: %.5g / %.5g m2",area,rest);snprintf(rows[count++],sizeof(rows[0]),"Ratio: %.5g | min %.5g",area/rest,min_ratio);snprintf(rows[count++],sizeof(rows[0]),"Triangles: %zu | inverted %zu",areas,inverted);}
    if(!snapshot->coupled) {
        const ConnectedMechanicsEnergyReadback *e=&snapshot->particle_energy;
        if(e->valid) {
            snprintf(rows[count++],sizeof(rows[0]),"Kinetic: %.5g J",e->kinetic_j);
            snprintf(rows[count++],sizeof(rows[0]),"Elastic%s: %.5g J",e->complete?"":" (partial)",e->elastic_j);
            snprintf(rows[count++],sizeof(rows[0]),"Gravity (origin): %.5g J",e->gravity_j);
            if(e->complete)snprintf(rows[count++],sizeof(rows[0]),"Total mechanical: %.5g J",e->total_j);
            else snprintf(rows[count++],sizeof(rows[0]),"Total unavailable: %zu hard constraints",e->hard_constraints);
        } else snprintf(rows[count++],sizeof(rows[0]),"Energy unavailable for this state");
    }
    if(snapshot->coupled) {
        const CoreRigid2DBody *body=&snapshot->rigid_world_state.bodies[0];
        snprintf(rows[count++],sizeof(rows[0]),"Rigid body 0: %.3g kg | angle %.4g rad",body->mass_kg,body->angle_rad);
        if(snapshot->mixed_contact_mode) {
            const ConnectedMechanicsMixedContactReadback *d=&snapshot->rigid_world_state.mixed_contact;
            if(snapshot->mixed_contact_mode==3)snprintf(rows[count++],sizeof(rows[0]),"Edge friction: Coulomb | mu %.3g",snapshot->mixed_edge_friction);
            else snprintf(rows[count++],sizeof(rows[0]),"Contact: %s | frictionless",snapshot->mixed_contact_mode==2?"points + boundary edges":"points");
            snprintf(rows[count++],sizeof(rows[0]),"Hits: %zu point / %zu edge / %zu rigid",d->point_contacts,d->edge_contacts,d->rigid_contacts);
            if(snapshot->mixed_contact_mode==3)snprintf(rows[count++],sizeof(rows[0]),"Depth %.3g m | stick hits %zu",d->maximum_penetration_m,d->sticking_contacts);
            else snprintf(rows[count++],sizeof(rows[0]),"Peak correction depth: %.4g m",d->maximum_penetration_m);
            if(d->microsteps) {
                snprintf(rows[count++],sizeof(rows[0]),"Kinetic energy: %.5g J",d->kinetic_energy_j);
                snprintf(rows[count++],sizeof(rows[0]),"Momentum: (%.4g, %.4g) kg m/s",d->momentum_x_kg_mps,d->momentum_y_kg_mps);
            } else snprintf(rows[count++],sizeof(rows[0]),"Energy / momentum: available after Step");
        } else snprintf(rows[count++],sizeof(rows[0]),"Two-way attachment | file-authored; Edit unavailable");
    }
    if(!snapshot->coupled) {
        ConnectedMechanicsMassReadback mass;
        if(connected_mechanics_sim_mass_measure(a,&mass)) {
            snprintf(rows[count++],sizeof(rows[0]),"Mass: %.4g kg | %s",mass.total_kg,mass.rest_area?"rest area":mass.equal_points?"equal points":"custom weights");
            snprintf(rows[count++],sizeof(rows[0]),"Point masses: %.3g - %.3g kg",mass.minimum_kg,mass.maximum_kg);
            snprintf(rows[count++],sizeof(rows[0]),"Authored decay: %.3g - %.3g /s",mass.drag_rate_min_per_s,mass.drag_rate_max_per_s);
        }
    }
    for(int property=CONNECTED_MECHANICS_DEFORMABLE_STRETCH_SCALE;property<=CONNECTED_MECHANICS_DEFORMABLE_AREA_SCALE;++property) {
        double minimum,maximum;
        if(!connected_mechanics_sim_deformable_compliance_range(a,(ConnectedMechanicsDeformableProperty)property,&minimum,&maximum))continue;
        const char *family=property==CONNECTED_MECHANICS_DEFORMABLE_STRETCH_SCALE?"Stretch":property==CONNECTED_MECHANICS_DEFORMABLE_BEND_SCALE?"Bend":"Area";
        if(minimum==maximum)snprintf(rows[count++],sizeof(rows[0]),"%s compliance: %.3g",family,minimum);
        else snprintf(rows[count++],sizeof(rows[0]),"%s compliance: %.3g - %.3g",family,minimum,maximum);
    }
    if(a->surface_material.version) {
        snprintf(rows[count++],sizeof(rows[0]),"Surface stretch: %.4g N/m",a->surface_material.edge_modulus_n_per_m);
        snprintf(rows[count++],sizeof(rows[0]),"Surface area: %.4g N/m",a->surface_material.area_modulus_n_per_m);
    }
    snprintf(rows[count++],sizeof(rows[0]),"Free-body momentum: %s",a->momentum_policy?"On (unanchored components)":"Off (original projection)");
    if((a->static_collider_count || a->kinematic_body_count) && snapshot->mixed_contact_mode!=3)
        snprintf(rows[count++],sizeof(rows[0]),"Obstacle friction: %s",a->friction_policy?"Coulomb":"Off (legacy)");
    snprintf(rows[count++],sizeof(rows[0]),"Contacts: %zu | drag/point %.3g Ns/m",s->measurements.contact_count,a->linear_damping_n_s_per_m);
    snprintf(rows[count++],sizeof(rows[0]),"State: %s",s->code==CONNECTED_MECHANICS_DYNAMIC_OK ? "finite accepted" : s->message);
    for(size_t i=0;i<count;++i) {CoreResult result=connected_mechanics_sim_render_inspector_row(p,frame,&rect,bottom,rows[i]);if(result.code!=CORE_OK)return result;}
    return core_result_ok();
}

CoreResult connected_mechanics_sim_render_deformable_editor(ConnectedMechanicsRenderPipelineState *p,
    KitRenderFrame *frame, const ConnectedMechanicsFrameSnapshot *snapshot, const CorePaneLeafRect *pane) {
    const ConnectedMechanicsDynamicAssembly *a = &snapshot->dynamic_assembly;
    const ConnectedMechanicsMechanicsPreset *preset = connected_mechanics_sim_mechanics_preset_find(a->fixture_id);
    const float bottom = pane->rect.y + pane->rect.height - 8.0f;
    KitRenderRect rect = {pane->rect.x+12.0f, pane->rect.y+snapshot->pane_style.header_height+40.0f,
        pane->rect.width-24.0f, 20.0f};
    CoreResult result = connected_mechanics_sim_render_inspector_row(p,frame,&rect,bottom,
        preset ? preset->label : "Deformable experiment");
    if(result.code != CORE_OK) return result;
    ConnectedMechanicsMassReadback mass={0};
    (void)connected_mechanics_sim_mass_measure(a,&mass);
    size_t row = 0u;
    for(int property=0;property<CONNECTED_MECHANICS_DEFORMABLE_PROPERTY_COUNT;++property) {
        double minimum=0.0, maximum=0.0;
        if(property==CONNECTED_MECHANICS_DEFORMABLE_MASS_DISTRIBUTION && !mass.area_supported)continue;
        if(property==CONNECTED_MECHANICS_DEFORMABLE_FRICTION_POLICY && !a->static_collider_count && !a->kinematic_body_count)continue;
        if(property==CONNECTED_MECHANICS_DEFORMABLE_SURFACE_MODE && !connected_mechanics_sim_deformable_surface_supported(a))continue;
        if (property >= CONNECTED_MECHANICS_DEFORMABLE_STRETCH_SCALE && property<=CONNECTED_MECHANICS_DEFORMABLE_AREA_SCALE &&
            !connected_mechanics_sim_deformable_compliance_range(a,(ConnectedMechanicsDeformableProperty)property,&minimum,&maximum)) continue;
        char label[128];
        float top = pane->rect.y + snapshot->pane_style.header_height + CMS_DEFORMABLE_EDITOR_TOP_PX + (float)row++*CMS_DEFORMABLE_EDITOR_ROW_PX;
        const char *minus = property==CONNECTED_MECHANICS_DEFORMABLE_MASS_DECAY ? "-" : property==CONNECTED_MECHANICS_DEFORMABLE_MASS_DISTRIBUTION ? "Equal" : (property==CONNECTED_MECHANICS_DEFORMABLE_MOMENTUM_POLICY || property==CONNECTED_MECHANICS_DEFORMABLE_SURFACE_MODE || property==CONNECTED_MECHANICS_DEFORMABLE_FRICTION_POLICY) ? "Off" : property>=3 ? "Stiffer" : property==2 ? "Half" : "-";
        const char *plus = property==CONNECTED_MECHANICS_DEFORMABLE_MASS_DECAY ? "+" : property==CONNECTED_MECHANICS_DEFORMABLE_MASS_DISTRIBUTION ? "Rest area" : (property==CONNECTED_MECHANICS_DEFORMABLE_MOMENTUM_POLICY || property==CONNECTED_MECHANICS_DEFORMABLE_SURFACE_MODE || property==CONNECTED_MECHANICS_DEFORMABLE_FRICTION_POLICY) ? "On" : property>=3 ? "Softer" : property==2 ? "Double" : "+";
        if(property==0)snprintf(label,sizeof(label),"Gravity: %.4g m/s2",a->gravity_y_m_per_s2);
        else if(property==CONNECTED_MECHANICS_DEFORMABLE_MASS_DECAY)snprintf(label,sizeof(label),"Velocity decay: %.4g /s",a->mass_decay_per_s);
        else if(property==1)snprintf(label,sizeof(label),"Drag / point: %.4g Ns/m",a->linear_damping_n_s_per_m);
        else if(property==CONNECTED_MECHANICS_DEFORMABLE_MOMENTUM_POLICY)snprintf(label,sizeof(label),"Free-body momentum: %s",a->momentum_policy?"On":"Off");
        else if(property==CONNECTED_MECHANICS_DEFORMABLE_FRICTION_POLICY)snprintf(label,sizeof(label),"Obstacle friction: %s",a->friction_policy?"On":"Off");
        else if(property==CONNECTED_MECHANICS_DEFORMABLE_SURFACE_MODE)snprintf(label,sizeof(label),"Surface material: %s",a->surface_material.version?"On":"Off");
        else if(a->surface_material.version && (property==3 || property==5))snprintf(label,sizeof(label),"Surface %s: %.4g N/m",property==3?"stretch":"area",property==3?a->surface_material.edge_modulus_n_per_m:a->surface_material.area_modulus_n_per_m);
        else if(property==CONNECTED_MECHANICS_DEFORMABLE_MASS_DISTRIBUTION)snprintf(label,sizeof(label),"Mass: %s",mass.rest_area?"Rest-area weights":mass.equal_points?"Equal points":"Custom weights");
        else if(property==2)snprintf(label,sizeof(label),"Total mass: %.4g kg",mass.total_kg);
        else {
            const char *family = property==3 ? "Stretch" : property==4 ? "Bend" : "Area";
            if(minimum == maximum)snprintf(label,sizeof(label),"%s compliance: %.3g",family,minimum);
            else snprintf(label,sizeof(label),"%s compliance: %.3g - %.3g",family,minimum,maximum);
        }
        rect.y=top-35.0f;
        result=connected_mechanics_sim_render_inspector_row(p,frame,&rect,bottom,label);
        if(result.code!=CORE_OK)return result;
        if(top+26.0f>bottom)continue;
        KitRenderRect button={pane->rect.x+12.0f,top,(pane->rect.width-28.0f)*0.5f,26.0f};
        result=kit_ui_draw_button(&p->derive_ui,frame,button,minus,KIT_UI_STATE_NORMAL);
        if(result.code!=CORE_OK)return result;
        button.x=pane->rect.x+pane->rect.width*0.5f+2.0f;
        result=kit_ui_draw_button(&p->derive_ui,frame,button,plus,KIT_UI_STATE_NORMAL);
        if(result.code!=CORE_OK)return result;
    }
    rect.y=pane->rect.y+snapshot->pane_style.header_height+CMS_DEFORMABLE_EDITOR_TOP_PX+(float)row*CMS_DEFORMABLE_EDITOR_ROW_PX;
    return connected_mechanics_sim_render_inspector_row(p,frame,&rect,bottom,
        a->surface_material.version ? "Apply to restart; Revert to discard. Off keeps compiled stiffness." : connected_mechanics_sim_deformable_surface_supported(a) ? "Surface On: stretch 250, area 1000 N/m. Apply to restart; Revert to discard." : "Apply to restart; Revert to discard. Stiffer halves compliance; Softer doubles it.");
}
