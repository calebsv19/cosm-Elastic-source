#include "connected_mechanics_sim/mechanics/mechanics_mass.h"
#include "connected_mechanics_sim/mechanics/mechanics_surface_material.h"
#include <string.h>
#include "connected_mechanics_sim/workspace/workspace_deformable_editor.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/render/render_pipeline.h"
#include <math.h>

bool connected_mechanics_sim_deformable_surface_supported(const ConnectedMechanicsDynamicAssembly *a) {
    ConnectedMechanicsDynamicAssembly compiled;
    ConnectedMechanicsSurfaceMaterial m={1,250,1000};
    return a && connected_mechanics_sim_surface_material_compile(a,&m,&compiled);
}

static bool matches(const ConnectedMechanicsDynamicConstraint *constraint, ConnectedMechanicsDeformableProperty property) {
    if (property == CONNECTED_MECHANICS_DEFORMABLE_STRETCH_SCALE)
        return constraint->family == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH &&
            (constraint->kind == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE || constraint->kind == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION);
    if (property == CONNECTED_MECHANICS_DEFORMABLE_BEND_SCALE) return constraint->kind == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_ANGLE;
    return property == CONNECTED_MECHANICS_DEFORMABLE_AREA_SCALE && constraint->kind == CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA;
}

bool connected_mechanics_sim_deformable_compliance_range(const ConnectedMechanicsDynamicAssembly *a,
    ConnectedMechanicsDeformableProperty property, double *minimum, double *maximum) {
    bool found = false;
    if (!a || !minimum || !maximum) return false;
    *minimum = INFINITY; *maximum = 0.0;
    for (size_t i=0u; i<a->constraint_count; ++i) if (matches(&a->constraints[i], property)) {
        double value = property == CONNECTED_MECHANICS_DEFORMABLE_BEND_SCALE ? a->constraints[i].angular_compliance_rad_per_nm : a->constraints[i].compliance_m_per_n;
        *minimum = fmin(*minimum, value); *maximum = fmax(*maximum, value); found = true;
    }
    return found;
}

bool connected_mechanics_sim_deformable_edit_supported(const ConnectedMechanicsAppContext *c) {
    return c != NULL && c->dynamic_edit_mode && c->sim_loop.paused &&
        !c->rigid_published && !c->dynamic_draft_mixed_scene_present &&
        connected_mechanics_sim_render_has_deformable_readback(&c->dynamic_draft_assembly);
}

bool connected_mechanics_sim_deformable_set_property(ConnectedMechanicsAppContext *c,
    ConnectedMechanicsDeformableProperty property, double value) {
    ConnectedMechanicsDynamicAssembly candidate;
    ConnectedMechanicsDynamicRuntime preview;
    if (!connected_mechanics_sim_deformable_edit_supported(c) || !isfinite(value)) return false;
    candidate = c->dynamic_draft_assembly;
    switch (property) {
        case CONNECTED_MECHANICS_DEFORMABLE_FRICTION_POLICY:
            if(value!=0 && value!=1)return false;
            candidate.friction_policy=(uint32_t)value;break;
        case CONNECTED_MECHANICS_DEFORMABLE_SURFACE_MODE:
            if(value!=0 && value!=1)return false;
            if(value==0)memset(&candidate.surface_material,0,sizeof(candidate.surface_material));
            else if(!candidate.surface_material.version) {
                ConnectedMechanicsSurfaceMaterial m={1,250,1000};
                if(!connected_mechanics_sim_surface_material_compile(&candidate,&m,&candidate))return false;
            }
            break;
        case CONNECTED_MECHANICS_DEFORMABLE_MOMENTUM_POLICY:
            if(value!=0 && value!=1)return false;
            candidate.momentum_policy=(uint32_t)value;break;
        case CONNECTED_MECHANICS_DEFORMABLE_GRAVITY:
            if (value < -100.0 || value > 100.0) return false;
            candidate.gravity_y_m_per_s2 = value; break;
        case CONNECTED_MECHANICS_DEFORMABLE_MASS_DECAY:
            if(value<0 || value>10)return false;
            candidate.mass_decay_per_s=value;break;
        case CONNECTED_MECHANICS_DEFORMABLE_DAMPING:
            if (value < 0.0 || value > 10.0) return false;
            candidate.linear_damping_n_s_per_m = value; break;
        case CONNECTED_MECHANICS_DEFORMABLE_TOTAL_MASS:
            if(!connected_mechanics_sim_mass_scale(&candidate,value,&candidate))return false;
            break;
        case CONNECTED_MECHANICS_DEFORMABLE_MASS_DISTRIBUTION:
            if(value!=0 && value!=1)return false;
            if(!connected_mechanics_sim_mass_distribute(&candidate,value==1,&candidate))return false;
            break;
        case CONNECTED_MECHANICS_DEFORMABLE_STRETCH_SCALE:
        case CONNECTED_MECHANICS_DEFORMABLE_BEND_SCALE:
        case CONNECTED_MECHANICS_DEFORMABLE_AREA_SCALE: {
            bool found = false;
            if (value < 0.01 || value > 100.0) return false;
            if(candidate.surface_material.version && property!=CONNECTED_MECHANICS_DEFORMABLE_BEND_SCALE) {
                ConnectedMechanicsSurfaceMaterial m=candidate.surface_material;
                if(property==CONNECTED_MECHANICS_DEFORMABLE_STRETCH_SCALE)m.edge_modulus_n_per_m/=value;
                else m.area_modulus_n_per_m/=value;
                if(!connected_mechanics_sim_surface_material_compile(&candidate,&m,&candidate))return false;
                break;
            }
            for (size_t i=0u; i<candidate.constraint_count; ++i) if (matches(&candidate.constraints[i], property)) {
                double *compliance = property == CONNECTED_MECHANICS_DEFORMABLE_BEND_SCALE
                    ? &candidate.constraints[i].angular_compliance_rad_per_nm : &candidate.constraints[i].compliance_m_per_n;
                double scaled = *compliance * value;
                if (!isfinite(scaled) || scaled > 100.0 || (scaled > 0.0 && scaled < 1e-12)) return false;
                *compliance = scaled; found = true;
            }
            if (!found) return false;
            break;
        }
        default: return false;
    }
    if (!connected_mechanics_sim_dynamic_assembly_validate(&candidate) ||
        !connected_mechanics_sim_dynamic_runtime_reset(&candidate, &preview)) return false;
    c->dynamic_draft_assembly = candidate;
    c->dynamic_draft_runtime = preview;
    c->dynamic_draft_dirty = true;
    return true;
}

bool connected_mechanics_sim_deformable_property_pointer(ConnectedMechanicsAppContext *c, float x, float y) {
    const CorePaneLeafRect *pane;
    if (!connected_mechanics_sim_deformable_edit_supported(c)) return false;
    pane = connected_mechanics_sim_workspace_pane(c, CONNECTED_MECHANICS_PANE_RIGHT);
    if (pane == NULL || x < pane->rect.x+12.0f || x >= pane->rect.x+pane->rect.width-12.0f) return false;
    size_t row = 0u;
    for (int property=0; property<CONNECTED_MECHANICS_DEFORMABLE_PROPERTY_COUNT; ++property) {
        double minimum, maximum;
        if(property==CONNECTED_MECHANICS_DEFORMABLE_MASS_DISTRIBUTION && !connected_mechanics_sim_deformable_surface_supported(&c->dynamic_draft_assembly))continue;
        if(property==CONNECTED_MECHANICS_DEFORMABLE_FRICTION_POLICY && !c->dynamic_draft_assembly.static_collider_count && !c->dynamic_draft_assembly.kinematic_body_count)continue;
        if(property==CONNECTED_MECHANICS_DEFORMABLE_SURFACE_MODE && !connected_mechanics_sim_deformable_surface_supported(&c->dynamic_draft_assembly))continue;
        if (property >= CONNECTED_MECHANICS_DEFORMABLE_STRETCH_SCALE && property<=CONNECTED_MECHANICS_DEFORMABLE_AREA_SCALE &&
            !connected_mechanics_sim_deformable_compliance_range(&c->dynamic_draft_assembly, (ConnectedMechanicsDeformableProperty)property, &minimum, &maximum)) continue;
        float top = pane->rect.y + c->workspace.pane_style.header_height + CMS_DEFORMABLE_EDITOR_TOP_PX + (float)row++*CMS_DEFORMABLE_EDITOR_ROW_PX;
        double value;
        bool increase = x >= pane->rect.x + pane->rect.width * 0.5f;
        if (y < top || y >= top+26.0f) continue;
        if (property == CONNECTED_MECHANICS_DEFORMABLE_GRAVITY) {
            double old = c->dynamic_draft_assembly.gravity_y_m_per_s2;
            value = old + (increase ? 1.0 : -1.0);
            if ((old < 0.0 && value > 0.0) || (old > 0.0 && value < 0.0)) value = 0.0;
        }
        else if(property==CONNECTED_MECHANICS_DEFORMABLE_MASS_DECAY)value=fmax(0,c->dynamic_draft_assembly.mass_decay_per_s+(increase?.25:-.25));
        else if (property == CONNECTED_MECHANICS_DEFORMABLE_DAMPING)
            value = fmax(0.0,c->dynamic_draft_assembly.linear_damping_n_s_per_m + (increase ? 0.05 : -0.05));
        else if (property == CONNECTED_MECHANICS_DEFORMABLE_MOMENTUM_POLICY || property == CONNECTED_MECHANICS_DEFORMABLE_SURFACE_MODE || property == CONNECTED_MECHANICS_DEFORMABLE_FRICTION_POLICY) value=increase?1:0;
        else if(property==CONNECTED_MECHANICS_DEFORMABLE_MASS_DISTRIBUTION)value=increase?1:0;
        else if (property >= CONNECTED_MECHANICS_DEFORMABLE_STRETCH_SCALE) value = increase ? 2.0 : 0.5;
        else {
            ConnectedMechanicsMassReadback mass;
            if(!connected_mechanics_sim_mass_measure(&c->dynamic_draft_assembly,&mass))return false;
            value=mass.total_kg*(increase?2.:.5);
        }
        (void)connected_mechanics_sim_deformable_set_property(c,(ConnectedMechanicsDeformableProperty)property,value);
        return true;
    }
    return false;
}
