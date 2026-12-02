#include "connected_mechanics_sim/mechanics/mechanics_mass.h"
#include "connected_mechanics_sim/mechanics/mechanics_surface_material.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include <math.h>

static bool area_weights(const ConnectedMechanicsDynamicAssembly *a, double *weights) {
    ConnectedMechanicsDynamicAssembly checked;
    ConnectedMechanicsSurfaceMaterial material={1,250,1000};
    if(!connected_mechanics_sim_surface_material_compile(a,&material,&checked))return false;
    double sum=0;
    for(size_t i=0;i<a->constraint_count;++i) {
        const ConnectedMechanicsDynamicConstraint *c=&a->constraints[i];
        if(c->kind!=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA)continue;
        weights[c->node_a_index]+=c->rest_area_m2/3;
        weights[c->node_b_index]+=c->rest_area_m2/3;
        weights[c->node_c_index]+=c->rest_area_m2/3;
        sum+=c->rest_area_m2;
    }
    if(!isfinite(sum) || sum<=0)return false;
    for(size_t i=0;i<a->node_count;++i)weights[i]/=sum;
    return true;
}

bool connected_mechanics_sim_mass_measure(const ConnectedMechanicsDynamicAssembly *a, ConnectedMechanicsMassReadback *out) {
    if(!a || !out || !connected_mechanics_sim_dynamic_assembly_validate(a))return false;
    ConnectedMechanicsMassReadback m={0};
    m.minimum_kg=INFINITY;m.drag_rate_min_per_s=INFINITY;m.equal_points=true;
    double weights[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY]={0};
    m.area_supported=area_weights(a,weights);m.rest_area=m.area_supported;
    size_t mobile=0;
    for(size_t i=0;i<a->node_count;++i) {
        double mass=a->nodes[i].mass_kg;m.total_kg+=mass;
        m.minimum_kg=fmin(m.minimum_kg,mass);m.maximum_kg=fmax(m.maximum_kg,mass);
        bool pinned=a->nodes[i].fixed;
        for(size_t k=0;k<a->constraint_count;++k)if(a->constraints[k].kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT && a->constraints[k].node_a_index==i && a->constraints[k].compliance_m_per_n==0)pinned=true;
        if(!pinned) {
            double rate=a->mass_decay_per_s+a->linear_damping_n_s_per_m/mass;
            m.drag_rate_min_per_s=fmin(m.drag_rate_min_per_s,rate);
            m.drag_rate_max_per_s=fmax(m.drag_rate_max_per_s,rate);++mobile;
        }
    }
    if(!isfinite(m.total_kg) || m.total_kg<=0)return false;
    if(!mobile)m.drag_rate_min_per_s=0;
    for(size_t i=0;i<a->node_count;++i) {
        double ratio=a->nodes[i].mass_kg/m.total_kg;
        if(fabs(ratio-1./a->node_count)>1e-10)m.equal_points=false;
        if(fabs(ratio-weights[i])>1e-10)m.rest_area=false;
    }
    if(!isfinite(m.drag_rate_max_per_s))return false;
    *out=m;return true;
}

static bool finish(ConnectedMechanicsDynamicAssembly *candidate, ConnectedMechanicsDynamicAssembly *out) {
    for(size_t i=0;i<candidate->node_count;++i)if(candidate->nodes[i].mass_kg<.001 || candidate->nodes[i].mass_kg>100)return false;
    if(!connected_mechanics_sim_dynamic_assembly_validate(candidate))return false;
    *out=*candidate;return true;
}
bool connected_mechanics_sim_mass_scale(const ConnectedMechanicsDynamicAssembly *a,double total,ConnectedMechanicsDynamicAssembly *out) {
    ConnectedMechanicsMassReadback m;
    if(!out || !isfinite(total) || total<=0 || !connected_mechanics_sim_mass_measure(a,&m))return false;
    ConnectedMechanicsDynamicAssembly candidate=*a;
    for(size_t i=0;i<a->node_count;++i)candidate.nodes[i].mass_kg=total*(a->nodes[i].mass_kg/m.total_kg);
    return finish(&candidate,out);
}
bool connected_mechanics_sim_mass_distribute(const ConnectedMechanicsDynamicAssembly *a,bool area,ConnectedMechanicsDynamicAssembly *out) {
    ConnectedMechanicsMassReadback m;
    if(!out || !connected_mechanics_sim_mass_measure(a,&m))return false;
    double weights[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY]={0};
    if(area && !area_weights(a,weights))return false;
    ConnectedMechanicsDynamicAssembly candidate=*a;
    for(size_t i=0;i<a->node_count;++i)candidate.nodes[i].mass_kg=m.total_kg*(area?weights[i]:1./a->node_count);
    return finish(&candidate,out);
}
