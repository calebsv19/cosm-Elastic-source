#include "connected_mechanics_sim/mechanics/mechanics_surface_material.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include <math.h>
#include <string.h>

static bool edge_matches(const ConnectedMechanicsDynamicConstraint *c,uint32_t a,uint32_t b) {
    return c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE &&
        ((c->node_a_index==a && c->node_b_index==b) || (c->node_a_index==b && c->node_b_index==a));
}
bool connected_mechanics_sim_surface_material_compile(const ConnectedMechanicsDynamicAssembly *s,
    const ConnectedMechanicsSurfaceMaterial *m,ConnectedMechanicsDynamicAssembly *out) {
    if(!s)return false;
    ConnectedMechanicsDynamicAssembly base=*s;
    memset(&base.surface_material,0,sizeof(base.surface_material));
    s=&base;
    if(!m || !out || m->version!=1 || !isfinite(m->edge_modulus_n_per_m) ||
       !isfinite(m->area_modulus_n_per_m) || m->edge_modulus_n_per_m<=0 || m->area_modulus_n_per_m<=0 ||
       !connected_mechanics_sim_dynamic_assembly_validate(s) || s->connector_count)return false;
    double weights[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY]={0};
    unsigned count[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY]={0};
    int winding[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY]={0};
    bool used[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY]={false};
    ConnectedMechanicsDynamicAssembly candidate=*s;
    size_t triangles=0;
    for(size_t k=0;k<s->constraint_count;++k) {
        const ConnectedMechanicsDynamicConstraint *c=&s->constraints[k];
        if(c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT)continue;
        if(c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE)continue;
        if(c->kind!=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA)return false;
        uint32_t ids[3]={c->node_a_index,c->node_b_index,c->node_c_index};
        double lengths[3];
        for(size_t j=0;j<k;++j) {
            const ConnectedMechanicsDynamicConstraint *prior=&s->constraints[j];
            if(prior->kind!=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA)continue;
            uint32_t old[3]={prior->node_a_index,prior->node_b_index,prior->node_c_index};
            unsigned matches=0;
            for(size_t a=0;a<3;++a)for(size_t b=0;b<3;++b)if(ids[a]==old[b])++matches;
            if(matches==3)return false;
        }
        for(size_t side=0;side<3;++side) {
            uint32_t a=ids[side],b=ids[(side+1)%3];size_t found=s->constraint_count;
            for(size_t j=0;j<s->constraint_count;++j)if(edge_matches(&s->constraints[j],a,b)) {
                if(found!=s->constraint_count)return false;
                found=j;
            }
            if(found==s->constraint_count || ++count[found]>2)return false;
            winding[found]+=a<b?1:-1;
            if(count[found]==2 && winding[found]!=0)return false;
            lengths[side]=s->constraints[found].rest_length_m;
            weights[found]+=c->rest_area_m2/3.;used[a]=used[b]=true;
        }
        double p=(lengths[0]+lengths[1]+lengths[2])/2;
        double square=p*(p-lengths[0])*(p-lengths[1])*(p-lengths[2]);
        if(!isfinite(square) || square<=0 || fabs(sqrt(square)-c->rest_area_m2)>1e-8*c->rest_area_m2)return false;
        candidate.constraints[k].compliance_m_per_n=c->rest_area_m2/m->area_modulus_n_per_m;
        ++triangles;
    }
    if(!triangles)return false;
    for(size_t i=0;i<s->node_count;++i)if(!used[i])return false;
    for(size_t i=0;i<s->constraint_count;++i) {
        if(s->constraints[i].kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE) {
            double length=s->constraints[i].rest_length_m;
            if(weights[i]<=0)return false;
            candidate.constraints[i].compliance_m_per_n=length*length/(m->edge_modulus_n_per_m*weights[i]);
        }
        if(candidate.constraints[i].kind!=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT &&
           (!isfinite(candidate.constraints[i].compliance_m_per_n) || candidate.constraints[i].compliance_m_per_n<=0))return false;
    }
    if(!connected_mechanics_sim_dynamic_assembly_validate(&candidate))return false;
    candidate.surface_material.version=m->version;
    candidate.surface_material.edge_modulus_n_per_m=m->edge_modulus_n_per_m;
    candidate.surface_material.area_modulus_n_per_m=m->area_modulus_n_per_m;
    *out=candidate;return true;
}

bool connected_mechanics_sim_surface_material_consistent(const ConnectedMechanicsDynamicAssembly *a) {
    if(!a)return false;
    if(!a->surface_material.version)return a->surface_material.edge_modulus_n_per_m==0 && a->surface_material.area_modulus_n_per_m==0;
    ConnectedMechanicsDynamicAssembly compiled;
    if(!connected_mechanics_sim_surface_material_compile(a,&a->surface_material,&compiled))return false;
    for(size_t i=0;i<a->constraint_count;++i)
        if(a->constraints[i].compliance_m_per_n!=compiled.constraints[i].compliance_m_per_n)return false;
    return true;
}
