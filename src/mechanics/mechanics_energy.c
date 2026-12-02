#include "connected_mechanics_sim/mechanics/mechanics_energy.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include <math.h>
#include <string.h>
bool connected_mechanics_sim_energy_measure(const ConnectedMechanicsDynamicAssembly *a,
    const ConnectedMechanicsRuntimeNodeState *nodes,size_t count,ConnectedMechanicsEnergyReadback *output) {
    ConnectedMechanicsEnergyReadback e;memset(&e,0,sizeof(e));
    if(!a || !nodes || !output || count!=a->node_count || !connected_mechanics_sim_dynamic_assembly_validate(a))return false;
    for(size_t i=0;i<count;++i) {
        const ConnectedMechanicsRuntimeNodeState *p=&nodes[i];double mass=a->nodes[i].mass_kg;
        if(!isfinite(p->position_x_m) || !isfinite(p->position_y_m) || !isfinite(p->velocity_x_m_per_s) || !isfinite(p->velocity_y_m_per_s))return false;
        e.kinetic_j+=.5*mass*(p->velocity_x_m_per_s*p->velocity_x_m_per_s+p->velocity_y_m_per_s*p->velocity_y_m_per_s);
        e.gravity_j-=mass*(a->gravity_x_m_per_s2*p->position_x_m+a->gravity_y_m_per_s2*p->position_y_m);
    }
    for(size_t i=0;i<a->connector_count;++i) {
        const ConnectedMechanicsSpringDamper *c=&a->connectors[i];
        const ConnectedMechanicsRuntimeNodeState *x=&nodes[c->node_a_index],*y=&nodes[c->node_b_index];
        double extension=hypot(y->position_x_m-x->position_x_m,y->position_y_m-x->position_y_m)-c->rest_length_m;
        e.elastic_j+=.5*c->stiffness_n_per_m*extension*extension;++e.elastic_terms;
    }
    for(size_t i=0;i<a->constraint_count;++i) {
        const ConnectedMechanicsDynamicConstraint *c=&a->constraints[i];
        if(c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT){++e.ideal_pins;continue;}
        double compliance=c->compliance_m_per_n;
        if(compliance==0){++e.hard_constraints;continue;}
        const ConnectedMechanicsRuntimeNodeState *x=&nodes[c->node_a_index],*y=&nodes[c->node_b_index];
        double ux=y->position_x_m-x->position_x_m,uy=y->position_y_m-x->position_y_m,delta;
        if(c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE || c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION) {
            delta=hypot(ux,uy)-c->rest_length_m;
            if(c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION)delta=fmax(0,delta);
        } else {
            const ConnectedMechanicsRuntimeNodeState *z=&nodes[c->node_c_index];
            if(c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA) {
                double vx=z->position_x_m-x->position_x_m,vy=z->position_y_m-x->position_y_m;
                delta=.5*(ux*vy-uy*vx)-c->rest_area_m2;
            } else if(c->kind==CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_ANGLE) {
                double vx=z->position_x_m-y->position_x_m,vy=z->position_y_m-y->position_y_m;
                if(hypot(ux,uy)<=1e-12 || hypot(vx,vy)<=1e-12)return false;
                delta=remainder(atan2(ux*vy-uy*vx,ux*vx+uy*vy)-c->rest_angle_rad,6.28318530717958647692);
            } else return false;
        }
        e.elastic_j+=delta*delta/(2*compliance);++e.elastic_terms;
    }
    e.total_j=e.kinetic_j+e.elastic_j+e.gravity_j;
    if(!isfinite(e.kinetic_j) || !isfinite(e.elastic_j) || !isfinite(e.gravity_j) || !isfinite(e.total_j))return false;
    e.valid=true;e.complete=e.hard_constraints==0;*output=e;return true;
}
