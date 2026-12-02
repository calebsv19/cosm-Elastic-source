#include "connected_mechanics_sim/mechanics/mechanics_deformable.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
static void base(ConnectedMechanicsDynamicAssembly *a,const char *id,size_t n) {
    memset(a,0,sizeof(*a));snprintf(a->fixture_id,sizeof(a->fixture_id),"%s",id);
    a->node_count=n;a->gravity_y_m_per_s2=-9.81;a->linear_damping_n_s_per_m=0.08;
    a->constraint_iterations=20;
    for(size_t i=0;i<n;++i) {snprintf(a->nodes[i].id,sizeof(a->nodes[i].id),"point_%02zu",i);a->nodes[i].mass_kg=0.08;}
}
static void link(ConnectedMechanicsDynamicAssembly *a,size_t i,size_t j,double rest,
    ConnectedMechanicsDynamicConstraintKind kind,double compliance) {
    size_t k=a->constraint_count++;ConnectedMechanicsDynamicConstraint *c=&a->constraints[k];
    snprintf(c->id,sizeof(c->id),"edge_%02zu",k);c->kind=kind;
    c->family=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH;
    c->node_a_index=(uint32_t)i;c->node_b_index=(uint32_t)j;c->rest_length_m=rest;c->compliance_m_per_n=compliance;
}
bool connected_mechanics_sim_seed_tension_rope(ConnectedMechanicsDynamicAssembly *a) {
    if(!a)return false;base(a,"tension_rope_v1",8);
    for(size_t i=0;i<8;++i) {a->nodes[i].authored_x_m=-0.65+0.15*(double)i;a->nodes[i].authored_y_m=1.6;
        a->nodes[i].fixed=i==0;if(i)link(a,i-1,i,0.19,CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION,0.0001);}
    return connected_mechanics_sim_dynamic_assembly_validate(a);
}
bool connected_mechanics_sim_seed_bending_strand(ConnectedMechanicsDynamicAssembly *a) {
    if(!a)return false;base(a,"bending_strand_v1",7);
    for(size_t i=0;i<7;++i) {
        a->nodes[i].authored_x_m=-0.65+0.18*(double)i;a->nodes[i].authored_y_m=1.35;
        a->nodes[i].fixed=i<2;
        if(i)link(a,i-1,i,0.18,CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE,0.00002);
        if(i>1) {size_t k=a->constraint_count++;ConnectedMechanicsDynamicConstraint *c=&a->constraints[k];
            snprintf(c->id,sizeof(c->id),"turn_%02zu",i);c->kind=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_ANGLE;
            c->family=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_BEND;c->node_a_index=(uint32_t)i-2;
            c->node_b_index=(uint32_t)i-1;c->node_c_index=(uint32_t)i;c->rest_angle_rad=0;
            c->angular_compliance_rad_per_nm=0.03;}
    }
    return connected_mechanics_sim_dynamic_assembly_validate(a);
}
bool connected_mechanics_sim_seed_soft_patch(ConnectedMechanicsDynamicAssembly *a) {
    if(!a)return false;base(a,"soft_patch_drop_v1",9);a->nodes[0].authored_y_m=1.2;
    a->particle_contact_radius_m=0.035;a->contact_iterations=8;
    a->static_collider_count=1;ConnectedMechanicsDynamicStaticCollider *floor=&a->static_colliders[0];
    snprintf(floor->id,sizeof(floor->id),"floor");floor->kind=CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_BOX;
    floor->center_y_m=-0.12;floor->half_width_m=2;floor->half_height_m=0.12;floor->friction=0.4;
    for(size_t i=0;i<8;++i) {double angle=6.283185307179586*(double)i/8;
        a->nodes[i+1].authored_x_m=0.32*cos(angle);a->nodes[i+1].authored_y_m=1.2+0.32*sin(angle);}
    for(size_t i=1;i<=8;++i) {size_t j=i==8?1:i+1;
        link(a,i,j,hypot(a->nodes[i].authored_x_m-a->nodes[j].authored_x_m,a->nodes[i].authored_y_m-a->nodes[j].authored_y_m),CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE,0.004);
        link(a,0,i,0.32,CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE,0.008);
        size_t k=a->constraint_count++;ConnectedMechanicsDynamicConstraint *c=&a->constraints[k];
        snprintf(c->id,sizeof(c->id),"area_%02zu",i);c->kind=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA;
        c->family=CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_AREA;c->node_a_index=0;c->node_b_index=(uint32_t)i;c->node_c_index=(uint32_t)j;
        c->rest_area_m2=0.5*(a->nodes[i].authored_x_m*(a->nodes[j].authored_y_m-1.2)-(a->nodes[i].authored_y_m-1.2)*a->nodes[j].authored_x_m);
        c->compliance_m_per_n=0.000001;
    }
    return connected_mechanics_sim_dynamic_assembly_validate(a);
}
