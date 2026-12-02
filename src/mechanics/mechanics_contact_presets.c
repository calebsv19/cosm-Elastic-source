#include "connected_mechanics_sim/mechanics/mechanics_mixed_contact.h"
#include "connected_mechanics_sim/mechanics/mechanics_deformable.h"
#include <stdio.h>
#include <string.h>
static void rename_assembly(ConnectedMechanicsDynamicAssembly *a,const char *id) {snprintf(a->fixture_id,sizeof(a->fixture_id),"%s",id);}
bool connected_mechanics_sim_seed_contact_patch(ConnectedMechanicsDynamicAssembly *a) {
    if(!connected_mechanics_sim_seed_soft_patch(a))return false;
    rename_assembly(a,"mixed_circle_patch_v1");a->nodes[3].fixed=true;a->nodes[4].fixed=true;
    a->linear_damping_n_s_per_m=.04;a->static_colliders[0].friction=0;return true;
}
bool connected_mechanics_sim_seed_contact_circle(ConnectedMechanicsRigidWorld *w) {
    if(!connected_mechanics_sim_seed_coupled_body(w))return false;
    w->gravity_y_m_per_s2=0;w->bodies[0].shape=core_collision2d_shape_circle(.18);
    w->bodies[0].position_x_m=-1;w->bodies[0].position_y_m=1.16;w->bodies[0].velocity_x_m_per_s=1.5;
    return true;
}
bool connected_mechanics_sim_seed_contact_drop(ConnectedMechanicsDynamicAssembly *a) {
    if(!connected_mechanics_sim_seed_soft_patch(a))return false;
    rename_assembly(a,"mixed_patch_box_v1");a->static_colliders[0].friction=0;
    for(size_t i=0;i<a->node_count;++i)a->nodes[i].authored_x_m+=.07;
    return true;
}
bool connected_mechanics_sim_seed_contact_box(ConnectedMechanicsRigidWorld *w) {
    if(!connected_mechanics_sim_seed_coupled_body(w))return false;
    w->bodies[0].shape=core_collision2d_shape_box(.42,.12);w->bodies[0].position_x_m=0;w->bodies[0].position_y_m=.3;
    w->bodies[0].mass_kg=.6;w->gravity_y_m_per_s2=-9.81;return true;
}
bool connected_mechanics_sim_seed_contact_rope(ConnectedMechanicsDynamicAssembly *a) {
    if(!connected_mechanics_sim_seed_coupled_rope(a))return false;
    rename_assembly(a,"mixed_rope_floor_v1");a->particle_contact_radius_m=.025;a->contact_iterations=4;
    for(size_t i=0;i<a->node_count;++i)a->nodes[i].authored_y_m=1.7-.15*(double)i;
    return true;
}
bool connected_mechanics_sim_seed_contact_load_floor(ConnectedMechanicsRigidWorld *w) {
    if(!connected_mechanics_sim_seed_coupled_body(w))return false;
    w->gravity_y_m_per_s2=-9.81;w->bodies[0].position_y_m=.57;
    w->body_count=2;ConnectedMechanicsRigidBodyDefinition *b=&w->bodies[1];
    snprintf(b->id,sizeof(b->id),"floor");b->mode=CONNECTED_MECHANICS_RIGID_BODY_STATIC;
    b->shape=core_collision2d_shape_box(1.2,.1);b->position_y_m=.1;return true;
}
bool connected_mechanics_sim_seed_edge_rope(ConnectedMechanicsDynamicAssembly *a) {
    if(!connected_mechanics_sim_seed_tension_rope(a))return false;
    rename_assembly(a,"mixed_edge_rope_v1");a->particle_contact_radius_m=.025;a->contact_iterations=4;
    for(size_t i=0;i<a->node_count;++i){a->nodes[i].authored_x_m=-.665+.19*(double)i;a->nodes[i].authored_y_m=1.4;}
    a->nodes[7].fixed=true;return true;
}
bool connected_mechanics_sim_seed_edge_circle(ConnectedMechanicsRigidWorld *w) {
    if(!connected_mechanics_sim_seed_coupled_body(w))return false;
    w->gravity_y_m_per_s2=-9.81;w->bodies[0].shape=core_collision2d_shape_circle(.045);
    w->bodies[0].position_x_m=0;w->bodies[0].position_y_m=1.8;w->bodies[0].mass_kg=.05;return true;
}
bool connected_mechanics_sim_seed_edge_patch(ConnectedMechanicsDynamicAssembly *a) {
    if(!connected_mechanics_sim_seed_contact_drop(a))return false;
    rename_assembly(a,"mixed_edge_patch_v1");return true;
}
bool connected_mechanics_sim_coupling_configure_preset(ConnectedMechanicsMixedScene2D *s) {
    if(!s)return false;
    const char *id=s->derived_from_preset_id;
    if(strcmp(id,"rope_rigid_load_v1")==0){connected_mechanics_sim_coupling_seed_attachment(s);return true;}
    if(strcmp(id,"mixed_rope_floor_v1")==0)connected_mechanics_sim_coupling_seed_attachment(s);
    else if(strcmp(id,"mixed_circle_patch_v1") && strcmp(id,"mixed_patch_box_v1") &&
        strcmp(id,"mixed_edge_rope_v1") && strcmp(id,"mixed_edge_patch_v1"))return false;
    s->version=3;s->contact_mode=1;
    if(strcmp(id,"mixed_edge_rope_v1")==0) {
        s->contact_mode=2;s->boundary_edge_count=7;
        for(uint32_t i=0;i<7;++i){s->boundary_edges[i][0]=i;s->boundary_edges[i][1]=i+1;}
    }
    if(strcmp(id,"mixed_edge_patch_v1")==0) {
        s->contact_mode=2;s->boundary_edge_count=8;
        for(uint32_t i=0;i<8;++i){s->boundary_edges[i][0]=i+1;s->boundary_edges[i][1]=(i+1)%8+1;}
    }
    return connected_mechanics_sim_mixed_scene2d_validate(s);
}
