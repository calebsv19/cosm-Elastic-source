#include "connected_mechanics_sim/mechanics/mechanics_mixed_contact.h"
#include <math.h>
#include "connected_mechanics_sim/mechanics/mechanics_contact_binding.h"
bool connected_mechanics_sim_mixed_edge_contact_material(
    const ConnectedMechanicsCompiledWorld *w,ConnectedMechanicsWorldState *state,CoreRigid2DBody *body,
    size_t a,size_t b,uint64_t edge_surface,uint64_t body_surface,
    const ConnectedMechanicsContactPair *pairs,size_t count,ConnectedMechanicsContactCoefficients fallback,
    double dt,ConnectedMechanicsMixedContactReadback *readback,ConnectedMechanicsResolvedContactMaterial *resolved) {
    if(!w || !state || !body || !readback || !resolved || !w->compiled || !state->initialized ||
       w->particle_count>CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY || a>=w->particle_count ||
       b>=w->particle_count || a==b || w->constraint_count>CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY ||
       !isfinite(w->particle_contact_radius_m) || w->particle_contact_radius_m<=0 ||
       !isfinite(dt) || dt<0 || !core_rigid2d_body_validate(body))return false;
    ConnectedMechanicsResolvedContactMaterial material;
    if(!connected_mechanics_sim_contact_material_resolve(1,edge_surface,body_surface,pairs,count,fallback,
        CONNECTED_MECHANICS_CONTACT_SCENE_FALLBACK,1,&material) || material.coefficients.restitution!=0)return false;
    ConnectedMechanicsWorldState candidate=*state;CoreRigid2DBody rigid=*body;
    ConnectedMechanicsMixedContactReadback result=*readback;
    if(!connected_mechanics_sim_mixed_edge_contact(w,&candidate,&rigid,a,b,material.coefficients.friction,dt,&result))return false;
    *state=candidate;*body=rigid;*readback=result;*resolved=material;return true;
}

/* Boundary-only v5 avoids treating interior mesh samples as exposed surfaces. */
bool connected_mechanics_sim_mixed_material_validate(const ConnectedMechanicsMixedScene2D *scene) {
    if(!scene || scene->boundary_edge_count>24 || scene->rigid.body_count>CONNECTED_MECHANICS_RIGID_BODY_CAPACITY)return false;
    const ConnectedMechanicsContactBindings *b=&scene->contact_materials;
    if(!connected_mechanics_sim_contact_bindings_validate(b,scene->deformable.particle_count,
       scene->deformable.collider_count,0))return false;
    if(scene->version<5 && b->version)return false;
    for(size_t i=0;i<CONNECTED_MECHANICS_RIGID_BODY_CAPACITY;++i)
        if((scene->version<5 || i>=scene->rigid.body_count) && scene->rigid_surface_ids[i])return false;
    if(scene->version<5)return true;
    if(scene->version==6 && !b->version){
        for(size_t i=0;i<CONNECTED_MECHANICS_RIGID_BODY_CAPACITY;++i)if(scene->rigid_surface_ids[i])return false;
        return scene->edge_friction<=10;
    }
    if((scene->version!=5 && scene->version!=6) || b->version!=1 || scene->contact_mode!=3 || scene->edge_friction>10)return false;
    for(size_t i=0;i<b->pair_count;++i)if(b->pairs[i].coefficients.restitution!=0)return false;
    bool boundary[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY]={false};
    for(size_t i=0;i<scene->boundary_edge_count;++i){
        size_t a=scene->boundary_edges[i][0],c=scene->boundary_edges[i][1];
        if(a>=scene->deformable.particle_count || c>=scene->deformable.particle_count || b->nodes[a]!=b->nodes[c])return false;
        boundary[a]=true;boundary[c]=true;
    }
    for(size_t i=0;i<scene->deformable.particle_count;++i)if(!boundary[i] && b->nodes[i])return false;
    return true;
}
