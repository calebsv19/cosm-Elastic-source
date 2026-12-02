#include "connected_mechanics_sim/mechanics/mechanics_contact_binding.h"
static bool ids_valid(const uint64_t *ids,size_t capacity,size_t used,uint32_t version) {
    for(size_t i=0;i<capacity;++i)if((!version || i>=used) && ids[i])return false;
    return true;
}
bool connected_mechanics_sim_contact_bindings_validate(const ConnectedMechanicsContactBindings *b,
    size_t nodes,size_t colliders,size_t kinematic) {
    if(!b || b->version>1 || nodes>CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY ||
       colliders>CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY ||
       kinematic>CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY ||
       b->pair_count>CONNECTED_MECHANICS_CONTACT_PAIR_CAPACITY || (!b->version && b->pair_count))return false;
    if(!ids_valid(b->nodes,CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY,nodes,b->version) ||
       !ids_valid(b->static_colliders,CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY,colliders,b->version) ||
       !ids_valid(b->kinematic_bodies,CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY,kinematic,b->version))return false;
    for(size_t i=b->pair_count;i<CONNECTED_MECHANICS_CONTACT_PAIR_CAPACITY;++i)
        if(b->pairs[i].surface_a || b->pairs[i].surface_b || b->pairs[i].coefficients.friction!=0 ||
           b->pairs[i].coefficients.restitution!=0)return false;
    ConnectedMechanicsResolvedContactMaterial result;
    return connected_mechanics_sim_contact_material_resolve(1,0,0,b->pairs,b->pair_count,
        (ConnectedMechanicsContactCoefficients){0,0},CONNECTED_MECHANICS_CONTACT_COLLIDER_FALLBACK,1,&result);
}
bool connected_mechanics_sim_contact_bindings_equal(const ConnectedMechanicsContactBindings *a,
    const ConnectedMechanicsContactBindings *b) {
    if(!a || !b || a->version!=b->version || a->pair_count!=b->pair_count ||
       a->pair_count>CONNECTED_MECHANICS_CONTACT_PAIR_CAPACITY)return false;
    for(size_t i=0;i<CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY;++i)if(a->nodes[i]!=b->nodes[i])return false;
    for(size_t i=0;i<CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY;++i)if(a->static_colliders[i]!=b->static_colliders[i])return false;
    for(size_t i=0;i<CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY;++i)if(a->kinematic_bodies[i]!=b->kinematic_bodies[i])return false;
    for(size_t i=0;i<a->pair_count;++i) {
        const ConnectedMechanicsContactPair *x=&a->pairs[i],*y=&b->pairs[i];
        if(x->surface_a!=y->surface_a || x->surface_b!=y->surface_b ||
           x->coefficients.friction!=y->coefficients.friction || x->coefficients.restitution!=y->coefficients.restitution)return false;
    }
    return true;
}
