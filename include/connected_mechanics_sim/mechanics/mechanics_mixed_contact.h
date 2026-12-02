#ifndef CONNECTED_MECHANICS_MIXED_CONTACT_H
#define CONNECTED_MECHANICS_MIXED_CONTACT_H
#include "connected_mechanics_sim/mechanics/mechanics_coupling.h"
double connected_mechanics_sim_mixed_contact_required_microsteps(const ConnectedMechanicsMixedScene2D *,const ConnectedMechanicsCompiledWorld *,const ConnectedMechanicsWorldState *,const ConnectedMechanicsRigidWorldState *,double);
bool connected_mechanics_sim_mixed_contact_step(const ConnectedMechanicsMixedScene2D *,const ConnectedMechanicsCompiledWorld *,ConnectedMechanicsWorldState *,ConnectedMechanicsWorldScratch *,ConnectedMechanicsDynamicRuntime *,ConnectedMechanicsRigidWorldState *,double);
/* Internal v4 adapter; caller provides validated indices and transactional state. */
bool connected_mechanics_sim_mixed_edge_contact(const ConnectedMechanicsCompiledWorld *,ConnectedMechanicsWorldState *,CoreRigid2DBody *,size_t,size_t,double,double,ConnectedMechanicsMixedContactReadback *);
/* A capsule boundary against a circle or oriented box. Normal points toward rigid. */
bool connected_mechanics_sim_boundary_contact(CoreCollision2DVec2,CoreCollision2DVec2,double,const CoreRigid2DBody *,double *,CoreCollision2DManifold *);
bool connected_mechanics_sim_seed_contact_patch(ConnectedMechanicsDynamicAssembly *);
bool connected_mechanics_sim_seed_contact_circle(ConnectedMechanicsRigidWorld *);
bool connected_mechanics_sim_seed_contact_drop(ConnectedMechanicsDynamicAssembly *);
bool connected_mechanics_sim_seed_contact_box(ConnectedMechanicsRigidWorld *);
bool connected_mechanics_sim_seed_contact_rope(ConnectedMechanicsDynamicAssembly *);
bool connected_mechanics_sim_seed_contact_load_floor(ConnectedMechanicsRigidWorld *);
bool connected_mechanics_sim_seed_edge_rope(ConnectedMechanicsDynamicAssembly *);
bool connected_mechanics_sim_seed_edge_circle(ConnectedMechanicsRigidWorld *);
bool connected_mechanics_sim_seed_edge_patch(ConnectedMechanicsDynamicAssembly *);
/* Additive mode-3 edge material adapter. Caller supplies the edge and opposing
 * surface identities; per-edge identity must already be unambiguous.
 * Current mixed edge response is inelastic: nonzero resolved restitution fails.
 * State, body, contact readback and material output publish together on success.
 * This is not yet a mixed-scene persistence or full-world policy entry point. */
bool connected_mechanics_sim_mixed_edge_contact_material(
    const ConnectedMechanicsCompiledWorld *,ConnectedMechanicsWorldState *,CoreRigid2DBody *,
    size_t,size_t,uint64_t,uint64_t,const ConnectedMechanicsContactPair *,size_t,
    ConnectedMechanicsContactCoefficients,double,ConnectedMechanicsMixedContactReadback *,
    ConnectedMechanicsResolvedContactMaterial *);
/* Versioned source-binding validation, including the all-zero legacy extent. */
bool connected_mechanics_sim_mixed_material_validate(const ConnectedMechanicsMixedScene2D *);
#endif
