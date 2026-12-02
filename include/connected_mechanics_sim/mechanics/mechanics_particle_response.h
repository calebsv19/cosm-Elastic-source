#ifndef CONNECTED_MECHANICS_SIM_PARTICLE_RESPONSE_H
#define CONNECTED_MECHANICS_SIM_PARTICLE_RESPONSE_H
#include "core_rigid2d.h"
#include <stdint.h>
#include "connected_mechanics_sim/mechanics/mechanics_contact_material.h"
/* Particle proxies have translation only. Policy 0 retains the legacy normal
 * response; policy 1 uses the shared Coulomb solver with rotation locked. */
bool connected_mechanics_sim_particle_response(uint32_t policy,CoreRigid2DBody *a,
    CoreRigid2DBody *b,const CoreCollision2DManifold *manifold,
    CoreRigid2DSolverConfig config,double dt,CoreRigid2DSolverResult *result);
/* Additive material-aware adapter. Fallback coefficients come from config;
 * config.enable_friction and policy both gate friction. On failure, bodies,
 * response and resolved readback remain untouched. Distinct output objects
 * and distinct bodies are required. No identities or table pointers are stored. */
bool connected_mechanics_sim_particle_response_material(
    uint32_t policy, uint64_t surface_a, uint64_t surface_b,
    const ConnectedMechanicsContactPair *pairs, size_t pair_count,
    ConnectedMechanicsContactMaterialSource fallback_source,
    CoreRigid2DBody *a, CoreRigid2DBody *b,
    const CoreCollision2DManifold *manifold, CoreRigid2DSolverConfig config,
    double dt, CoreRigid2DSolverResult *result,
    ConnectedMechanicsResolvedContactMaterial *resolved);
#endif
