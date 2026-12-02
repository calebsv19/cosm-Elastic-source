#ifndef CONNECTED_MECHANICS_RIGID_MATERIAL_RESPONSE_H
#define CONNECTED_MECHANICS_RIGID_MATERIAL_RESPONSE_H
#include "core_rigid2d.h"
#include "connected_mechanics_sim/mechanics/mechanics_coulomb_response.h"
#include "connected_mechanics_sim/mechanics/mechanics_contact_material.h"
/* Single frozen contact at a common world point; normal points A to B.
 * Velocity-only coupled response, no integration or penetration correction.
 * Inelastic only. Both bodies and outputs publish atomically on success.
 * Locked rotation is honored; caller owns geometry and multi-contact ordering. */
bool connected_mechanics_sim_rigid_material_response(CoreRigid2DBody *a,CoreRigid2DBody *b,
    CoreCollision2DVec2 point,CoreCollision2DVec2 normal,uint64_t surface_a,uint64_t surface_b,
    const ConnectedMechanicsContactPair *pairs,size_t count,ConnectedMechanicsContactCoefficients fallback,
    ConnectedMechanicsCoulombResponse *response,ConnectedMechanicsResolvedContactMaterial *material);
#endif
