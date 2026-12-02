#include "connected_mechanics_sim/mechanics/mechanics_rigid_presentation.h"

#include <stdio.h>
#include <string.h>

bool connected_mechanics_sim_rigid_sync_visual_proxy(
    const char *fixture_id,
    const ConnectedMechanicsRigidWorld *world,
    const ConnectedMechanicsRigidWorldState *state,
    ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsDynamicRuntime *runtime) {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    size_t index;
    if (fixture_id == NULL || world == NULL || state == NULL || assembly == NULL ||
        runtime == NULL || !state->initialized || world->body_count >
        CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY) return false;
    if (snprintf(id, sizeof(id), "%s", fixture_id) < 0) return false;
    memset(assembly, 0, sizeof(*assembly));
    memset(runtime, 0, sizeof(*runtime));
    if (snprintf(assembly->fixture_id, sizeof(assembly->fixture_id), "%s", id) < 0) return false;
    assembly->node_count = world->body_count;
    for (index = 0u; index < world->body_count; ++index) {
        const ConnectedMechanicsRigidBodyDefinition *body = &world->bodies[index];
        ConnectedMechanicsDynamicNode *node = &assembly->nodes[index];
        (void)snprintf(node->id, sizeof(node->id), "%s", body->id);
        node->authored_x_m = body->position_x_m;
        node->authored_y_m = body->position_y_m;
        /* The dynamic visual shell requires a positive authored mass even for
         * a fixed node. This value is presentation-only: rigid body mode and
         * mass remain authoritative in the rigid world. */
        node->mass_kg = body->mass_kg > 0.0 ? body->mass_kg : 1.0;
        node->fixed = body->mode == CONNECTED_MECHANICS_RIGID_BODY_STATIC;
        runtime->nodes[index].position_x_m = state->bodies[index].position_m.x;
        runtime->nodes[index].position_y_m = state->bodies[index].position_m.y;
        runtime->nodes[index].velocity_x_m_per_s = state->bodies[index].velocity_mps.x;
        runtime->nodes[index].velocity_y_m_per_s = state->bodies[index].velocity_mps.y;
    }
    runtime->measurements.contact_count = state->contact_count;
    runtime->measurements.peak_contact_count = state->contact_count;
    runtime->measurements.maximum_extension_m = state->maximum_joint_residual_m;
    runtime->code = CONNECTED_MECHANICS_DYNAMIC_OK;
    (void)snprintf(runtime->message, sizeof(runtime->message), "%s", "rigid visual proxy");
    runtime->initialized = true;
    return true;
}
