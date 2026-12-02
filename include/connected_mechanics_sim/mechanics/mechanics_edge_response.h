#ifndef CONNECTED_MECHANICS_EDGE_RESPONSE_H
#define CONNECTED_MECHANICS_EDGE_RESPONSE_H
#include "core_collision2d.h"
#include <stdbool.h>

/* Frozen contact geometry for a finite-thickness two-node edge. The surface
 * offset rotates with the edge, but does not stretch with its length. Normal
 * points from the edge toward the rigid body; t is the centreline coordinate.
 * Zero inverse mass/inertia denotes a prescribed degree of freedom. */
typedef struct ConnectedMechanicsEdgeContactInput {
    CoreCollision2DVec2 position[2], velocity[2];
    double inverse_mass[2], t;
    CoreCollision2DVec2 point, normal;
    CoreCollision2DVec2 body_position, body_velocity;
    double body_omega, body_inverse_mass, body_inverse_inertia;
    double friction;
} ConnectedMechanicsEdgeContactInput;

typedef struct ConnectedMechanicsEdgeContactResponse {
    CoreCollision2DVec2 impulse_on_edge, endpoint_impulse[2];
    CoreCollision2DVec2 endpoint_delta_velocity[2], body_delta_velocity;
    double body_angular_impulse, body_delta_omega;
    double normal_impulse, tangent_impulse;
    bool applied, sliding;
} ConnectedMechanicsEdgeContactResponse;

/* Inelastic Coulomb impact, coupled normal/tangent effective mass. Pure velocity
 * response: no geometry query, integration or penetration/creep correction.
 * Separating contacts and wholly prescribed systems return a zero response.
 * Invalid/degenerate geometry or numerical overflow leaves output untouched. */
bool connected_mechanics_sim_edge_contact_response(
    const ConnectedMechanicsEdgeContactInput *, ConnectedMechanicsEdgeContactResponse *);
/* Two-feature sticking candidate. False means no admissible full-stick
 * solution; output stays untouched and the caller may solve sliding contacts. */
bool connected_mechanics_sim_edge_stick_pair(const ConnectedMechanicsEdgeContactInput [2], ConnectedMechanicsEdgeContactResponse [2]);
#endif
