#ifndef CONNECTED_MECHANICS_COULOMB_RESPONSE_H
#define CONNECTED_MECHANICS_COULOMB_RESPONSE_H
#include <stdbool.h>
typedef struct ConnectedMechanicsCoulombResponse {
    double normal_impulse, tangent_impulse;
    bool applied, sliding;
} ConnectedMechanicsCoulombResponse;
/* Frozen inelastic contact. K maps impulses to relative normal/tangent speed.
 * Coefficients have units inverse kg, speeds m/s, impulses kg m/s.
 * Prescribed/separating contacts return zero. Invalid input leaves out intact. */
bool connected_mechanics_sim_coulomb_response(double knn,double ktt,double knt,
    double vn,double vt,double friction,ConnectedMechanicsCoulombResponse *out);
#endif
