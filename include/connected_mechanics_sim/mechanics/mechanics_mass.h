#ifndef CMS_MECHANICS_MASS_H
#define CMS_MECHANICS_MASS_H
#include "connected_mechanics_sim/mechanics/mechanics_types.h"
typedef struct ConnectedMechanicsMassReadback {
    double total_kg, minimum_kg, maximum_kg;
    double drag_rate_min_per_s, drag_rate_max_per_s;
    bool equal_points, rest_area, area_supported;
} ConnectedMechanicsMassReadback;
/* Mass includes fixed and pinned material vertices. Rest-area weights use rest
 * triangles, never the current deformed pose. No persistent policy is inferred. */
bool connected_mechanics_sim_mass_measure(const ConnectedMechanicsDynamicAssembly *, ConnectedMechanicsMassReadback *);
bool connected_mechanics_sim_mass_scale(const ConnectedMechanicsDynamicAssembly *, double total_kg, ConnectedMechanicsDynamicAssembly *);
bool connected_mechanics_sim_mass_distribute(const ConnectedMechanicsDynamicAssembly *, bool rest_area, ConnectedMechanicsDynamicAssembly *);
#endif
