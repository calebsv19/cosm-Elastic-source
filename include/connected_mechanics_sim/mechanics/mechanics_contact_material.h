#ifndef CONNECTED_MECHANICS_SIM_CONTACT_MATERIAL_H
#define CONNECTED_MECHANICS_SIM_CONTACT_MATERIAL_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
/* CMS authoring policy, not a new contact solver. Zero identity is unspecified.
 * Coefficients are dimensionless. A single Coulomb coefficient is supported;
 * this interface does not claim distinct static/kinetic friction. */
#define CONNECTED_MECHANICS_CONTACT_PAIR_CAPACITY 64u
typedef struct ConnectedMechanicsContactCoefficients {
    double friction; /* [0,10], matching current CMS contact inputs. */
    double restitution; /* [0,1]. */
} ConnectedMechanicsContactCoefficients;
typedef enum ConnectedMechanicsContactMaterialSource {
    CONNECTED_MECHANICS_CONTACT_COLLIDER_FALLBACK = 1,
    CONNECTED_MECHANICS_CONTACT_SCENE_FALLBACK = 2,
    CONNECTED_MECHANICS_CONTACT_PAIR_OVERRIDE = 3
} ConnectedMechanicsContactMaterialSource;
typedef struct ConnectedMechanicsContactPair {
    uint64_t surface_a, surface_b;
    ConnectedMechanicsContactCoefficients coefficients;
} ConnectedMechanicsContactPair;
typedef struct ConnectedMechanicsResolvedContactMaterial {
    uint32_t version;
    uint64_t surface_low, surface_high;
    ConnectedMechanicsContactCoefficients coefficients;
    ConnectedMechanicsContactMaterialSource source;
} ConnectedMechanicsResolvedContactMaterial;
/* Entire table is validated, including unused entries. Duplicate unordered
 * pairs are invalid. Fallback is required even when an override matches.
 * Failure leaves output untouched. Inputs need only remain live for this call.
 * Policy zero disables friction after resolution but preserves restitution and
 * coefficient-source provenance. Policy one enables the resolved coefficient. */
bool connected_mechanics_sim_contact_material_resolve(
    uint32_t version, uint64_t surface_a, uint64_t surface_b,
    const ConnectedMechanicsContactPair *pairs, size_t pair_count,
    ConnectedMechanicsContactCoefficients fallback,
    ConnectedMechanicsContactMaterialSource fallback_source,
    uint32_t friction_policy, ConnectedMechanicsResolvedContactMaterial *out);
#endif
