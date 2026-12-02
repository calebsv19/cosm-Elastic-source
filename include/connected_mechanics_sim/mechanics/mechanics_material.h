#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_MATERIAL_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_MATERIAL_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
/* B1: discrete-link material, not a continuum material or solver-work profile.
 * Retention is defined per 1/480 second. Both extension and compression resist.
 * Rest geometry is explicit; scene names carry no semantics in source v3. */
typedef enum ConnectedMechanicsRestKind {
    CONNECTED_MECHANICS_REST_FLAT_GRID = 1,
    CONNECTED_MECHANICS_REST_RELAXED_CURTAIN = 2
} ConnectedMechanicsRestKind;
typedef struct ConnectedMechanicsElasticMaterial {
    uint32_t version;
    double stretch_compliance_m_per_n;
    double shear_compliance_m_per_n;
    double bend_compliance_m_per_n;
    double velocity_retention_per_480;
    double correction_damping;
} ConnectedMechanicsElasticMaterial;
typedef struct ConnectedMechanicsRestState {
    uint32_t version;
    ConnectedMechanicsRestKind kind;
    double curtain_span_ratio;
} ConnectedMechanicsRestState;
void connected_mechanics_sim_material_default(ConnectedMechanicsElasticMaterial *material);
bool connected_mechanics_sim_material_validate(const ConnectedMechanicsElasticMaterial *material);
bool connected_mechanics_sim_rest_validate(const ConnectedMechanicsRestState *rest);
bool connected_mechanics_sim_material_parse(const char *line, ConnectedMechanicsElasticMaterial *material);
bool connected_mechanics_sim_rest_parse(const char *line, ConnectedMechanicsRestState *rest);
#endif
