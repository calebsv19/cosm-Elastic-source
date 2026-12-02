#include "connected_mechanics_sim/mechanics/mechanics_material.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
void connected_mechanics_sim_material_default(ConnectedMechanicsElasticMaterial *m) {
    if (m == NULL) return;
    memset(m, 0, sizeof(*m)); m->version = 1u;
    m->stretch_compliance_m_per_n = 1e-4;
    m->shear_compliance_m_per_n = 1e-3;
    m->bend_compliance_m_per_n = 5e-2;
    m->velocity_retention_per_480 = 0.997;
    m->correction_damping = 0.15;
}
static bool bounded(double v, double lo, double hi) { return isfinite(v) && v >= lo && v <= hi; }
bool connected_mechanics_sim_material_validate(const ConnectedMechanicsElasticMaterial *m) {
    return m != NULL && m->version == 1u &&
        bounded(m->stretch_compliance_m_per_n, 0.0, 1.0) &&
        bounded(m->shear_compliance_m_per_n, 0.0, 1.0) &&
        bounded(m->bend_compliance_m_per_n, 0.0, 1.0) &&
        bounded(m->velocity_retention_per_480, 0.0, 1.0) &&
        bounded(m->correction_damping, 0.0, 1.0);
}
bool connected_mechanics_sim_rest_validate(const ConnectedMechanicsRestState *r) {
    return r != NULL && r->version == 1u &&
        (r->kind == CONNECTED_MECHANICS_REST_FLAT_GRID || r->kind == CONNECTED_MECHANICS_REST_RELAXED_CURTAIN) &&
        bounded(r->curtain_span_ratio, 0.7, 1.0);
}
bool connected_mechanics_sim_material_parse(const char *line, ConnectedMechanicsElasticMaterial *m) {
    ConnectedMechanicsElasticMaterial c = {0}; int n = 0;
    if (line == NULL || m == NULL || sscanf(line, "material,%u,%lf,%lf,%lf,%lf,%lf%n",
        &c.version, &c.stretch_compliance_m_per_n, &c.shear_compliance_m_per_n,
        &c.bend_compliance_m_per_n, &c.velocity_retention_per_480, &c.correction_damping, &n) != 6 ||
        line[n] != '\0' || !connected_mechanics_sim_material_validate(&c)) return false;
    *m = c; return true;
}
bool connected_mechanics_sim_rest_parse(const char *line, ConnectedMechanicsRestState *r) {
    ConnectedMechanicsRestState c = {0}; unsigned kind; int n = 0;
    if (line == NULL || r == NULL || sscanf(line, "rest,%u,%u,%lf%n", &c.version, &kind,
        &c.curtain_span_ratio, &n) != 3 || line[n] != '\0') return false;
    c.kind = (ConnectedMechanicsRestKind)kind;
    if (!connected_mechanics_sim_rest_validate(&c)) return false;
    *r = c; return true;
}
