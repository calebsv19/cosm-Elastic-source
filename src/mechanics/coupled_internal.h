#ifndef CMS_COUPLED_INTERNAL_H
#define CMS_COUPLED_INTERNAL_H
#include "connected_mechanics_sim/mechanics/mechanics_coupled.h"
#define CI_DOF 56u
#define CI_ROWS 128u
#define CI_TERMS 128u
#define CI_CONTACT_TOL 1e-9
#define CI_WORK_LIMIT UINT64_C(2000000)
typedef CoreCollision2DVec2 CiV;
typedef struct CiTerm {
    double j[CI_DOF], value, compliance, damping;
    uint32_t kind, index, axis;
} CiTerm;
typedef struct CiRow {
    double j[CI_DOF], t[CI_DOF], bias, tangent_bias, mu, normal, tangent, geometric_residual;
    bool exact;
    uint32_t kind, index, axis;
    CmsCoupledContactRecord record;
} CiRow;
typedef struct CiSystem {
    size_t n, node[16][2], body[8][3], terms, rows, hard_count, hard[CI_DOF];
    CiV node_start[16], body_start[8];
    double body_angle_start[8];
    double mass[CI_DOF], q0[CI_DOF], v0[CI_DOF], force[CI_DOF], guess[CI_DOF], v[CI_DOF];
    double hessian[CI_DOF][CI_DOF], metric[CI_DOF][CI_DOF], unconstrained[CI_DOF][CI_DOF];
    CiTerm term[CI_TERMS];
    CiRow row[CI_ROWS];
    uint64_t work_limit;
    double h, elastic, gravity, damping, velocity_tolerance;
    CmsCoupledReport report;
} CiSystem;
bool ci_source_matches(const ConnectedMechanicsCompiledWorld *,
                       const ConnectedMechanicsMixedScene2D *);
bool ci_map(const ConnectedMechanicsCompiledWorld *, const ConnectedMechanicsMixedScene2D *,
            const ConnectedMechanicsWorldState *, const ConnectedMechanicsRigidWorldState *,
            CiSystem *);
bool ci_terms(const ConnectedMechanicsCompiledWorld *, const ConnectedMechanicsMixedScene2D *,
              const ConnectedMechanicsWorldState *, const ConnectedMechanicsRigidWorldState *,
              CiSystem *);
bool ci_contacts(const ConnectedMechanicsCompiledWorld *, const ConnectedMechanicsMixedScene2D *,
                 const ConnectedMechanicsWorldState *, const ConnectedMechanicsRigidWorldState *,
                 CiSystem *);
bool ci_solve(CiSystem *);
bool ci_body_reactions(const ConnectedMechanicsMixedScene2D *,
                       const ConnectedMechanicsRigidWorldState *, const CiSystem *,
                       CmsCoupledReport *);
bool ci_reactions(CiSystem *);
void ci_positions(const CiSystem *, const ConnectedMechanicsWorldState *,
                  const ConnectedMechanicsRigidWorldState *, ConnectedMechanicsWorldState *,
                  ConnectedMechanicsRigidWorldState *, const double *);
double ci_dot(const double *, const double *, size_t);
#endif
