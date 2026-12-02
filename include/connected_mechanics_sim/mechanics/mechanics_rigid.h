#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_RIGID_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_RIGID_H

#include <stdbool.h>
#include <stddef.h>

#include "core_rigid2d.h"
#include "connected_mechanics_sim/mechanics/mechanics_coupled_types.h"

#include "connected_mechanics_sim/mechanics/mechanics_types.h"

typedef enum ConnectedMechanicsRigidBodyMode {
    CONNECTED_MECHANICS_RIGID_BODY_STATIC = 1,
    CONNECTED_MECHANICS_RIGID_BODY_KINEMATIC = 2,
    CONNECTED_MECHANICS_RIGID_BODY_DYNAMIC = 3
} ConnectedMechanicsRigidBodyMode;

typedef enum ConnectedMechanicsRigidJointKind {
    CONNECTED_MECHANICS_RIGID_JOINT_HINGE = 1,
    CONNECTED_MECHANICS_RIGID_JOINT_SLIDER = 2,
    CONNECTED_MECHANICS_RIGID_JOINT_MOTOR = 3,
    CONNECTED_MECHANICS_RIGID_JOINT_ROPE = 4,
    CONNECTED_MECHANICS_RIGID_JOINT_PULLEY = 5
} ConnectedMechanicsRigidJointKind;

typedef struct ConnectedMechanicsRigidBodyDefinition {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    ConnectedMechanicsRigidBodyMode mode;
    CoreCollision2DShape shape;
    double position_x_m, position_y_m, angle_rad;
    double velocity_x_m_per_s, velocity_y_m_per_s, angular_velocity_radps;
    double mass_kg, force_x_n, force_y_n, torque_nm;
    double kinematic_velocity_x_m_per_s, kinematic_velocity_y_m_per_s, kinematic_angular_velocity_radps;
    CoreRigid2DMaterial material;
} ConnectedMechanicsRigidBodyDefinition;

typedef struct ConnectedMechanicsRigidJointDefinition {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    ConnectedMechanicsRigidJointKind kind;
    uint32_t body_a_index, body_b_index;
    double anchor_x_m, anchor_y_m;
    double axis_x, axis_y;
    double target_length_m;
    /* Radius of the ideal fixed pulley wheel. Zero preserves legacy point-axis projects. */
    double pulley_radius_m;
    double target_speed_radps;
    double lower_limit, upper_limit;
} ConnectedMechanicsRigidJointDefinition;

typedef struct ConnectedMechanicsRigidWorld {
    double gravity_x_m_per_s2, gravity_y_m_per_s2;
    uint32_t solver_iterations;
    ConnectedMechanicsRigidBodyDefinition bodies[CONNECTED_MECHANICS_RIGID_BODY_CAPACITY];
    ConnectedMechanicsRigidJointDefinition joints[CONNECTED_MECHANICS_RIGID_JOINT_CAPACITY];
    size_t body_count, joint_count;
} ConnectedMechanicsRigidWorld;

typedef struct ConnectedMechanicsMixedContactReadback {
    size_t point_contacts, edge_contacts, rigid_contacts;
    uint32_t microsteps;
    double maximum_penetration_m, normal_impulse_kg_mps;
    double kinetic_energy_j, momentum_x_kg_mps, momentum_y_kg_mps;
    double friction_impulse_kg_mps;
    size_t friction_contacts, sticking_contacts;
    size_t material_contacts;
    ConnectedMechanicsResolvedContactMaterial last_material;
    CmsCoupledReport coupled;

} ConnectedMechanicsMixedContactReadback;

typedef struct ConnectedMechanicsRigidWorldState {
    CoreRigid2DBody bodies[CONNECTED_MECHANICS_RIGID_BODY_CAPACITY];
    double joint_residual_m[CONNECTED_MECHANICS_RIGID_JOINT_CAPACITY];
    size_t contact_count;
    double maximum_joint_residual_m;
    bool initialized;
    ConnectedMechanicsMixedContactReadback mixed_contact;
} ConnectedMechanicsRigidWorldState;

typedef struct ConnectedMechanicsRigidWorldDiagnostics {
    bool finite;
    bool within_capacity;
    size_t body_count, joint_count, contact_count;
    double maximum_joint_residual_m;
} ConnectedMechanicsRigidWorldDiagnostics;

bool connected_mechanics_sim_rigid_world_validate(const ConnectedMechanicsRigidWorld *world);
bool connected_mechanics_sim_rigid_world_reset(const ConnectedMechanicsRigidWorld *world,
    ConnectedMechanicsRigidWorldState *state, ConnectedMechanicsRigidWorldDiagnostics *diagnostics);
bool connected_mechanics_sim_rigid_world_step(const ConnectedMechanicsRigidWorld *world,
    ConnectedMechanicsRigidWorldState *state, double dt_seconds,
    ConnectedMechanicsRigidWorldDiagnostics *diagnostics);
bool connected_mechanics_sim_rigid_seed_rotor_contact(ConnectedMechanicsRigidWorld *world);
bool connected_mechanics_sim_rigid_seed_pulley_counterweight(ConnectedMechanicsRigidWorld *world);
bool connected_mechanics_sim_rigid_run_proofs(void);
bool connected_mechanics_sim_rigid_authoring_apply_request(
    const ConnectedMechanicsRigidWorld *source, const char *request,
    ConnectedMechanicsRigidWorld *result);
/* K13 is intentionally a one-record transaction.  Version 1.1 carries a
 * complete replacement body or joint record; version 1.0 remains readable. */
bool connected_mechanics_sim_rigid_authoring_build_body_request(
    const ConnectedMechanicsRigidBodyDefinition *body, char *output,
    size_t output_capacity);
bool connected_mechanics_sim_rigid_authoring_build_joint_request(
    const ConnectedMechanicsRigidJointDefinition *joint, char *output,
    size_t output_capacity);

#endif
