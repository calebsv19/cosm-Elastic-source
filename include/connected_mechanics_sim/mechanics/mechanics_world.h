#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_WORLD_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_WORLD_H

#include "connected_mechanics_sim/mechanics/mechanics_types.h"

typedef enum ConnectedMechanicsWorldConnectionKind {
    CONNECTED_MECHANICS_WORLD_CONNECTION_SPRING_DAMPER = 1
} ConnectedMechanicsWorldConnectionKind;

typedef enum ConnectedMechanicsWorldConstraintKind {
    CONNECTED_MECHANICS_WORLD_CONSTRAINT_PIN_ATTACHMENT = 1,
    CONNECTED_MECHANICS_WORLD_CONSTRAINT_DISTANCE = 2,
    CONNECTED_MECHANICS_WORLD_CONSTRAINT_AREA = 3,
    CONNECTED_MECHANICS_WORLD_CONSTRAINT_TENSION = 4,
    CONNECTED_MECHANICS_WORLD_CONSTRAINT_ANGLE = 5
} ConnectedMechanicsWorldConstraintKind;

typedef enum ConnectedMechanicsWorldCode {
    CONNECTED_MECHANICS_WORLD_OK = 0,
    CONNECTED_MECHANICS_WORLD_INVALID_ARGUMENT = 1,
    CONNECTED_MECHANICS_WORLD_CAPACITY_EXCEEDED = 2,
    CONNECTED_MECHANICS_WORLD_INVALID_ASSEMBLY = 3,
    CONNECTED_MECHANICS_WORLD_INVALID_PASS_ORDER = 4,
    CONNECTED_MECHANICS_WORLD_NUMERIC_FAILURE = 5
} ConnectedMechanicsWorldCode;

typedef enum ConnectedMechanicsWorldPassStage {
    CONNECTED_MECHANICS_WORLD_PASS_EMPTY = 0,
    CONNECTED_MECHANICS_WORLD_PASS_FORCES_ACCUMULATED = 1,
    CONNECTED_MECHANICS_WORLD_PASS_CONNECTIONS_EVALUATED = 2,
    CONNECTED_MECHANICS_WORLD_PASS_INTEGRATED = 3,
    CONNECTED_MECHANICS_WORLD_PASS_CONTACTS_RESOLVED = 4,
    CONNECTED_MECHANICS_WORLD_PASS_MEASURED = 5,
    CONNECTED_MECHANICS_WORLD_PASS_PUBLISHED = 6
} ConnectedMechanicsWorldPassStage;

typedef struct ConnectedMechanicsWorldCapacityDiagnostics {
    size_t particle_count;
    size_t particle_capacity;
    size_t connection_count;
    size_t connection_capacity;
    size_t force_slot_count;
    size_t force_slot_capacity;
    size_t constraint_count;
    size_t constraint_capacity;
    size_t static_collider_count;
    size_t static_collider_capacity;
    size_t self_contact_pair_capacity;
    bool within_capacity;
} ConnectedMechanicsWorldCapacityDiagnostics;

typedef struct ConnectedMechanicsWorldDiagnostics {
    ConnectedMechanicsWorldCode code;
    ConnectedMechanicsWorldCapacityDiagnostics capacity;
    char entity_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char message[128];
} ConnectedMechanicsWorldDiagnostics;

typedef struct ConnectedMechanicsWorldParticle {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    double authored_x_m;
    double authored_y_m;
    double mass_kg;
    double external_force_x_n;
    double external_force_y_n;
    bool fixed;
} ConnectedMechanicsWorldParticle;

typedef struct ConnectedMechanicsWorldConnection {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    ConnectedMechanicsWorldConnectionKind kind;
    uint32_t particle_a_index;
    uint32_t particle_b_index;
    double rest_length_m;
    double stiffness_n_per_m;
    double damping_n_s_per_m;
    double extension_limit_m;
} ConnectedMechanicsWorldConnection;

typedef struct ConnectedMechanicsWorldConstraint {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    ConnectedMechanicsWorldConstraintKind kind;
    ConnectedMechanicsDynamicConstraintFamily family;
    uint32_t particle_a_index;
    uint32_t particle_b_index;
    uint32_t particle_c_index;
    double target_x_m;
    double target_y_m;
    double rest_length_m;
    /* Kind-discriminated rest value; unchanged storage preserves legacy identity. */
    union { double rest_area_m2; double rest_angle_rad; };
    union { double compliance_m_per_n; double angular_compliance_rad_per_nm; };
} ConnectedMechanicsWorldConstraint;

typedef struct ConnectedMechanicsWorldConstraintState {
    double lambda;
    /* Pin constraints have independent Cartesian multipliers. Other kinds
     * use lambda only; this runtime state is not authored project data. */
    double pin_lambda_y;
    double residual_m;
    bool solved;
} ConnectedMechanicsWorldConstraintState;

typedef struct ConnectedMechanicsWorldConstraintDiagnostics {
    uint32_t requested_iterations;
    uint32_t executed_iterations;
    double maximum_residual_m;
    double mean_residual_m;
    size_t solved_count;
    size_t rejected_count;
    struct {
        size_t constraint_count;
        size_t solved_count;
        double maximum_residual;
    } families[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_COUNT];
} ConnectedMechanicsWorldConstraintDiagnostics;

typedef struct ConnectedMechanicsWorldContactDiagnostics {
    bool material_resolved;
    ConnectedMechanicsResolvedContactMaterial material; /* Last material-aware response this pass. */
    size_t candidate_count;
    size_t protected_candidate_count;
    size_t broadphase_pair_count;
    size_t self_candidate_count;
    size_t self_excluded_pair_count;
    size_t self_contact_count;
    size_t contact_count;
    size_t impulse_count;
    size_t correction_count;
    size_t kinematic_block_count;
    double maximum_penetration_m;
    double maximum_impulse_kg_mps;
    char collider_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
} ConnectedMechanicsWorldContactDiagnostics;

typedef struct ConnectedMechanicsCompiledWorld {
    char source_fixture_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    double gravity_x_m_per_s2;
    double gravity_y_m_per_s2;
    double linear_damping_n_s_per_m;
    double mass_decay_per_s; /* Additional force -mass * rate * velocity; default zero. */
    double wind_amplitude_n;
    double wind_frequency_rad_per_s;
    ConnectedMechanicsWorldParticle particles[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY];
    ConnectedMechanicsWorldConnection connections[CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY];
    ConnectedMechanicsWorldConstraint constraints[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY];
    ConnectedMechanicsDynamicStaticCollider static_colliders[CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY];
    ConnectedMechanicsDynamicKinematicBody kinematic_bodies[CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY];
    size_t particle_count;
    size_t connection_count;
    size_t constraint_count;
    size_t static_collider_count;
    size_t kinematic_body_count;
    double particle_contact_radius_m;
    uint32_t constraint_iterations;
    uint32_t momentum_policy;
    uint32_t friction_policy; /* 0 legacy normal-only; 1 particle Coulomb response. */
    ConnectedMechanicsContactBindings contact_materials;
    uint32_t contact_iterations;
    bool self_contact_enabled;
    bool compiled;
} ConnectedMechanicsCompiledWorld;

typedef struct ConnectedMechanicsWorldState {
    ConnectedMechanicsRuntimeNodeState particles[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY];
    ConnectedMechanicsRuntimeKinematicBodyState kinematic_bodies[CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY];
    bool kinematic_body_blocked[CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY];
    ConnectedMechanicsRuntimeConstraintState connections[CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY];
    ConnectedMechanicsWorldConstraintState constraints[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY];
    ConnectedMechanicsWorldConstraintDiagnostics constraint_diagnostics;
    ConnectedMechanicsWorldContactDiagnostics contact_diagnostics;
    ConnectedMechanicsRuntimeMeasurementState measurements;
    double trail_x_m[CONNECTED_MECHANICS_DYNAMIC_TRAIL_CAPACITY];
    double trail_y_m[CONNECTED_MECHANICS_DYNAMIC_TRAIL_CAPACITY];
    size_t trail_count;
    bool initialized;
} ConnectedMechanicsWorldState;

typedef struct ConnectedMechanicsWorldScratch {
    double force_x_n[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY];
    double force_y_n[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY];
    double dt_seconds;
    double kinematic_previous_x_m[CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY];
    double kinematic_previous_y_m[CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY];
    uint32_t self_contact_pair_a[CONNECTED_MECHANICS_DYNAMIC_SELF_CONTACT_PAIR_CAPACITY];
    uint32_t self_contact_pair_b[CONNECTED_MECHANICS_DYNAMIC_SELF_CONTACT_PAIR_CAPACITY];
    size_t self_contact_pair_count;
    ConnectedMechanicsWorldPassStage stage;
} ConnectedMechanicsWorldScratch;

bool connected_mechanics_sim_world_compile(
    const ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldDiagnostics *diagnostics);
bool connected_mechanics_sim_world_matches_assembly(
    const ConnectedMechanicsCompiledWorld *world,
    const ConnectedMechanicsDynamicAssembly *assembly);
bool connected_mechanics_sim_world_find_particle(
    const ConnectedMechanicsCompiledWorld *world, const char *id, size_t *index_out);
bool connected_mechanics_sim_world_find_connection(
    const ConnectedMechanicsCompiledWorld *world, const char *id, size_t *index_out);
bool connected_mechanics_sim_world_state_reset(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsDynamicRuntime *published,
    ConnectedMechanicsWorldDiagnostics *diagnostics);
bool connected_mechanics_sim_world_accumulate_forces(
    const ConnectedMechanicsCompiledWorld *world,
    const ConnectedMechanicsWorldState *state,
    double dt_seconds,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsWorldDiagnostics *diagnostics);
bool connected_mechanics_sim_world_evaluate_connections(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsWorldDiagnostics *diagnostics);
bool connected_mechanics_sim_world_integrate(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsWorldDiagnostics *diagnostics);
bool connected_mechanics_sim_world_project_constraints(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsWorldDiagnostics *diagnostics);
bool connected_mechanics_sim_world_resolve_static_contacts(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsWorldDiagnostics *diagnostics);
bool connected_mechanics_sim_world_measure(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsWorldDiagnostics *diagnostics);
bool connected_mechanics_sim_world_publish(
    const ConnectedMechanicsCompiledWorld *world,
    const ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsDynamicRuntime *published,
    ConnectedMechanicsWorldDiagnostics *diagnostics);
bool connected_mechanics_sim_world_step(
    const ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    double dt_seconds,
    ConnectedMechanicsDynamicRuntime *published,
    ConnectedMechanicsWorldDiagnostics *diagnostics);
bool connected_mechanics_sim_world_runtime_reset(
    const ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsCompiledWorld *world,
    ConnectedMechanicsWorldState *state,
    ConnectedMechanicsWorldScratch *scratch,
    ConnectedMechanicsDynamicRuntime *published,
    ConnectedMechanicsWorldDiagnostics *diagnostics);
const char *connected_mechanics_sim_world_code_name(ConnectedMechanicsWorldCode code);

bool connected_mechanics_sim_world_constraint_sweep(const ConnectedMechanicsCompiledWorld *,
    ConnectedMechanicsWorldState *,ConnectedMechanicsWorldScratch *,ConnectedMechanicsWorldDiagnostics *,bool);
#endif
