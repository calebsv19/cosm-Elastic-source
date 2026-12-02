#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_TYPES_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "connected_mechanics_sim/mechanics/mechanics_contact_material.h"

#define CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY 32u
#define CONNECTED_MECHANICS_MATERIAL_CAPACITY 8u
#define CONNECTED_MECHANICS_SECTION_CAPACITY 8u
#define CONNECTED_MECHANICS_NODE_CAPACITY 32u
#define CONNECTED_MECHANICS_MEMBER_CAPACITY 32u
#define CONNECTED_MECHANICS_SUPPORT_CAPACITY 32u
#define CONNECTED_MECHANICS_LOAD_CAPACITY 32u
#define CONNECTED_MECHANICS_EXPERIMENT_CAPACITY 8u
#define CONNECTED_MECHANICS_MAX_DOF (CONNECTED_MECHANICS_NODE_CAPACITY * 3u)
#define CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY 16u
#define CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY 24u
#define CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY 32u
#define CONNECTED_MECHANICS_DYNAMIC_TRAIL_CAPACITY 32u
#define CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY 8u
#define CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY 1u
#define CONNECTED_MECHANICS_RIGID_BODY_CAPACITY 8u
#define CONNECTED_MECHANICS_RIGID_JOINT_CAPACITY 12u
#define CONNECTED_MECHANICS_DYNAMIC_SELF_CONTACT_PAIR_CAPACITY \
    ((CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY * (CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY - 1u)) / 2u)
#define CONNECTED_MECHANICS_AUTHORING_MESSAGE_CAPACITY 128u

typedef enum ConnectedMechanicsSupportKind {
    CONNECTED_MECHANICS_SUPPORT_FIXED = 0,
    CONNECTED_MECHANICS_SUPPORT_PIN = 1,
    CONNECTED_MECHANICS_SUPPORT_ROLLER_Y = 2
} ConnectedMechanicsSupportKind;

typedef enum ConnectedMechanicsSolveCode {
    CONNECTED_MECHANICS_SOLVE_OK = 0,
    CONNECTED_MECHANICS_SOLVE_INVALID_MODEL = 1,
    CONNECTED_MECHANICS_SOLVE_UNDERCONSTRAINED = 2,
    CONNECTED_MECHANICS_SOLVE_NUMERIC_FAILURE = 3
} ConnectedMechanicsSolveCode;

typedef struct ConnectedMechanicsMaterial {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char name[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    double youngs_modulus_pa;
    double density_kg_per_m3;
    double allowable_stress_pa;
} ConnectedMechanicsMaterial;

typedef struct ConnectedMechanicsSection {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char name[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    double width_m;
    double height_m;
} ConnectedMechanicsSection;

typedef struct ConnectedMechanicsNode {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char experiment_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    double x_m;
    double y_m;
} ConnectedMechanicsNode;

typedef struct ConnectedMechanicsMember {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char experiment_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char node_a_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char node_b_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char material_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char section_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
} ConnectedMechanicsMember;

typedef struct ConnectedMechanicsSupport {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char experiment_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char node_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    ConnectedMechanicsSupportKind kind;
} ConnectedMechanicsSupport;

typedef struct ConnectedMechanicsPointLoad {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char experiment_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char node_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    double force_x_n;
    double force_y_n;
    double moment_z_nm;
} ConnectedMechanicsPointLoad;

typedef struct ConnectedMechanicsExperiment {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char name[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
} ConnectedMechanicsExperiment;

typedef struct ConnectedMechanicsModel {
    ConnectedMechanicsMaterial materials[CONNECTED_MECHANICS_MATERIAL_CAPACITY];
    ConnectedMechanicsSection sections[CONNECTED_MECHANICS_SECTION_CAPACITY];
    ConnectedMechanicsNode nodes[CONNECTED_MECHANICS_NODE_CAPACITY];
    ConnectedMechanicsMember members[CONNECTED_MECHANICS_MEMBER_CAPACITY];
    ConnectedMechanicsSupport supports[CONNECTED_MECHANICS_SUPPORT_CAPACITY];
    ConnectedMechanicsPointLoad loads[CONNECTED_MECHANICS_LOAD_CAPACITY];
    ConnectedMechanicsExperiment experiments[CONNECTED_MECHANICS_EXPERIMENT_CAPACITY];
    size_t material_count;
    size_t section_count;
    size_t node_count;
    size_t member_count;
    size_t support_count;
    size_t load_count;
    size_t experiment_count;
} ConnectedMechanicsModel;

typedef struct ConnectedMechanicsMemberResult {
    char member_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    double axial_force_a_n;
    double shear_force_a_n;
    double bending_moment_a_nm;
    double axial_force_b_n;
    double shear_force_b_n;
    double bending_moment_b_nm;
    double maximum_stress_pa;
    double utilization;
} ConnectedMechanicsMemberResult;

typedef struct ConnectedMechanicsExperimentResult {
    ConnectedMechanicsSolveCode code;
    char message[96];
    char experiment_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    size_t node_count;
    size_t member_count;
    double displacement_x_m[CONNECTED_MECHANICS_NODE_CAPACITY];
    double displacement_y_m[CONNECTED_MECHANICS_NODE_CAPACITY];
    double rotation_rad[CONNECTED_MECHANICS_NODE_CAPACITY];
    double reaction_x_n[CONNECTED_MECHANICS_NODE_CAPACITY];
    double reaction_y_n[CONNECTED_MECHANICS_NODE_CAPACITY];
    double reaction_moment_nm[CONNECTED_MECHANICS_NODE_CAPACITY];
    ConnectedMechanicsMemberResult members[CONNECTED_MECHANICS_MEMBER_CAPACITY];
    double maximum_displacement_m;
    double mass_kg;
    double maximum_utilization;
} ConnectedMechanicsExperimentResult;

typedef struct ConnectedMechanicsComparison {
    size_t result_count;
    ConnectedMechanicsExperimentResult results[CONNECTED_MECHANICS_EXPERIMENT_CAPACITY];
} ConnectedMechanicsComparison;

/* M2 is intentionally a separate solver family from the M1 frame model. */
typedef struct ConnectedMechanicsDynamicNode {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    double authored_x_m;
    double authored_y_m;
    double mass_kg;
    double external_force_x_n;
    double external_force_y_n;
    bool fixed;
} ConnectedMechanicsDynamicNode;

typedef struct ConnectedMechanicsSpringDamper {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    uint32_t node_a_index;
    uint32_t node_b_index;
    double rest_length_m;
    double stiffness_n_per_m;
    double damping_n_s_per_m;
    double extension_limit_m;
} ConnectedMechanicsSpringDamper;

/* K2 constraints are authored mechanics data; interactive editing/persistence is deferred. */
typedef enum ConnectedMechanicsDynamicConstraintKind {
    CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_PIN_ATTACHMENT = 1,
    CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_DISTANCE = 2,
    CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_AREA = 3,
    CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_TENSION = 4,
    CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_ANGLE = 5
} ConnectedMechanicsDynamicConstraintKind;

/* A family is diagnostic and visual policy; constraint kind remains solver meaning. */
typedef enum ConnectedMechanicsDynamicConstraintFamily {
    CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_UNSPECIFIED = 0,
    CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_ATTACHMENT = 1,
    CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_STRETCH = 2,
    CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_SHEAR = 3,
    CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_BEND = 4,
    CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_AREA = 5,
    CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_FAMILY_COUNT = 6
} ConnectedMechanicsDynamicConstraintFamily;

typedef struct ConnectedMechanicsDynamicConstraint {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    ConnectedMechanicsDynamicConstraintKind kind;
    ConnectedMechanicsDynamicConstraintFamily family;
    uint32_t node_a_index;
    uint32_t node_b_index;
    uint32_t node_c_index;
    double target_x_m;
    double target_y_m;
    double rest_length_m;
    /* Kind-discriminated rest value; unchanged storage preserves legacy identity. */
    union { double rest_area_m2; double rest_angle_rad; };
    union { double compliance_m_per_n; double angular_compliance_rad_per_nm; };
} ConnectedMechanicsDynamicConstraint;

typedef enum ConnectedMechanicsDynamicStaticColliderKind {
    CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CIRCLE = 1,
    CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_BOX = 2
} ConnectedMechanicsDynamicStaticColliderKind;

/* K5 collider records are authored, static, and app-local experiment policy. */
typedef struct ConnectedMechanicsDynamicStaticCollider {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    ConnectedMechanicsDynamicStaticColliderKind kind;
    double center_x_m;
    double center_y_m;
    double radius_m;
    double half_width_m;
    double half_height_m;
    double restitution;
    double friction;
} ConnectedMechanicsDynamicStaticCollider;

/* K5.4 is deliberately kinematic first: an authored circle can strike a
 * particle assembly while the app retains deterministic motion ownership. */
typedef struct ConnectedMechanicsDynamicKinematicBody {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    double authored_x_m;
    double authored_y_m;
    double velocity_x_m_per_s;
    double velocity_y_m_per_s;
    double radius_m;
    double restitution;
    double friction;
} ConnectedMechanicsDynamicKinematicBody;

typedef struct ConnectedMechanicsSurfaceMaterial {
    uint32_t version;
    double edge_modulus_n_per_m;
    double area_modulus_n_per_m;
} ConnectedMechanicsSurfaceMaterial;
typedef struct ConnectedMechanicsContactBindings {
    uint32_t version; /* 0 absent; 1 explicit surface identities and pair table. */
    uint64_t nodes[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY];
    uint64_t static_colliders[CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY];
    uint64_t kinematic_bodies[CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY];
    size_t pair_count;
    ConnectedMechanicsContactPair pairs[CONNECTED_MECHANICS_CONTACT_PAIR_CAPACITY];
} ConnectedMechanicsContactBindings;

typedef struct ConnectedMechanicsDynamicAssembly {
    char fixture_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    double gravity_x_m_per_s2;
    double gravity_y_m_per_s2;
    /* Optional runtime force policy. Zero values preserve the K0/K1 fixtures. */
    double linear_damping_n_s_per_m;
    double mass_decay_per_s; /* Additional force -mass * rate * velocity; default zero. */
    double wind_amplitude_n;
    double wind_frequency_rad_per_s;
    double particle_contact_radius_m;
    uint32_t constraint_iterations;
    /* 0: retained projection; 1: conserve free-component angular momentum. */
    uint32_t momentum_policy;
    uint32_t friction_policy; /* 0 legacy normal-only; 1 particle Coulomb response. */
    /* Version 0: baked legacy coefficients; 1: explicit surface energy source. */
    ConnectedMechanicsSurfaceMaterial surface_material;
    ConnectedMechanicsContactBindings contact_materials;
    uint32_t contact_iterations;
    /* K6: self-contact is explicit authored experiment policy. */
    bool self_contact_enabled;
    ConnectedMechanicsDynamicNode nodes[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY];
    ConnectedMechanicsSpringDamper connectors[CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY];
    ConnectedMechanicsDynamicConstraint constraints[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY];
    ConnectedMechanicsDynamicStaticCollider static_colliders[CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY];
    ConnectedMechanicsDynamicKinematicBody kinematic_bodies[CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY];
    size_t node_count;
    size_t connector_count;
    size_t constraint_count;
    size_t static_collider_count;
    size_t kinematic_body_count;
} ConnectedMechanicsDynamicAssembly;

typedef struct ConnectedMechanicsRuntimeNodeState {
    double position_x_m;
    double position_y_m;
    double velocity_x_m_per_s;
    double velocity_y_m_per_s;
} ConnectedMechanicsRuntimeNodeState;

typedef ConnectedMechanicsRuntimeNodeState ConnectedMechanicsRuntimeKinematicBodyState;

typedef struct ConnectedMechanicsRuntimeConstraintState {
    double length_m;
    double extension_m;
    double relative_speed_m_per_s;
    double spring_force_n;
    double damping_force_n;
    bool limit_exceeded;
} ConnectedMechanicsRuntimeConstraintState;

typedef struct ConnectedMechanicsRuntimeMeasurementState {
    double simulation_time_s;
    double kinetic_energy_j;
    double potential_energy_j;
    double total_energy_j;
    double maximum_extension_m;
    double peak_extension_m;
    double maximum_force_n;
    double peak_force_n;
    size_t contact_count;
    size_t peak_contact_count;
    size_t broadphase_pair_count;
    size_t self_contact_count;
    size_t self_excluded_pair_count;
    double maximum_penetration_m;
    double peak_contact_impulse_kg_mps;
    bool settled;
} ConnectedMechanicsRuntimeMeasurementState;

typedef enum ConnectedMechanicsDynamicSolveCode {
    CONNECTED_MECHANICS_DYNAMIC_OK = 0,
    CONNECTED_MECHANICS_DYNAMIC_INVALID_ASSEMBLY = 1,
    CONNECTED_MECHANICS_DYNAMIC_NUMERIC_FAILURE = 2
} ConnectedMechanicsDynamicSolveCode;

typedef struct ConnectedMechanicsDynamicRuntime {
    ConnectedMechanicsRuntimeNodeState nodes[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY];
    ConnectedMechanicsRuntimeKinematicBodyState kinematic_bodies[CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY];
    ConnectedMechanicsRuntimeConstraintState constraints[CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY];
    ConnectedMechanicsRuntimeMeasurementState measurements;
    double trail_x_m[CONNECTED_MECHANICS_DYNAMIC_TRAIL_CAPACITY];
    double trail_y_m[CONNECTED_MECHANICS_DYNAMIC_TRAIL_CAPACITY];
    size_t trail_count;
    ConnectedMechanicsDynamicSolveCode code;
    char message[96];
    bool initialized;
} ConnectedMechanicsDynamicRuntime;

/* M4 authoring requests are deliberately bounded, line-oriented, and atomic. */
typedef enum ConnectedMechanicsAuthoringCode {
    CONNECTED_MECHANICS_AUTHORING_OK = 0,
    CONNECTED_MECHANICS_AUTHORING_INVALID_REQUEST = 1,
    CONNECTED_MECHANICS_AUTHORING_VALIDATION_FAILED = 2,
    CONNECTED_MECHANICS_AUTHORING_CAPACITY_EXCEEDED = 3
} ConnectedMechanicsAuthoringCode;

typedef struct ConnectedMechanicsAuthoringResult {
    ConnectedMechanicsAuthoringCode code;
    char message[CONNECTED_MECHANICS_AUTHORING_MESSAGE_CAPACITY];
    size_t operation_count;
} ConnectedMechanicsAuthoringResult;

#endif
