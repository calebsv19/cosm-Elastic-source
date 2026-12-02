#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_SCENE_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_SCENE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "connected_mechanics_sim/mechanics/mechanics_types.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid.h"

#define CONNECTED_MECHANICS_SCENE_2D_VERSION 1u
#define CONNECTED_MECHANICS_SCENE_FIELD_CAPACITY 4u
#define CONNECTED_MECHANICS_SCENE_PROBE_CAPACITY 8u

typedef enum ConnectedMechanicsSceneFieldKind {
    CONNECTED_MECHANICS_SCENE_FIELD_GRAVITY = 1,
    CONNECTED_MECHANICS_SCENE_FIELD_WIND = 2,
    CONNECTED_MECHANICS_SCENE_FIELD_MASS_DECAY = 3
} ConnectedMechanicsSceneFieldKind;

typedef struct ConnectedMechanicsSceneField {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    ConnectedMechanicsSceneFieldKind kind;
    double x;
    double y;
    double frequency_rad_per_s;
} ConnectedMechanicsSceneField;

typedef enum ConnectedMechanicsSceneProbeKind {
    CONNECTED_MECHANICS_SCENE_PROBE_PARTICLE = 1,
    CONNECTED_MECHANICS_SCENE_PROBE_CONTACT = 2,
    CONNECTED_MECHANICS_SCENE_PROBE_CONSTRAINT = 3
} ConnectedMechanicsSceneProbeKind;

typedef struct ConnectedMechanicsSceneProbe {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    ConnectedMechanicsSceneProbeKind kind;
    uint32_t source_index;
} ConnectedMechanicsSceneProbe;

/* K8 document: typed snapshots of every currently supported 2D simulation
 * component plus field/probe meaning. Runtime caches are deliberately absent. */
typedef struct ConnectedMechanicsScene2D {
    uint32_t version;
    char scene_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    ConnectedMechanicsDynamicNode particles[CONNECTED_MECHANICS_DYNAMIC_NODE_CAPACITY];
    ConnectedMechanicsSpringDamper connections[CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY];
    ConnectedMechanicsDynamicConstraint constraints[CONNECTED_MECHANICS_DYNAMIC_CONSTRAINT_CAPACITY];
    ConnectedMechanicsDynamicStaticCollider colliders[CONNECTED_MECHANICS_DYNAMIC_STATIC_COLLIDER_CAPACITY];
    ConnectedMechanicsDynamicKinematicBody kinematic_actors[CONNECTED_MECHANICS_DYNAMIC_KINEMATIC_BODY_CAPACITY];
    ConnectedMechanicsSceneField fields[CONNECTED_MECHANICS_SCENE_FIELD_CAPACITY];
    ConnectedMechanicsSceneProbe probes[CONNECTED_MECHANICS_SCENE_PROBE_CAPACITY];
    size_t particle_count, connection_count, constraint_count, collider_count;
    size_t kinematic_actor_count, field_count, probe_count;
    double linear_damping_n_s_per_m;
    double particle_contact_radius_m;
    uint32_t constraint_iterations, contact_iterations;
    uint32_t momentum_policy;
    uint32_t friction_policy; /* 0 legacy normal-only; 1 particle Coulomb response. */
    ConnectedMechanicsSurfaceMaterial surface_material;
    bool self_contact_enabled;
} ConnectedMechanicsScene2D;

bool connected_mechanics_sim_scene2d_from_assembly(const char *scene_id,
    const ConnectedMechanicsDynamicAssembly *assembly, ConnectedMechanicsScene2D *scene);
bool connected_mechanics_sim_scene2d_validate(const ConnectedMechanicsScene2D *scene);
bool connected_mechanics_sim_scene2d_compile(const ConnectedMechanicsScene2D *scene,
    ConnectedMechanicsDynamicAssembly *assembly);
uint64_t connected_mechanics_sim_scene2d_digest(const ConnectedMechanicsScene2D *scene);

/* K14 keeps the K8 deformable document backward-readable and adds an optional
 * complete rigid domain. Version 1 keeps independent domains; version 2 adds
 * explicit bidirectional attachments without conflating their state. */
#define CONNECTED_MECHANICS_MIXED_SCENE_VERSION 1u
#define CONNECTED_MECHANICS_COUPLING_CAPACITY 4u
typedef struct ConnectedMechanicsCoupling {
    char id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    uint32_t particle_index, body_index;
    double local_x_m, local_y_m, compliance_m_per_n;
} ConnectedMechanicsCoupling;
typedef struct ConnectedMechanicsMixedScene2D {
    uint32_t version;
    char scene_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char label[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char derived_from_preset_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    ConnectedMechanicsScene2D deformable;
    bool rigid_present;
    ConnectedMechanicsRigidWorld rigid;
    /* Version 2 adds explicit bidirectional point-to-rigid attachments. */
    size_t coupling_count;
    ConnectedMechanicsCoupling couplings[CONNECTED_MECHANICS_COUPLING_CAPACITY];
    /* Version 3: opt-in frictionless mixed contact. Boundary edges are explicit,
       never inferred from internal structural links. Mode 1 particles, 2 edges. */
    uint32_t contact_mode;
    size_t boundary_edge_count;
    uint32_t boundary_edges[24][2];
    /* Version 4, mode 3: edge Coulomb response; legacy modes keep zero. */
    double edge_friction;
    /* Version 5: explicit boundary-only material contacts. Interior nodes have
     * no contact identity; every edge has a homogeneous endpoint identity. */
    ConnectedMechanicsContactBindings contact_materials;
    uint64_t rigid_surface_ids[CONNECTED_MECHANICS_RIGID_BODY_CAPACITY];
} ConnectedMechanicsMixedScene2D;

/* K16-S3 is a presentation-safe accounting of one complete K14 source.  It
 * contains no mutable runtime state and intentionally distinguishes a staged
 * candidate from a source whose compiled payload is current. */
typedef struct ConnectedMechanicsMixedSceneReadback {
    char scene_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    char derived_from_preset_id[CONNECTED_MECHANICS_MECHANICS_ID_CAPACITY];
    size_t point_count;
    size_t spring_connection_count;
    size_t generated_connection_count;
    size_t stretch_count;
    size_t shear_count;
    size_t bend_count;
    size_t area_count;
    size_t attachment_count;
    size_t point_capacity;
    size_t connection_capacity;
    size_t constraint_capacity;
    uint64_t source_digest;
    bool source_present;
    bool source_valid;
    bool candidate;
    bool compiled_current;
} ConnectedMechanicsMixedSceneReadback;

bool connected_mechanics_sim_mixed_scene2d_from_domains(const char *scene_id,
    const char *label, const ConnectedMechanicsDynamicAssembly *assembly,
    const ConnectedMechanicsRigidWorld *rigid, ConnectedMechanicsMixedScene2D *scene);
bool connected_mechanics_sim_mixed_scene2d_from_preset(const char *preset_id,
    const char *label, const ConnectedMechanicsDynamicAssembly *assembly,
    const ConnectedMechanicsRigidWorld *rigid, ConnectedMechanicsMixedScene2D *scene);
bool connected_mechanics_sim_mixed_scene2d_validate(const ConnectedMechanicsMixedScene2D *scene);
/* Outputs remain unchanged when any document or reset validation fails. */
bool connected_mechanics_sim_mixed_scene2d_compile(const ConnectedMechanicsMixedScene2D *scene,
    ConnectedMechanicsDynamicAssembly *assembly, ConnectedMechanicsRigidWorld *rigid,
    bool *rigid_present);
uint64_t connected_mechanics_sim_mixed_scene2d_digest(const ConnectedMechanicsMixedScene2D *scene);
/* The output is always initialized. Invalid or absent sources have no digest
 * and no mutable authority; callers may still render their explicit status. */
void connected_mechanics_sim_mixed_scene2d_readback(
    const ConnectedMechanicsMixedScene2D *scene, bool candidate,
    bool compiled_current, ConnectedMechanicsMixedSceneReadback *out_readback);

#endif
