#ifndef CMS_COUPLED_TYPES_H
#define CMS_COUPLED_TYPES_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#define CMS_COUPLED_PROFILE "coupled-implicit-2d/v1"
#define CMS_COUPLED_CONTACT_CAPACITY 64u
#define CMS_COUPLED_REACTION_CAPACITY 128u
typedef struct CmsCoupledContactRecord {
    uint32_t kind, feature, node_a, node_b, body_a, body_b, static_collider_index;
    uint64_t surface_a, surface_b;
    double point_x_m, point_y_m, normal_x, normal_y, separation_m;
    double normal_velocity_mps, tangent_velocity_mps, friction, normal_impulse_ns,
        tangent_impulse_ns;
    bool sliding;
} CmsCoupledContactRecord;
typedef struct CmsCoupledBodyReaction {
    uint32_t index;
    bool dynamic;
    double impulse_x_ns, impulse_y_ns, angular_impulse_nms;
} CmsCoupledBodyReaction;
typedef struct CmsCoupledReaction {
    uint32_t kind, index, axis;
    double residual, impulse;
} CmsCoupledReaction;
typedef enum CmsCoupledCode {
    CMS_COUPLED_INVALID,
    CMS_COUPLED_CAPACITY,
    CMS_COUPLED_GEOMETRY,
    CMS_COUPLED_METRIC,
    CMS_COUPLED_CONTACT,
    CMS_COUPLED_CONVERGENCE,
    CMS_COUPLED_ACCEPTED
} CmsCoupledCode;
typedef struct CmsCoupledReport {
    CmsCoupledCode code;
    uint32_t microsteps, nonlinear_iterations, contact_sweeps;
    uint64_t source_digest, work;
    double start_time_s, dt_s, force_residual_ns, contact_residual_mps, maximum_depth_m,
        nonlinear_velocity_change_mps;
    double kinetic_j, elastic_j, gravity_j, external_work_j, damping_loss_j, contact_work_j,
        energy_change_j;
    double constraint_work_j, integration_defect_j, reaction_interval_s;
    uint64_t factorization_count, contact_hits, direct_contact_factorizations;
    double initial_energy_j, cumulative_external_work_j, cumulative_damping_loss_j,
        cumulative_contact_work_j, cumulative_constraint_work_j, cumulative_integration_defect_j;
    size_t contact_count, reaction_count, unique_pairs, body_count;
    CmsCoupledBodyReaction bodies[8];
    CmsCoupledContactRecord contacts[CMS_COUPLED_CONTACT_CAPACITY];
    CmsCoupledReaction reactions[CMS_COUPLED_REACTION_CAPACITY];
    bool failed_feature_available, failed_feature_exact;
    uint32_t failed_kind, failed_index, failed_axis;
    double failed_residual;
    CmsCoupledContactRecord failed_feature;
    bool accepted;
} CmsCoupledReport;
#endif
