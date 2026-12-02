#ifndef CONNECTED_MECHANICS_SIM_MECHANICS_MEASUREMENTS_H
#define CONNECTED_MECHANICS_SIM_MECHANICS_MEASUREMENTS_H

#include <stdbool.h>
#include <stdint.h>

#include "connected_mechanics_sim/mechanics/mechanics_types.h"
#include "connected_mechanics_sim/render/mechanics_annotation_facts.h"
#include "connected_mechanics_sim/render/mechanics_annotation_policy.h"
#include "connected_mechanics_sim/viewport/viewport_types.h"

typedef struct ConnectedMechanicsFrameSnapshot ConnectedMechanicsFrameSnapshot;

typedef struct ConnectedMechanicsSpringMeasurement {
    uint32_t connector_index;
    bool summary_visible;
    CoreViewport3DVec3d point_a;
    CoreViewport3DVec3d point_b;
    double rest_length_m;
    double authored_length_m;
    double length_m;
    double extension_m;
    double relative_speed_m_per_s;
    double stiffness_n_per_m;
    double spring_force_n;
    double damping_force_n;
    double total_force_n;
    uint32_t force_node_index;
    CoreViewport3DVec3d force_point;
    double spring_force_x_n;
    double spring_force_y_n;
    double damping_force_x_n;
    double damping_force_y_n;
    double gravity_force_y_n;
    double external_force_y_n;
    double displayed_net_force_y_n;
    bool supports_complete_net_force;
    bool limit_exceeded;
} ConnectedMechanicsSpringMeasurement;

typedef struct ConnectedMechanicsMassMeasurement {
    uint32_t node_index;
    CoreViewport3DVec3d point;
    double mass_kg;
    size_t incident_connector_count;
    double connector_force_x_n;
    double connector_force_y_n;
    double external_force_x_n;
    double external_force_y_n;
    double gravity_force_y_n;
    double net_force_x_n;
    double net_force_y_n;
} ConnectedMechanicsMassMeasurement;

typedef struct ConnectedMechanicsMeasurementFrame {
    bool dynamic_visible;
    double time_s;
    double total_energy_j;
    /* Every published connector contributes a calm, value-light scene
       summary. One explicit connector selection may additionally receive the
       detailed measurement inspector below. */
    size_t summary_spring_count;
    ConnectedMechanicsSpringMeasurement
        summary_springs[CONNECTED_MECHANICS_DYNAMIC_CONNECTOR_CAPACITY];
    bool has_selected_spring;
    bool spring_detail_visible;
    ConnectedMechanicsSpringMeasurement selected_spring;
    bool has_selected_mass;
    bool mass_detail_visible;
    ConnectedMechanicsMassMeasurement selected_mass;
} ConnectedMechanicsMeasurementFrame;

CoreResult connected_mechanics_sim_mechanics_measurements_build(
    ConnectedMechanicsMeasurementFrame *measurement_frame,
    const ConnectedMechanicsAnnotationFacts *facts,
    const ConnectedMechanicsAnnotationRecords *records,
    const ConnectedMechanicsAnnotationPolicy *policy,
    const ConnectedMechanicsFrameSnapshot *snapshot);

#endif
