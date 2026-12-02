#ifndef CONNECTED_MECHANICS_SIM_WORKSPACE_DEFORMABLE_EDITOR_H
#define CONNECTED_MECHANICS_SIM_WORKSPACE_DEFORMABLE_EDITOR_H
#include "connected_mechanics_sim/app/app_context.h"
#define CMS_DEFORMABLE_EDITOR_TOP_PX 112.0f
#define CMS_DEFORMABLE_EDITOR_ROW_PX 52.0f
typedef enum ConnectedMechanicsDeformableProperty {
    CONNECTED_MECHANICS_DEFORMABLE_GRAVITY,
    CONNECTED_MECHANICS_DEFORMABLE_DAMPING,
    CONNECTED_MECHANICS_DEFORMABLE_TOTAL_MASS,
    CONNECTED_MECHANICS_DEFORMABLE_STRETCH_SCALE,
    CONNECTED_MECHANICS_DEFORMABLE_BEND_SCALE,
    CONNECTED_MECHANICS_DEFORMABLE_AREA_SCALE,
    CONNECTED_MECHANICS_DEFORMABLE_MOMENTUM_POLICY,
    CONNECTED_MECHANICS_DEFORMABLE_SURFACE_MODE,
    CONNECTED_MECHANICS_DEFORMABLE_FRICTION_POLICY,
    CONNECTED_MECHANICS_DEFORMABLE_MASS_DISTRIBUTION,
    CONNECTED_MECHANICS_DEFORMABLE_MASS_DECAY,
    CONNECTED_MECHANICS_DEFORMABLE_PROPERTY_COUNT
} ConnectedMechanicsDeformableProperty;
bool connected_mechanics_sim_deformable_edit_supported(const ConnectedMechanicsAppContext *context);
/* Compliance scale properties multiply matching constraints, preserving their ratios. */
bool connected_mechanics_sim_deformable_compliance_range(const ConnectedMechanicsDynamicAssembly *assembly,
    ConnectedMechanicsDeformableProperty property, double *minimum, double *maximum);
bool connected_mechanics_sim_deformable_set_property(ConnectedMechanicsAppContext *context,
    ConnectedMechanicsDeformableProperty property, double value);
bool connected_mechanics_sim_deformable_property_pointer(ConnectedMechanicsAppContext *context, float x, float y);
bool connected_mechanics_sim_deformable_surface_supported(const ConnectedMechanicsDynamicAssembly *assembly);
#endif
