#ifndef CONNECTED_MECHANICS_SIM_WORKSPACE_MIXED_EDITOR_H
#define CONNECTED_MECHANICS_SIM_WORKSPACE_MIXED_EDITOR_H
#include "connected_mechanics_sim/app/app_context.h"
#define CMS_MIXED_EDITOR_TOP_PX 144.0f
#define CMS_MIXED_EDITOR_ROW_PX 64.0f
/* Response is 0 legacy normal-only or 1 Coulomb; load values are totals over
 * free, unpinned particles. Equal deltas preserve nonuniform load profiles. */
typedef enum CmsMixedProperty { CMS_MIXED_RESPONSE, CMS_MIXED_FRICTION,
    CMS_MIXED_LOAD_X, CMS_MIXED_LOAD_Y, CMS_MIXED_PROPERTY_COUNT } CmsMixedProperty;
bool connected_mechanics_sim_mixed_edit_supported(const ConnectedMechanicsAppContext *c);
bool connected_mechanics_sim_mixed_edit_active(const ConnectedMechanicsAppContext *c);
bool connected_mechanics_sim_mixed_edit_begin(ConnectedMechanicsAppContext *c);
bool connected_mechanics_sim_mixed_edit_apply(ConnectedMechanicsAppContext *c);
bool connected_mechanics_sim_mixed_set_property(ConnectedMechanicsAppContext *c,CmsMixedProperty property,double value);
size_t connected_mechanics_sim_mixed_load_totals(const ConnectedMechanicsDynamicAssembly *a,double *x,double *y);
bool connected_mechanics_sim_mixed_property_pointer(ConnectedMechanicsAppContext *c,float x,float y);
#endif
