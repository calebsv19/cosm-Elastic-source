#ifndef CMS_WORLD2D_VIEW_H
#define CMS_WORLD2D_VIEW_H
#include "connected_mechanics_sim/world2d/world2d.h"
/* Native admission is bounded by the existing 2048-command render arena.
 * Headless representation/solver capacities remain unchanged. */
#define CMS_WORLD_VIEW_POINTS 128U
#define CMS_WORLD_VIEW_OBJECTS 16U
#define CMS_WORLD_VIEW_CONSTRAINTS 256U
#define CMS_WORLD_VIEW_BOUNDARIES 128U
typedef struct CmsWorld2DView {
    bool active;
    size_t point_count, object_count, constraint_count, boundary_count;
    CmsWorld2DObject objects[CMS_WORLD_VIEW_OBJECTS];
    CmsWorld2DPoint points[CMS_WORLD_VIEW_POINTS];
    CmsWorld2DPointState positions[CMS_WORLD_VIEW_POINTS];
    CmsWorld2DBodyState bodies[CMS_WORLD_VIEW_OBJECTS];
    CmsWorld2DConstraint constraints[CMS_WORLD_VIEW_CONSTRAINTS];
    CmsWorld2DBoundary boundaries[CMS_WORLD_VIEW_BOUNDARIES];
    CmsWorld2DReport accepted, attempt;
    CmsWorld2DStepControls controls;
    char label[80], preset_id[40], description[96], observation[96], edit_hint[96];
} CmsWorld2DView;
bool cms_world2d_native_source_supported(const CmsWorld2DDefinition *);
bool cms_world2d_view_copy(const CmsWorld2DOwner *, CmsWorld2DView *);
bool cms_world2d_view_bounds(const CmsWorld2DOwner *, double *, double *, double *, double *);
#endif
