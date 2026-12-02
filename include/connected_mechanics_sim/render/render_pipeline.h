#ifndef CONNECTED_MECHANICS_SIM_RENDER_PIPELINE_H
#define CONNECTED_MECHANICS_SIM_RENDER_PIPELINE_H

#include "connected_mechanics_sim/app/app_context.h"
#include "connected_mechanics_sim/render/mechanics_visual.h"

CoreResult cms_live3d_render_geometry(KitRenderFrame *,const ConnectedMechanicsFrameSnapshot *,const CorePaneLeafRect *);
CoreResult cms_live3d_render_inspector(ConnectedMechanicsRenderPipelineState *,KitRenderFrame *,const CorePaneLeafRect *);
CoreResult cms_review_render(ConnectedMechanicsRenderPipelineState *,KitRenderFrame *);
CoreResult cms_review_open_button(ConnectedMechanicsRenderPipelineState *,KitRenderFrame *,KitRenderRect);
bool connected_mechanics_sim_render_pipeline_initialize(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_render_pipeline_shutdown(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_render_pipeline_attach_vulkan(
    ConnectedMechanicsAppContext *context);
void connected_mechanics_sim_render_pipeline_detach_vulkan(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_render_update(
    ConnectedMechanicsAppContext *context,
    uint32_t width,
    uint32_t height);
bool connected_mechanics_sim_render_derive(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_render_submit(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsRenderSubmitTarget target);
CoreResult connected_mechanics_sim_render_mechanics_overlay(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane);
CoreResult connected_mechanics_sim_render_dynamic_overlay(
    KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot,
    const CorePaneLeafRect *pane,
    const ConnectedMechanicsMechanicsVisualFrame *visual_frame);
CoreResult connected_mechanics_sim_render_diagnostics_overlay(
    ConnectedMechanicsRenderPipelineState *pipeline,
    KitRenderFrame *frame,
    const CorePaneLeafRect *pane);
char *connected_mechanics_sim_render_store_frame_text(
    ConnectedMechanicsRenderPipelineState *pipeline,
    const char *text);
CoreResult connected_mechanics_sim_render_measurement_overlay(
    ConnectedMechanicsRenderPipelineState *pipeline,
    KitRenderFrame *frame,
    const CorePaneLeafRect *pane);
CoreResult connected_mechanics_sim_render_spring_property_inspector(
    ConnectedMechanicsRenderPipelineState *pipeline,
    KitRenderFrame *frame,
    const CorePaneLeafRect *pane);
CoreResult connected_mechanics_sim_render_rigid_property_inspector(
    ConnectedMechanicsRenderPipelineState *pipeline,
    KitRenderFrame *frame,
    const CorePaneLeafRect *pane);
CoreResult connected_mechanics_sim_render_composable_scene_inspector(
    ConnectedMechanicsRenderPipelineState *pipeline,
    KitRenderFrame *frame, KitRenderRect content, float bottom);

CoreResult connected_mechanics_sim_render_cloth_inspector(
    ConnectedMechanicsRenderPipelineState *pipeline, KitRenderFrame *frame,
    const ConnectedMechanicsFrameSnapshot *snapshot, KitRenderRect content, float bottom);


CoreResult connected_mechanics_sim_render_inspector_row(ConnectedMechanicsRenderPipelineState *, KitRenderFrame *, KitRenderRect *, float, const char *);
bool connected_mechanics_sim_render_has_deformable_readback(const ConnectedMechanicsDynamicAssembly *);
CoreResult connected_mechanics_sim_render_deformable_editor(ConnectedMechanicsRenderPipelineState *, KitRenderFrame *, const ConnectedMechanicsFrameSnapshot *, const CorePaneLeafRect *);
CoreResult connected_mechanics_sim_render_deformable_inspector(ConnectedMechanicsRenderPipelineState *, KitRenderFrame *, const ConnectedMechanicsFrameSnapshot *, KitRenderRect, float);

CoreResult connected_mechanics_sim_render_mixed_editor(ConnectedMechanicsRenderPipelineState *p,
    KitRenderFrame *frame,const ConnectedMechanicsFrameSnapshot *s,const CorePaneLeafRect *pane);
CoreResult connected_mechanics_sim_render_session_inspector(ConnectedMechanicsRenderPipelineState *,
    KitRenderFrame *, KitRenderRect *, float);
CoreResult cms_world2d_render_geometry(KitRenderFrame *,const ConnectedMechanicsFrameSnapshot *,const CorePaneLeafRect *);
CoreResult cms_world2d_render_inspector(ConnectedMechanicsRenderPipelineState *,KitRenderFrame *,KitRenderRect *,float);
CoreResult cms_c3_render_geometry(KitRenderFrame *,const ConnectedMechanicsFrameSnapshot *,const CorePaneLeafRect *);
CoreResult cms_render_experiment(ConnectedMechanicsRenderPipelineState *,KitRenderFrame *,const CorePaneLeafRect *);
CoreResult cms_c3_render_inspector(ConnectedMechanicsRenderPipelineState *,KitRenderFrame *,KitRenderRect *,float);
CoreResult cms_render_toolbar(ConnectedMechanicsRenderPipelineState *,KitRenderFrame *,const CorePaneLeafRect *);
CoreResult cms_render_preset_browser(ConnectedMechanicsRenderPipelineState *,KitRenderFrame *,const CorePaneLeafRect *,KitRenderRect);
CoreResult cms_render_status(ConnectedMechanicsRenderPipelineState *,KitRenderFrame *,const CorePaneLeafRect *);
CoreResult cms_render_scalable_hud(ConnectedMechanicsRenderPipelineState *,KitRenderFrame *,const CorePaneLeafRect *);
#endif
