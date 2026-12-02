#include "connected_mechanics_sim/live3d/live3d_ui.h"
#ifndef CONNECTED_MECHANICS_SIM_RENDER_TYPES_H
#define CONNECTED_MECHANICS_SIM_RENDER_TYPES_H

#include "connected_mechanics_sim/mechanics/mechanics_energy.h"
#include "connected_mechanics_sim/session/session_types.h"
#include "connected_mechanics_sim/experiment/experiment.h"
#include "connected_mechanics_sim/render/world2d_view.h"
#include <stdbool.h>
#include "connected_mechanics_sim/review/review_types.h"
#include <stddef.h>
#include <stdint.h>

#include "connected_mechanics_sim/workspace/workspace_types.h"
#include "connected_mechanics_sim/viewport/viewport_types.h"
#include "connected_mechanics_sim/mechanics/mechanics_types.h"
#include "connected_mechanics_sim/mechanics/mechanics_scene.h"
#include "connected_mechanics_sim/mechanics/mechanics_world.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid.h"
#include "connected_mechanics_sim/render/mechanics_annotation_facts.h"
#include "connected_mechanics_sim/render/mechanics_annotation_policy.h"
#include "connected_mechanics_sim/render/mechanics_annotation_records.h"
#include "connected_mechanics_sim/render/mechanics_measurement_layout.h"
#include "connected_mechanics_sim/render/mechanics_visual_types.h"
#include "connected_mechanics_sim/render/mechanics_scalable_presentation.h"
#include "connected_mechanics_sim/runtime/command_types.h"
#include "connected_mechanics_sim/runtime/time_types.h"
#include "connected_mechanics_sim/runtime/advance_types.h"

typedef enum ConnectedMechanicsRenderSubmitTarget {
    CONNECTED_MECHANICS_RENDER_SUBMIT_NULL = 0,
    CONNECTED_MECHANICS_RENDER_SUBMIT_VULKAN = 1
} ConnectedMechanicsRenderSubmitTarget;

typedef struct ConnectedMechanicsFrameSnapshot {
    CmsReviewFrame review;
    CmsLive3dView live3d;
    CmsLive3dEditor live3d_editor;
    CmsOrdinaryPaint ordinary;
    ConnectedMechanicsSessionReadback session;
    CmsWorld2DView world2d;
    char agent_control[160];
    bool experiment_visible,experiment_draft,experiment_comparison_visible,experiment_available;int experiment_focused;
    CmsPhysicalField experiment_fields[CMS_EXPERIMENT_FIELDS];size_t experiment_field_count;
    char experiment_capacity[160],experiment_identity[160];
    char experiment_input[96],experiment_message[160],experiment_comparison[14][160];
    size_t experiment_comparison_count;
    uint64_t sequence;
    uint64_t tick_index;
    uint64_t layout_revision;
    uint32_t width_px;
    uint32_t height_px;
    uint32_t pane_count;
    uint32_t splitter_count;
    CorePaneLeafRect panes[CONNECTED_MECHANICS_WORKSPACE_PANE_COUNT];
    CorePaneSplitterHit splitters[CONNECTED_MECHANICS_WORKSPACE_SPLITTER_COUNT];
    KitPaneStyle pane_style;
    uint32_t hover_node_index;
    uint32_t drag_node_index;
    bool paused;
    ConnectedMechanicsRunState run_state;
    ConnectedMechanicsFrameStage frame_stage;
    uint64_t applied_revision;
    uint64_t saved_revision;
    uint64_t running_revision;
    char command_message[CONNECTED_MECHANICS_COMMAND_MESSAGE_CAPACITY];
    bool empty_project;
    bool diagnostics_visible;
    ConnectedMechanicsDiagnosticsOverlayMode diagnostics_overlay_mode;
    bool hover_active;
    bool drag_active;
    bool mechanics_published;
    uint32_t selected_experiment_index;
    ConnectedMechanicsModel mechanics_model;
    ConnectedMechanicsComparison mechanics_comparison;
    bool dynamic_published;
    bool dynamic_edit_mode;
    bool dynamic_draft_dirty;
    ConnectedMechanicsDynamicAssembly dynamic_assembly;
    ConnectedMechanicsDynamicRuntime dynamic_runtime;
    ConnectedMechanicsEnergyReadback particle_energy;
    ConnectedMechanicsCompiledWorld dynamic_world;
    ConnectedMechanicsWorldState dynamic_world_state;
    ConnectedMechanicsWorldScratch dynamic_world_scratch;
    ConnectedMechanicsWorldDiagnostics dynamic_world_diagnostics;
    bool rigid_published;
    bool coupled;
    uint32_t mixed_contact_mode;
    double mixed_edge_friction;
    size_t boundary_edge_count;
    uint32_t boundary_edges[24][2];
    bool scalable_cloth_active;
    bool cloth3d_active;
    CmsCloth3dWorld cloth3d_world;
    ConnectedMechanicsScalableClothRenderView scalable_cloth_view;
    double simulation_time_seconds;
    ConnectedMechanicsTimeDiagnostics time_diagnostics;
    ConnectedMechanicsAdvanceDiagnostics advance_diagnostics;
    bool rigid_edit_mode;
    bool rigid_draft_dirty;
    bool mixed_scene_present;
    bool mixed_scene_current;
    uint64_t mixed_scene_digest;
    ConnectedMechanicsMixedSceneReadback mixed_scene_readback;
    ConnectedMechanicsRigidWorld rigid_world;
    ConnectedMechanicsRigidWorldState rigid_world_state;
    ConnectedMechanicsRigidWorldDiagnostics rigid_world_diagnostics;
    uint32_t rigid_selected_body_index;
    uint32_t rigid_selected_joint_index;
    uint32_t dynamic_selected_node_index;
    uint32_t dynamic_selected_connector_index;
    ConnectedMechanicsDynamicHit dynamic_hover;
    ConnectedMechanicsSpringProperty dynamic_hovered_spring_property;
    ConnectedMechanicsSpringProperty dynamic_dragged_spring_property;
    ConnectedMechanicsWorkspaceControl hovered_control;
    ConnectedMechanicsWorkspaceControl pressed_control;
    bool control_enabled[CONNECTED_MECHANICS_WORKSPACE_CONTROL_COUNT];
    bool dynamic_drag_active;
    ConnectedMechanicsDynamicDragMode dynamic_drag_mode;
    float dynamic_drag_last_x;
    float dynamic_drag_last_y;
    uint32_t dynamic_fixture_collapsed_groups;
    bool dynamic_fixture_original_collapsed;
    bool dynamic_fixture_advanced_collapsed;
    float dynamic_fixture_scroll_y;
    bool dynamic_fixture_scroll_drag_active;
    float dynamic_force_handle_x;
    float dynamic_force_handle_y;
    bool dynamic_force_handle_visible;
    uint32_t dynamic_connection_target_index;
    bool dynamic_connection_available;
    ConnectedMechanicsViewportSnapshot viewport;
} ConnectedMechanicsFrameSnapshot;

typedef struct ConnectedMechanicsRenderDiagnostics {
    uint64_t updates;
    uint64_t derives;
    uint64_t null_submits;
    uint64_t vulkan_submits;
    size_t last_command_count;
    size_t last_text_count;
    CoreError last_derive_code;
    char last_derive_message[CONNECTED_MECHANICS_COMMAND_MESSAGE_CAPACITY];
    bool snapshot_valid;
    bool frame_derived;
} ConnectedMechanicsRenderDiagnostics;

typedef struct ConnectedMechanicsRenderPipelineState {
    ConnectedMechanicsFrameSnapshot snapshot;
    KitRenderContext derive_context;
    KitUiContext derive_ui;
    KitRenderContext vulkan_context;
    ConnectedMechanicsMechanicsVisualFrame mechanics_visual;
    ConnectedMechanicsAnnotationFacts annotation_facts;
    ConnectedMechanicsAnnotationRecords annotation_records;
    ConnectedMechanicsAnnotationPolicy annotation_policy;
    ConnectedMechanicsMeasurementFrame measurements;
    ConnectedMechanicsMeasurementLayout measurement_layout;
    KitRenderCommand commands[CONNECTED_MECHANICS_WORKSPACE_COMMAND_CAPACITY];
    KitRenderCommandBuffer command_buffer;
    char frame_text[CONNECTED_MECHANICS_WORKSPACE_TEXT_CAPACITY]
                   [CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    size_t frame_text_count;
    ConnectedMechanicsRenderDiagnostics diagnostics;
    bool initialized;
    bool vulkan_attached;
} ConnectedMechanicsRenderPipelineState;

#endif
