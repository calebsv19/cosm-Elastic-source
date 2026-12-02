#ifndef CONNECTED_MECHANICS_SIM_WORKSPACE_TYPES_H
#define CONNECTED_MECHANICS_SIM_WORKSPACE_TYPES_H

#include <stdbool.h>
#include "connected_mechanics_sim/ui/ordinary_controls.h"
#include <stddef.h>
#include <stdint.h>

#include "core_pane.h"
#include "kit_pane.h"
#include "kit_render.h"
#include "kit_ui.h"

#define CONNECTED_MECHANICS_WORKSPACE_NODE_COUNT 9u
#define CONNECTED_MECHANICS_WORKSPACE_PANE_COUNT 5u
#define CONNECTED_MECHANICS_WORKSPACE_SPLITTER_COUNT 4u
#define CONNECTED_MECHANICS_WORKSPACE_COMMAND_CAPACITY 2048u
#define CONNECTED_MECHANICS_WORKSPACE_TEXT_CAPACITY 192u
#define CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH 96u
#define CONNECTED_MECHANICS_WORKSPACE_CONTROL_COUNT 8u
#define CONNECTED_MECHANICS_FIXTURE_LIST_TOP_OFFSET_PX 100.0f
#define CONNECTED_MECHANICS_FIXTURE_LIST_ROW_HEIGHT_PX 24.0f
#define CONNECTED_MECHANICS_FIXTURE_LIST_BOTTOM_RESERVE_PX 34.0f

typedef enum ConnectedMechanicsPaneId {
    CONNECTED_MECHANICS_PANE_TOP = 1,
    CONNECTED_MECHANICS_PANE_LEFT = 2,
    CONNECTED_MECHANICS_PANE_CENTER = 3,
    CONNECTED_MECHANICS_PANE_RIGHT = 4,
    CONNECTED_MECHANICS_PANE_BOTTOM = 5
} ConnectedMechanicsPaneId;

typedef enum ConnectedMechanicsWorkspaceControl {
    CONNECTED_MECHANICS_WORKSPACE_CONTROL_NONE = -1,
    CONNECTED_MECHANICS_WORKSPACE_CONTROL_PLAY_PAUSE = 0,
    CONNECTED_MECHANICS_WORKSPACE_CONTROL_STEP = 1,
    CONNECTED_MECHANICS_WORKSPACE_CONTROL_RESET = 2,
    CONNECTED_MECHANICS_WORKSPACE_CONTROL_EDIT = 3,
    CONNECTED_MECHANICS_WORKSPACE_CONTROL_APPLY = 4,
    CONNECTED_MECHANICS_WORKSPACE_CONTROL_REVERT = 5,
    CONNECTED_MECHANICS_WORKSPACE_CONTROL_SAVE = 6,
    CONNECTED_MECHANICS_WORKSPACE_CONTROL_DIAGNOSTICS = 7
} ConnectedMechanicsWorkspaceControl;

typedef enum ConnectedMechanicsDiagnosticsOverlayMode {
    CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_OFF = 0,
    CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_CONSTRAINTS = 1,
    CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_CONTACTS = 2,
    CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_MOTION = 3,
    CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_SOLVER = 4,
    CONNECTED_MECHANICS_DIAGNOSTICS_OVERLAY_MODE_COUNT = 5
} ConnectedMechanicsDiagnosticsOverlayMode;

typedef enum ConnectedMechanicsDynamicHitKind {
    CONNECTED_MECHANICS_DYNAMIC_HIT_NONE = 0,
    CONNECTED_MECHANICS_DYNAMIC_HIT_NODE = 1,
    CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTOR = 2,
    CONNECTED_MECHANICS_DYNAMIC_HIT_LOAD_HANDLE = 3,
    CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTION_HANDLE = 4,
    CONNECTED_MECHANICS_DYNAMIC_HIT_CONNECTION_HANDLE_DISABLED = 5
} ConnectedMechanicsDynamicHitKind;

typedef struct ConnectedMechanicsDynamicHit {
    ConnectedMechanicsDynamicHitKind kind;
    uint32_t index;
} ConnectedMechanicsDynamicHit;

typedef enum ConnectedMechanicsDynamicDragMode {
    CONNECTED_MECHANICS_DYNAMIC_DRAG_NONE = 0,
    CONNECTED_MECHANICS_DYNAMIC_DRAG_MOVE_NODE = 1,
    CONNECTED_MECHANICS_DYNAMIC_DRAG_LOAD = 2,
    CONNECTED_MECHANICS_DYNAMIC_DRAG_CONNECT = 3
} ConnectedMechanicsDynamicDragMode;

typedef enum ConnectedMechanicsSpringProperty {
    CONNECTED_MECHANICS_SPRING_PROPERTY_NONE = -1,
    CONNECTED_MECHANICS_SPRING_PROPERTY_REST_LENGTH = 0,
    CONNECTED_MECHANICS_SPRING_PROPERTY_STIFFNESS = 1,
    CONNECTED_MECHANICS_SPRING_PROPERTY_DAMPING = 2,
    CONNECTED_MECHANICS_SPRING_PROPERTY_COUNT = 3
} ConnectedMechanicsSpringProperty;

typedef struct ConnectedMechanicsWorkspaceDiagnostics {
    uint64_t layout_revision;
    uint64_t rendered_frames;
    size_t last_command_count;
    size_t last_text_count;
} ConnectedMechanicsWorkspaceDiagnostics;

typedef struct ConnectedMechanicsWorkspaceState {
    CmsOrdinaryControls ordinary;
    CorePaneNode nodes[CONNECTED_MECHANICS_WORKSPACE_NODE_COUNT];
    CorePaneLeafRect panes[CONNECTED_MECHANICS_WORKSPACE_PANE_COUNT];
    CorePaneSplitterHit splitter_hits[CONNECTED_MECHANICS_WORKSPACE_SPLITTER_COUNT];
    uint32_t pane_count;
    uint32_t splitter_count;
    CorePaneRect bounds;
    KitPaneSplitterInteraction splitter;
    KitPaneStyle pane_style;
    KitRenderContext render_context;
    KitUiContext ui_context;
    KitRenderCommand commands[CONNECTED_MECHANICS_WORKSPACE_COMMAND_CAPACITY];
    KitRenderCommandBuffer command_buffer;
    char frame_text[CONNECTED_MECHANICS_WORKSPACE_TEXT_CAPACITY]
                   [CONNECTED_MECHANICS_WORKSPACE_TEXT_LENGTH];
    size_t frame_text_count;
    ConnectedMechanicsWorkspaceDiagnostics diagnostics;
    uint32_t selected_experiment_index;
    uint32_t dynamic_selected_node_index;
    uint32_t dynamic_selected_connector_index;
    uint32_t rigid_selected_body_index;
    uint32_t rigid_selected_joint_index;
    ConnectedMechanicsDynamicHit dynamic_hover;
    ConnectedMechanicsSpringProperty dynamic_hovered_spring_property;
    ConnectedMechanicsSpringProperty dynamic_dragged_spring_property;
    ConnectedMechanicsWorkspaceControl hovered_control;
    ConnectedMechanicsWorkspaceControl pressed_control;
    float dynamic_drag_last_x;
    float dynamic_drag_last_y;
    uint32_t dynamic_connection_target_index;
    bool dynamic_connection_available;
    ConnectedMechanicsDynamicDragMode dynamic_drag_mode;
    bool dynamic_drag_active;
    /* Catalogue disclosure is workspace-only view state.  It never changes the
     * selected source, compiled world, or project persistence contract. */
    uint32_t dynamic_fixture_collapsed_groups;
    bool dynamic_fixture_original_collapsed;
    bool dynamic_fixture_advanced_collapsed;
    float dynamic_fixture_scroll_y;
    float dynamic_fixture_scroll_drag_offset_y;
    bool dynamic_fixture_scroll_drag_active;
    bool empty_project;
    bool diagnostics_visible;
    ConnectedMechanicsDiagnosticsOverlayMode diagnostics_overlay_mode;
    bool initialized;
} ConnectedMechanicsWorkspaceState;

#endif
