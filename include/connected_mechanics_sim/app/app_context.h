#ifndef CONNECTED_MECHANICS_SIM_APP_CONTEXT_H
#define CONNECTED_MECHANICS_SIM_APP_CONTEXT_H

#include <stdbool.h>
#include "connected_mechanics_sim/live3d/live3d_ui.h"
#include "connected_mechanics_sim/review/review_types.h"
#include "connected_mechanics_sim/runtime/interactive_window.h"
#include <stddef.h>
#include <stdint.h>
#include "connected_mechanics_sim/world2d/world2d.h"

#include "connected_mechanics_sim/session/session_types.h"
#include "core_sim.h"
#include "connected_mechanics_sim/experiment/experiment.h"
#include "core_trace.h"
#include "connected_mechanics_sim/diagnostics/diagnostics_types.h"
#include "connected_mechanics_sim/mechanics/mechanics_types.h"
#include "connected_mechanics_sim/mechanics/mechanics_world.h"
#include "connected_mechanics_sim/mechanics/mechanics_rigid.h"
#include "connected_mechanics_sim/mechanics/mechanics_scalable_world.h"
#include "connected_mechanics_sim/input/input_types.h"
#include "connected_mechanics_sim/project/project_types.h"
#include "connected_mechanics_sim/runtime/runtime_policy_types.h"
#include "connected_mechanics_sim/runtime/command_types.h"
#include "connected_mechanics_sim/runtime/time_types.h"
#include "connected_mechanics_sim/runtime/advance_types.h"
#include "connected_mechanics_sim/render/backend_types.h"
#include "connected_mechanics_sim/render/render_types.h"
#include "connected_mechanics_sim/render/mechanics_scalable_presentation.h"
#include "connected_mechanics_sim/workspace/workspace_types.h"
#include "connected_mechanics_sim/viewport/viewport_types.h"

#define CONNECTED_MECHANICS_PASS_TRACE_CAPACITY 64u

typedef enum ConnectedMechanicsRunMode {
    CONNECTED_MECHANICS_RUN_MODE_INTERACTIVE = 0,
    CONNECTED_MECHANICS_RUN_MODE_HEADLESS = 1,
    CONNECTED_MECHANICS_RUN_MODE_VULKAN_SMOKE = 2
} ConnectedMechanicsRunMode;

typedef enum ConnectedMechanicsLifecycleStage {
    CONNECTED_MECHANICS_STAGE_BOOTSTRAP = 0,
    CONNECTED_MECHANICS_STAGE_CONFIG_LOAD = 1,
    CONNECTED_MECHANICS_STAGE_STATE_SEED = 2,
    CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT = 3,
    CONNECTED_MECHANICS_STAGE_RUNTIME_START = 4,
    CONNECTED_MECHANICS_STAGE_RUN_LOOP = 5,
    CONNECTED_MECHANICS_STAGE_SHUTDOWN = 6,
    CONNECTED_MECHANICS_STAGE_COUNT = 7
} ConnectedMechanicsLifecycleStage;

typedef struct ConnectedMechanicsAppContext {
    CmsReviewState review;
    struct CmsLive3d *live3d;
    CmsLive3dEditor live3d_editor;
    CoreSimLoopState live3d_parked_loop;
    size_t live3d_preset;
    unsigned live3d_launch,live3d_steps;bool live3d_launch_set;
    double live3d_speed,live3d_stiffness;
    char live3d_output[1024],live3d_input[1024];
    CmsExperimentUi experiment_ui;
    CmsInteractiveWindow interactive_window;
    struct CmsControlHost *control_host;
    bool control_headless;
    int argc;
    char **argv;
    uint32_t viewport_width;
    uint32_t viewport_height;
    uint32_t viewport_review_hold_ms;
    char visual_capture_path[CONNECTED_MECHANICS_PATH_CAPACITY];
    bool viewport_review_visible;
    bool visual_capture_requested;
    bool vulkan_rollout_self_test;
    ConnectedMechanicsRunMode run_mode;
    uint32_t completed_stage_mask;
    ConnectedMechanicsLifecycleStage stage_trace[CONNECTED_MECHANICS_STAGE_COUNT];
    size_t stage_trace_count;
    uint64_t shared_foundation_id;
    ConnectedMechanicsSessionState session;
    CoreSimLoopState sim_loop;
    CoreTraceSession sim_trace;
    CoreSimFrameOutcome last_sim_outcome;
    CoreSimFrameRecord last_sim_record;
    ConnectedMechanicsInputState input;
    ConnectedMechanicsRootState roots;
    ConnectedMechanicsProjectSession project_session;
    ConnectedMechanicsComparison mechanics_comparison;
    ConnectedMechanicsDynamicAssembly dynamic_assembly;
    ConnectedMechanicsDynamicRuntime dynamic_runtime;
    ConnectedMechanicsCompiledWorld dynamic_world;
    ConnectedMechanicsWorldState dynamic_world_state;
    ConnectedMechanicsWorldScratch dynamic_world_scratch;
    ConnectedMechanicsWorldDiagnostics dynamic_world_diagnostics;
    ConnectedMechanicsRigidWorld rigid_world;
    ConnectedMechanicsRigidWorldState rigid_world_state;
    /* Attempt telemetry survives accepted-frame rollback; never checkpointed. */
    CmsCoupledReport coupled_attempt;
    ConnectedMechanicsSessionIdentity coupled_attempt_identity;
    uint64_t coupled_attempt_tick;
    ConnectedMechanicsRigidWorldDiagnostics rigid_world_diagnostics;
    /* Isolated K17 Tier-A source-bound runtime; it never aliases the fixed
     * capacity dynamic or rigid worlds above. */
    ConnectedMechanicsScalableClothWorld scalable_cloth_world;
    ConnectedMechanicsScalableClothRenderPublisher scalable_cloth_publisher;
    uint64_t scalable_cloth_source_digest;
    ConnectedMechanicsRigidWorld rigid_draft_world;
    ConnectedMechanicsMixedScene2D rigid_draft_mixed_scene;
    /* K16-S2 holds a complete generated source candidate apart from both the
     * live world and the K13 rigid-draft snapshot. */
    ConnectedMechanicsMixedScene2D dynamic_draft_mixed_scene;
    ConnectedMechanicsDynamicAssembly dynamic_draft_assembly;
    ConnectedMechanicsDynamicRuntime dynamic_draft_runtime;
    ConnectedMechanicsProjectLaunchRequest project_launch;
    ConnectedMechanicsDiagnosticsState diagnostics;
    ConnectedMechanicsRuntimePolicyState runtime_policy;
    ConnectedMechanicsTimeDiagnostics time_diagnostics;
    ConnectedMechanicsAdvanceDiagnostics advance_diagnostics;
    ConnectedMechanicsCommandSystem command_system;
    ConnectedMechanicsWorkspaceState workspace;
    ConnectedMechanicsBackendState backend;
    ConnectedMechanicsRenderPipelineState render_pipeline;
    ConnectedMechanicsViewportState viewport;
    uint64_t mechanics_substeps_executed;
    uint32_t mechanics_substeps_per_tick;
    uint32_t pass_trace[CONNECTED_MECHANICS_PASS_TRACE_CAPACITY];
    size_t pass_trace_count;
    size_t finalized_trace_samples;
    size_t finalized_trace_markers;
    unsigned int headless_iterations;
    bool config_loaded;
    bool state_seeded;
    bool subsystems_initialized;
    bool runtime_started;
    bool sim_initialized;
    bool trace_initialized;
    bool trace_finalized;
    bool mechanics_published;
    bool dynamic_published;
    bool rigid_published;
    bool scalable_cloth_active;
    CmsWorld2DOwner *world2d_owner;
    CmsWorld2DStepControls world2d_controls;
    CmsWorld2DReport world2d_attempt;
    char world2d_label[80], world2d_launch_preset[80], world2d_preset_id[40];
    bool cloth3d_active;
    CmsCloth3dWorld cloth3d_world;
    bool scalable_cloth_diagnostics_requested;
    bool rigid_edit_mode;
    bool rigid_draft_dirty;
    bool rigid_draft_mixed_scene_present;
    uint64_t rigid_draft_mixed_scene_digest;
    bool dynamic_edit_mode;
    bool dynamic_draft_dirty;
    bool dynamic_draft_mixed_scene_present;
    uint64_t dynamic_draft_base_mixed_scene_digest;
    bool shutdown_complete;
} ConnectedMechanicsAppContext;

void connected_mechanics_sim_app_context_init(
    ConnectedMechanicsAppContext *context);
bool connected_mechanics_sim_app_stage_completed(
    const ConnectedMechanicsAppContext *context,
    ConnectedMechanicsLifecycleStage stage);
void connected_mechanics_sim_app_record_stage(
    ConnectedMechanicsAppContext *context,
    ConnectedMechanicsLifecycleStage stage);
const char *connected_mechanics_sim_lifecycle_stage_name(
    ConnectedMechanicsLifecycleStage stage);

#endif
