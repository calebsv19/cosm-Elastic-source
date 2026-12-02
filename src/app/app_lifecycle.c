#include "connected_mechanics_sim/live3d/live3d.h"
#include "connected_mechanics_sim/review/review.h"
#include "connected_mechanics_sim/review/review3d.h"
#include "connected_mechanics_sim/app/app.h"
#include "connected_mechanics_sim/control/control.h"
#include "connected_mechanics_sim/diagnostics/diagnostics.h"
#include "connected_mechanics_sim/input/input.h"
#include "connected_mechanics_sim/project/project.h"
#include "connected_mechanics_sim/mechanics/mechanics.h"
#include "connected_mechanics_sim/runtime/runtime.h"
#include "connected_mechanics_sim/runtime/runtime_policy.h"
#include "connected_mechanics_sim/runtime/sim_runtime.h"
#include "connected_mechanics_sim/runtime/scalable_cloth_session.h"
#include "connected_mechanics_sim/render/backend.h"
#include "connected_mechanics_sim/render/backend_rollout.h"
#include "connected_mechanics_sim/render/render_pipeline.h"
#include "connected_mechanics_sim/workspace/workspace.h"
#include "connected_mechanics_sim/viewport/viewport.h"

#include "connected_mechanics_sim/runtime/world2d_session.h"
#include "connected_mechanics_sim/world2d/world2d_presets.h"
#include <stdio.h>
#include <string.h>

static ConnectedMechanicsResult require_stage(
    const ConnectedMechanicsAppContext *context,
    ConnectedMechanicsLifecycleStage required,
    ConnectedMechanicsLifecycleStage current) {
    if (!connected_mechanics_sim_app_stage_completed(context, required)) {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_STAGE_ORDER,
            current,
            "required predecessor stage has not completed");
    }
    return connected_mechanics_sim_result_ok(current);
}

static bool copy_launch_path(
    char *destination,
    size_t capacity,
    const char *source) {
    int written;
    if (destination == NULL || capacity == 0u || source == NULL) {
        return false;
    }
    written = snprintf(destination, capacity, "%s", source);
    return written >= 0 && (size_t)written < capacity;
}

ConnectedMechanicsResult connected_mechanics_sim_app_bootstrap(
    ConnectedMechanicsAppContext *context,
    int argc,
    char **argv) {
    int index;
    if (context == NULL || argc < 0 || (argc > 0 && argv == NULL)) {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_BOOTSTRAP,
            "invalid launch arguments");
    }

    context->argc = argc;
    context->argv = argv;
    for (index = 1; index < argc; ++index) {
        if (strcmp(argv[index], "--control-headless") == 0) {
            context->run_mode=CONNECTED_MECHANICS_RUN_MODE_HEADLESS;
            context->control_headless=true;
        } else if (strcmp(argv[index], "--interactive") == 0) {
            context->run_mode = CONNECTED_MECHANICS_RUN_MODE_INTERACTIVE;
        } else if(strcmp(argv[index],"--live-3d-preset")==0&&index+1<argc){char extra;unsigned p;if(sscanf(argv[++index],"%u%c",&p,&extra)!=1||p>=CMS_LIVE3D_PRESETS)return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_BOOTSTRAP,"Live3D preset must be0..10");context->live3d_launch=p;context->live3d_launch_set=true;
        } else if(strcmp(argv[index],"--live-3d-steps")==0&&index+1<argc){char extra;if(sscanf(argv[++index],"%u%c",&context->live3d_steps,&extra)!=1||context->live3d_steps>1000000)return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_BOOTSTRAP,"Live3D steps must be0..1000000");
        } else if((strcmp(argv[index],"--live-3d-speed")==0||strcmp(argv[index],"--live-3d-stiffness")==0)&&index+1<argc){bool speed=strcmp(argv[index],"--live-3d-speed")==0;char extra;double value;if(sscanf(argv[++index],"%lf%c",&value,&extra)!=1||!(value>0)||value>(speed?1:4)||value<(speed?.02:.25))return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_BOOTSTRAP,"Live3D parameter outside range");if(speed)context->live3d_speed=value;else context->live3d_stiffness=value;
        } else if(strcmp(argv[index],"--live-3d-open")==0&&index+1<argc){if(!copy_launch_path(context->live3d_input,sizeof(context->live3d_input),argv[++index]))return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_BOOTSTRAP,"Live3D input path too long");
        } else if(strcmp(argv[index],"--live-3d-save")==0&&index+1<argc){if(!copy_launch_path(context->live3d_output,sizeof(context->live3d_output),argv[++index]))return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_BOOTSTRAP,"Live3D save path too long");
        } else if(strcmp(argv[index],"--review-3d-compare")==0){context->review.launch_compare=true;
        } else if(strcmp(argv[index],"--review-3d-run")==0&&index+1<argc){
            char extra;unsigned run;if(sscanf(argv[++index],"%u%c",&run,&extra)!=1||run>=8)return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_BOOTSTRAP,"3D run must be0..7");context->review.launch_run=run;
        } else if(strcmp(argv[index],"--review-3d")==0&&index+1<argc){
            if(!copy_launch_path(context->review.catalog3d,1024,argv[++index]))return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_BOOTSTRAP,"3D catalog path too long");
        } else if(strcmp(argv[index],"--review-sample")==0&&index+1<argc) {
            char extra;unsigned sample;
            if(sscanf(argv[++index],"%u%c",&sample,&extra)!=1||sample>=CMS_REVIEW_SAMPLES)
                return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
                    CONNECTED_MECHANICS_STAGE_BOOTSTRAP,"review sample is outside 0..4095");
            context->review.launch_index=sample;
        } else if ((strcmp(argv[index],"--review-result")==0||strcmp(argv[index],"--review-request")==0||
                    strcmp(argv[index],"--review-set")==0||strcmp(argv[index],"--review-worker")==0||strcmp(argv[index],"--review-compare")==0||
                    strcmp(argv[index],"--review-compare-request")==0)&&index+1<argc) {
            char *out=strcmp(argv[index],"--review-set")==0?context->review.set_path:
                strcmp(argv[index],"--review-result")==0?context->review.bundle:
                strcmp(argv[index],"--review-request")==0?context->review.request:
                strcmp(argv[index],"--review-worker")==0?context->review.worker:
                strcmp(argv[index],"--review-compare")==0?context->review.compare:context->review.compare_request;
            if(!copy_launch_path(out,1024,argv[++index]))return connected_mechanics_sim_result_error(
                CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_BOOTSTRAP,"review path too long");
        } else if (strcmp(argv[index], "--world-preset") == 0 && index+1<argc) {
            ++index;
            if(!copy_launch_path(context->world2d_launch_preset,sizeof(context->world2d_launch_preset),argv[index]))return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_BOOTSTRAP,"world preset ID too long");
        } else if (strcmp(argv[index], "--headless") == 0) {
            context->run_mode = CONNECTED_MECHANICS_RUN_MODE_HEADLESS;
        } else if (strcmp(argv[index], "--cloth-diagnostics") == 0) {
            context->run_mode = CONNECTED_MECHANICS_RUN_MODE_HEADLESS;
            context->scalable_cloth_diagnostics_requested = true;
        } else if (strcmp(argv[index], "--vulkan-smoke") == 0) {
            context->run_mode = CONNECTED_MECHANICS_RUN_MODE_VULKAN_SMOKE;
        } else if (strcmp(argv[index], "--vulkan-rollout-self-test") == 0) {
            context->run_mode = CONNECTED_MECHANICS_RUN_MODE_VULKAN_SMOKE;
            context->vulkan_rollout_self_test = true;
        } else if (strcmp(argv[index], "--viewport-review") == 0) {
            context->run_mode = CONNECTED_MECHANICS_RUN_MODE_VULKAN_SMOKE;
            context->viewport_review_visible = true;
        } else if (strcmp(argv[index], "--viewport-size") == 0 &&
                   index + 1 < argc) {
            unsigned int width;
            unsigned int height;
            index += 1;
            if (sscanf(argv[index], "%ux%u", &width, &height) != 2 ||
                width < 480u || height < 320u) {
                return connected_mechanics_sim_result_error(
                    CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
                    CONNECTED_MECHANICS_STAGE_BOOTSTRAP,
                    "invalid --viewport-size; expected WIDTHxHEIGHT at least 480x320");
            }
            context->viewport_width = width;
            context->viewport_height = height;
        } else if (strcmp(argv[index], "--viewport-review-hold-ms") == 0 &&
                   index + 1 < argc) {
            unsigned int hold_ms;
            index += 1;
            if (sscanf(argv[index], "%u", &hold_ms) != 1 ||
                hold_ms < 1000u || hold_ms > 120000u) {
                return connected_mechanics_sim_result_error(
                    CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
                    CONNECTED_MECHANICS_STAGE_BOOTSTRAP,
                    "viewport review hold must be 1000..120000 milliseconds");
            }
            context->viewport_review_hold_ms = hold_ms;
        } else if (strcmp(argv[index], "--capture-frame") == 0 &&
                   index + 1 < argc) {
            index += 1;
            if (!copy_launch_path(
                    context->visual_capture_path,
                    sizeof(context->visual_capture_path),
                    argv[index])) {
                return connected_mechanics_sim_result_error(
                    CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
                    CONNECTED_MECHANICS_STAGE_BOOTSTRAP,
                    "capture-frame path exceeds capacity");
            }
            context->visual_capture_requested = true;
        } else if ((strcmp(argv[index], "--runtime-root") == 0 ||
                    strcmp(argv[index], "--input-root") == 0 ||
                    strcmp(argv[index], "--output-root") == 0 ||
                    strcmp(argv[index], "--project-root") == 0) &&
                   index + 1 < argc) {
            ConnectedMechanicsRootKind kind =
                CONNECTED_MECHANICS_ROOT_RUNTIME;
            if (strcmp(argv[index], "--input-root") == 0) {
                kind = CONNECTED_MECHANICS_ROOT_INPUT;
            } else if (strcmp(argv[index], "--output-root") == 0) {
                kind = CONNECTED_MECHANICS_ROOT_OUTPUT;
            } else if (strcmp(argv[index], "--project-root") == 0) {
                kind = CONNECTED_MECHANICS_ROOT_PROJECT;
            }
            index += 1;
            if (!connected_mechanics_sim_root_set(
                    &context->roots,
                    kind,
                    argv[index])) {
                return connected_mechanics_sim_result_error(
                    CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
                    CONNECTED_MECHANICS_STAGE_BOOTSTRAP,
                    "root override exceeds path capacity");
            }
        } else if (strcmp(argv[index], "--new-project") == 0) {
            context->project_launch.new_project = true;
        } else if (strcmp(argv[index], "--open-project") == 0 &&
                   index + 1 < argc) {
            index += 1;
            if (!copy_launch_path(
                    context->project_launch.open_path,
                    sizeof(context->project_launch.open_path),
                    argv[index])) {
                return connected_mechanics_sim_result_error(
                    CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
                    CONNECTED_MECHANICS_STAGE_BOOTSTRAP,
                    "open-project path exceeds capacity");
            }
        } else if (strcmp(argv[index], "--save-project") == 0) {
            context->project_launch.save_project = true;
        } else if (strcmp(argv[index], "--save-project-as") == 0 &&
                   index + 1 < argc) {
            index += 1;
            if (!copy_launch_path(
                    context->project_launch.save_as_path,
                    sizeof(context->project_launch.save_as_path),
                    argv[index])) {
                return connected_mechanics_sim_result_error(
                    CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
                    CONNECTED_MECHANICS_STAGE_BOOTSTRAP,
                    "save-project-as path exceeds capacity");
            }
        } else if (strcmp(argv[index], "--print-config") == 0) {
            context->diagnostics.request.print_config = true;
        } else if (strcmp(argv[index], "--self-test") == 0) {
            context->diagnostics.request.self_test = true;
        } else if ((strcmp(argv[index], "--run-record") == 0 ||
                    strcmp(argv[index], "--trace-output") == 0) &&
                   index + 1 < argc) {
            char *destination =
                strcmp(argv[index], "--run-record") == 0
                    ? context->diagnostics.request.run_record_path
                    : context->diagnostics.request.trace_output_path;
            index += 1;
            if (!connected_mechanics_sim_diagnostics_set_path(
                    destination,
                    CONNECTED_MECHANICS_PATH_CAPACITY,
                    argv[index])) {
                return connected_mechanics_sim_result_error(
                    CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
                    CONNECTED_MECHANICS_STAGE_BOOTSTRAP,
                    "diagnostics output path exceeds capacity");
            }
        } else {
            return connected_mechanics_sim_result_error(
                CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
                CONNECTED_MECHANICS_STAGE_BOOTSTRAP,
                "unknown command-line argument");
        }
    }
    if (context->project_launch.new_project &&
        context->project_launch.open_path[0] != '\0') {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_BOOTSTRAP,
            "--new-project and --open-project are mutually exclusive");
    }
    if (context->project_launch.save_project &&
        context->project_launch.save_as_path[0] != '\0') {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_BOOTSTRAP,
            "--save-project and --save-project-as are mutually exclusive");
    }
    if (context->diagnostics.request.self_test) {
        if (context->run_mode == CONNECTED_MECHANICS_RUN_MODE_VULKAN_SMOKE) {
            return connected_mechanics_sim_result_error(
                CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
                CONNECTED_MECHANICS_STAGE_BOOTSTRAP,
                "--self-test is a headless-only operation");
        }
        context->run_mode = CONNECTED_MECHANICS_RUN_MODE_HEADLESS;
    }
    if (context->visual_capture_requested &&
        context->run_mode != CONNECTED_MECHANICS_RUN_MODE_VULKAN_SMOKE) {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_BOOTSTRAP,
            "--capture-frame requires --vulkan-smoke or --viewport-review");
    }

    connected_mechanics_sim_app_record_stage(
        context,
        CONNECTED_MECHANICS_STAGE_BOOTSTRAP);
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_BOOTSTRAP);
}

ConnectedMechanicsResult connected_mechanics_sim_app_config_load(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsResult result = require_stage(
        context,
        CONNECTED_MECHANICS_STAGE_BOOTSTRAP,
        CONNECTED_MECHANICS_STAGE_CONFIG_LOAD);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        return result;
    }
    {
        ConnectedMechanicsProjectResult root_result =
            connected_mechanics_sim_roots_validate(&context->roots, false);
        if (root_result.code != CONNECTED_MECHANICS_PROJECT_OK) {
            return connected_mechanics_sim_result_error(
                CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
                CONNECTED_MECHANICS_STAGE_CONFIG_LOAD,
                root_result.message);
        }
    }
    result = connected_mechanics_sim_diagnostics_validate_request(context);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        return result;
    }
    context->config_loaded = true;
    connected_mechanics_sim_app_record_stage(
        context,
        CONNECTED_MECHANICS_STAGE_CONFIG_LOAD);
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_CONFIG_LOAD);
}

ConnectedMechanicsResult connected_mechanics_sim_app_state_seed(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsResult result = require_stage(
        context,
        CONNECTED_MECHANICS_STAGE_CONFIG_LOAD,
        CONNECTED_MECHANICS_STAGE_STATE_SEED);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        return result;
    }
    if (!connected_mechanics_sim_project_session_initialize(
            &context->project_session,
            &context->roots) ||
        connected_mechanics_sim_project_new(
            &context->project_session,
            "untitled").code != CONNECTED_MECHANICS_PROJECT_OK) {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_STATE_SEED,
            "empty project seed failed");
    }
    if (!connected_mechanics_sim_model_seed_four_beams(
            &context->project_session.document.mechanics_model)) {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_STATE_SEED,
            "M1 four-beam project seed failed");
    }
    if (!connected_mechanics_sim_dynamic_assembly_seed_vertical_spring_weight(
            &context->dynamic_assembly) ||
        !connected_mechanics_sim_world_runtime_reset(
            &context->dynamic_assembly,
            &context->dynamic_world,
            &context->dynamic_world_state,
            &context->dynamic_world_scratch,
            &context->dynamic_runtime,
            &context->dynamic_world_diagnostics)) {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_STATE_SEED,
            "M2 spring-weight project seed failed");
    }
    context->project_session.document.dynamic_assembly = context->dynamic_assembly;
    context->project_session.document.scene_count =
        (uint32_t)context->project_session.document.mechanics_model.node_count;
    context->project_session.document.experiment_count =
        (uint32_t)context->project_session.document.mechanics_model.experiment_count;
    context->project_session.dirty = true;
    context->dynamic_published = true;
    context->state_seeded = true;
    connected_mechanics_sim_app_record_stage(
        context,
        CONNECTED_MECHANICS_STAGE_STATE_SEED);
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_STATE_SEED);
}

ConnectedMechanicsResult connected_mechanics_sim_app_subsystems_init(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsResult result = require_stage(
        context,
        CONNECTED_MECHANICS_STAGE_STATE_SEED,
        CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        return result;
    }
    result = connected_mechanics_sim_control_initialize(context);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        return result;
    }
    if (!connected_mechanics_sim_runtime_policy_initialize(context) ||
        !connected_mechanics_sim_input_initialize(context) ||
        !connected_mechanics_sim_workspace_initialize(context) ||
        !connected_mechanics_sim_viewport_initialize(context) ||
        !connected_mechanics_sim_render_pipeline_initialize(context)) {
        connected_mechanics_sim_render_pipeline_shutdown(context);
        connected_mechanics_sim_viewport_shutdown(context);
        connected_mechanics_sim_workspace_shutdown(context);
        (void)connected_mechanics_sim_control_shutdown(context);
        connected_mechanics_sim_runtime_policy_shutdown(context);
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT,
            "input/runtime policy initialization failed");
    }
    if (context->run_mode != CONNECTED_MECHANICS_RUN_MODE_HEADLESS &&
        !connected_mechanics_sim_backend_initialize(
            context,
            context->viewport_width,
            context->viewport_height,
            true,
            context->run_mode == CONNECTED_MECHANICS_RUN_MODE_VULKAN_SMOKE &&
                !context->viewport_review_visible)) {
        connected_mechanics_sim_render_pipeline_shutdown(context);
        connected_mechanics_sim_viewport_shutdown(context);
        connected_mechanics_sim_workspace_shutdown(context);
        (void)connected_mechanics_sim_control_shutdown(context);
        connected_mechanics_sim_runtime_policy_shutdown(context);
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT,
            context->backend.diagnostics.message);
    }
    if (context->run_mode != CONNECTED_MECHANICS_RUN_MODE_HEADLESS &&
        !connected_mechanics_sim_render_pipeline_attach_vulkan(context)) {
        connected_mechanics_sim_backend_shutdown(context);
        connected_mechanics_sim_render_pipeline_shutdown(context);
        connected_mechanics_sim_viewport_shutdown(context);
        connected_mechanics_sim_workspace_shutdown(context);
        (void)connected_mechanics_sim_control_shutdown(context);
        connected_mechanics_sim_runtime_policy_shutdown(context);
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
            CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT,
            "RS1 Vulkan attachment failed");
    }
    context->subsystems_initialized = true;
    connected_mechanics_sim_app_record_stage(
        context,
        CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT);
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_SUBSYSTEMS_INIT);
}

ConnectedMechanicsResult connected_mechanics_sim_app_run_loop(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsResult result = require_stage(
        context,
        CONNECTED_MECHANICS_STAGE_RUNTIME_START,
        CONNECTED_MECHANICS_STAGE_RUN_LOOP);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        return result;
    }
    if((context->live3d_steps||context->live3d_speed!=0||context->live3d_stiffness!=0||context->live3d_output[0])&&!context->live3d_launch_set&&!context->live3d_input[0])return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_RUN_LOOP,"Live3D options require a live preset or restart");
    {
        ConnectedMechanicsProjectResult project_result =
            connected_mechanics_sim_project_execute_launch(context);
        if (project_result.code != CONNECTED_MECHANICS_PROJECT_OK) {
            return connected_mechanics_sim_result_error(
                CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                project_result.message);
        }
    }
    if(context->world2d_launch_preset[0]){
        size_t index=0;for(;index<cms_world2d_preset_count();index++)if(strcmp(cms_world2d_preset_at(index)->id,context->world2d_launch_preset)==0)break;
        if(index==cms_world2d_preset_count()||!cms_world2d_native_select(context,index))return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_RUN_LOOP,"invalid or blocked --world-preset");
    }
    if(context->live3d_launch_set||context->live3d_input[0]){
        connected_mechanics_sim_control_pause(context);
        if(context->review.catalog3d[0]||context->review.bundle[0]||context->review.set_path[0]||(context->live3d_launch_set&&context->live3d_input[0])||!(context->live3d_input[0]?cms_live3d_open(context,context->live3d_input):cms_live3d_select(context,context->live3d_launch)))return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_RUN_LOOP,"Live3D launch conflicts with review or source admission");
        if(context->live3d_speed!=0||context->live3d_stiffness!=0){CmsLive3dParams p=cms_live3d_params(context->live3d_launch);if(context->live3d_speed!=0)p.speed=context->live3d_speed;if(context->live3d_stiffness!=0)p.stiffness=context->live3d_stiffness;if(context->live3d_input[0]||!cms_live3d_reconfigure(context,p))return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_RUN_LOOP,"Parameter overrides require a new live preset");}
        if(context->run_mode==CONNECTED_MECHANICS_RUN_MODE_HEADLESS){
            for(unsigned i=0;i<context->live3d_steps;i++){connected_mechanics_sim_control_request_single_step(context);cms_live3d_advance(context);if(context->command_system.run_state==CONNECTED_MECHANICS_RUN_FAULTED)break;}
            CmsLive3dView live;cms_live3d_view(context->live3d,&live);CmsLive3dMaterial material=cms_live3d_material(live.params);printf("CMS_LIVE3D_MATERIAL stretch_n_m=%.17g shear_n_m=%.17g bending_nm=%.17g damping_per_s=%.17g\n",material.stretch_n_m,material.shear_n_m,material.bending_nm,material.damping_per_s);printf("CMS_LIVE3D_DEMO kind=%u tip_m=%.17g stretch_strain=%.17g shear_strain=%.17g bend_rad=%.17g damping_loss_j=%.17g guidance=%s\n",live.params.material_demo,live.tip_displacement_m,live.stretch_strain,live.shear_strain,live.bend_rad,live.damping_loss_j,cms_live3d_stability(live.params));printf("CMS_LIVE3D_SUPPORT enabled=%d contact_hz=%u x_m=%.17g z_m=%.17g centre_distance_m=%.17g force_n=%.17g trial_penetration_m=%.17g correction_work_j=%.17g pair_loss_j=%.17g ledger_j=%.17g\n",live.params.supported,60*live.params.contact_substeps,live.sample.sphere[0],live.sample.sphere[2],live.centre_distance_m,live.support_force_n,live.penetration_m,live.correction_work_j,live.pair_loss_j,live.system_ledger_j);printf("CMS_LIVE3D_FLIGHT gravity_mps2=%.17g drop_height_m=%.17g rigid_energy_j=%.17g gravity_work_j=%.17g notice=%s\n",live.params.gravity_mps2,live.params.drop_height_m,live.rigid_energy_j,live.gravity_work_j,live.notice);printf("CMS_LIVE3D_CONTACT enabled=%d adjacent=%d patch=%d triangle=%u feature=%s overlaps=%u gap_m=%.17g impulse_ns=%.17g work_j=%.17g normal_speed_before_mps=%.17g normal_speed_after_mps=%.17g\n",live.params.contact,live.params.adjacent,live.params.patch,live.triangle,live.feature_key[0]?live.feature_key:"unqueried",live.candidates,live.sample.gap,live.sample.impulse,live.sample.window_work,live.closing_before,live.closing_after);
            bool saved=!context->live3d_output[0]||cms_live3d_save(context->live3d,context->live3d_output);
            printf("CMS_LIVE3D status=%s ticks=%llu time_s=%.17g fresh_solver=1 saved=%d\n",context->command_system.run_state==CONNECTED_MECHANICS_RUN_FAULTED?"refused":"ok",(unsigned long long)context->sim_loop.tick_index,context->sim_loop.simulation_time_seconds,saved?1:0);
            return saved&&context->command_system.run_state!=CONNECTED_MECHANICS_RUN_FAULTED?connected_mechanics_sim_result_ok(CONNECTED_MECHANICS_STAGE_RUN_LOOP):connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,CONNECTED_MECHANICS_STAGE_RUN_LOOP,"Live3D step/save refused");
        }
    }
    if(context->review.catalog3d[0]) {
        if(context->run_mode==CONNECTED_MECHANICS_RUN_MODE_HEADLESS||context->review.bundle[0]||context->review.set_path[0]||!cms_review3d_open(context,context->review.catalog3d))return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_RUN_LOOP,context->review.message);
        if(context->review.launch_run>=context->review.library_count)return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_RUN_LOOP,"3D run exceeds catalog");
        cms_review3d_select(context,context->review.launch_run);if(context->review.launch_compare)cms_review3d_compare(context);
    }
    if(context->review.set_path[0]) {
        if(context->review.bundle[0]||context->review.compare[0]||context->run_mode==CONNECTED_MECHANICS_RUN_MODE_HEADLESS)
            return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
                CONNECTED_MECHANICS_STAGE_RUN_LOOP,"--review-set requires native mode and cannot mix individual review inputs");
        if(!cms_review_open_set(context,context->review.set_path))return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_RUN_LOOP,context->review.message);
    }
    if(context->review.bundle[0]) {
        if(context->run_mode==CONNECTED_MECHANICS_RUN_MODE_HEADLESS)return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_RUN_LOOP,
            "Saved-result review uses the native client; use connected_review.py for headless verification");
        if(!context->review.request[0]||!cms_review_open(context,context->review.bundle,context->review.request,false))
            return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
                CONNECTED_MECHANICS_STAGE_RUN_LOOP,context->review.message);
        if(context->review.compare[0]&&(!context->review.compare_request[0]||
            !cms_review_open(context,context->review.compare,context->review.compare_request,true)))
            return connected_mechanics_sim_result_error(CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
                CONNECTED_MECHANICS_STAGE_RUN_LOOP,context->review.message);
    }
    if(context->review.active) {
        if(context->review.launch_index>=context->review.runs[0]->count)return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,CONNECTED_MECHANICS_STAGE_RUN_LOOP,"review sample exceeds recorded samples");
        cms_review_seek(context,context->review.launch_index);
    }
    if(context->control_headless) {
        result=cms_control_run_headless(context);
        if(connected_mechanics_sim_result_is_ok(result))connected_mechanics_sim_app_record_stage(context,CONNECTED_MECHANICS_STAGE_RUN_LOOP);
        return result;
    }
    if (context->run_mode == CONNECTED_MECHANICS_RUN_MODE_VULKAN_SMOKE) {
        unsigned int frame_index;
        if (context->vulkan_rollout_self_test) {
            if (!connected_mechanics_sim_vulkan_rollout_run(context)) {
                return connected_mechanics_sim_result_error(
                    CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                    CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                    "Vulkan rollout self-test failed");
            }
            goto vulkan_run_complete;
        }
        for (frame_index = 0u; frame_index < 3u; ++frame_index) {
            /*
             * Warm the swapchain and TTF caches before asking vk_renderer to
             * read back the final pre-recreate proof frame.
             */
            if (frame_index == 2u &&
                context->visual_capture_requested &&
                vk_renderer_request_capture(
                    &context->backend.renderer,
                    context->visual_capture_path) != VK_SUCCESS) {
                return connected_mechanics_sim_result_error(
                    CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                    CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                    "Vulkan frame capture request failed");
            }
            if (!connected_mechanics_sim_render_update(
                    context,
                    context->viewport_width,
                    context->viewport_height) ||
                !connected_mechanics_sim_render_derive(context) ||
                !connected_mechanics_sim_render_submit(
                    context,
                    CONNECTED_MECHANICS_RENDER_SUBMIT_VULKAN)) {
                return connected_mechanics_sim_result_error(
                    CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                    CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                    context->backend.diagnostics.message);
            }
        }
        if (!connected_mechanics_sim_backend_recreate(context) ||
            !connected_mechanics_sim_render_update(
                context,
                context->viewport_width,
                context->viewport_height) ||
            !connected_mechanics_sim_render_derive(context) ||
            !connected_mechanics_sim_render_submit(
                context,
                CONNECTED_MECHANICS_RENDER_SUBMIT_VULKAN)) {
            return connected_mechanics_sim_result_error(
                CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                context->backend.diagnostics.message);
        }
        connected_mechanics_sim_render_pipeline_detach_vulkan(context);
        connected_mechanics_sim_backend_shutdown(context);
        if (!connected_mechanics_sim_backend_initialize(
                context,
                context->viewport_width,
                context->viewport_height,
                true,
                !context->viewport_review_visible) ||
            !connected_mechanics_sim_render_pipeline_attach_vulkan(context) ||
            !connected_mechanics_sim_render_update(
                context,
                context->viewport_width,
                context->viewport_height) ||
            !connected_mechanics_sim_render_derive(context) ||
            !connected_mechanics_sim_render_submit(
                context,
                CONNECTED_MECHANICS_RENDER_SUBMIT_VULKAN)) {
            return connected_mechanics_sim_result_error(
                CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                context->backend.diagnostics.message);
        }
        (void)printf(
            "connected_mechanics_sim status=ok mode=vulkan-smoke "
            "validation=required frames=%llu recreates=%llu "
            "inits=%llu shutdowns=%llu rs1_updates=%llu "
            "rs1_derives=%llu rs1_submits=%llu material=%s commands=%zu\n",
            (unsigned long long)context->backend.diagnostics.presented_frames,
            (unsigned long long)context->backend.diagnostics.swapchain_recreates,
            (unsigned long long)context->backend.diagnostics.init_count,
            (unsigned long long)context->backend.diagnostics.shutdown_count,
            (unsigned long long)context->render_pipeline.diagnostics.updates,
            (unsigned long long)context->render_pipeline.diagnostics.derives,
            (unsigned long long)context->render_pipeline.diagnostics.vulkan_submits,
            context->backend.mass_material_loaded ? "loaded" : "fallback",
            context->render_pipeline.diagnostics.last_command_count);
        if (context->viewport_review_visible) {
            SDL_ShowWindow(context->backend.window);
            SDL_SetWindowAlwaysOnTop(context->backend.window, SDL_TRUE);
            SDL_RaiseWindow(context->backend.window);
            SDL_PumpEvents();
            (void)printf(
                "connected_mechanics_sim review_window=visible size=%ux%u hold_ms=%u\n",
                context->viewport_width,
                context->viewport_height,
                context->viewport_review_hold_ms);
            fflush(stdout); /* The final recreated review window is now observable. */
            if (!connected_mechanics_sim_runtime_hold_visual_review(context)) {
                return connected_mechanics_sim_result_error(
                    CONNECTED_MECHANICS_RESULT_RUNTIME_FAILURE,
                    CONNECTED_MECHANICS_STAGE_RUN_LOOP,
                    "visual review event loop failed");
            }
        }
vulkan_run_complete:
        ;
    } else if (context->run_mode == CONNECTED_MECHANICS_RUN_MODE_INTERACTIVE) {
        result = connected_mechanics_sim_runtime_run_interactive(context);
        if (!connected_mechanics_sim_result_is_ok(result)) {
            return result;
        }
    }

    if (context->run_mode != CONNECTED_MECHANICS_RUN_MODE_INTERACTIVE) {
        result = connected_mechanics_sim_runtime_run_headless(context);
        if (!connected_mechanics_sim_result_is_ok(result)) {
            return result;
        }
    }
    if (context->diagnostics.request.self_test) {
        result = connected_mechanics_sim_diagnostics_self_test(context);
        if (!connected_mechanics_sim_result_is_ok(result)) {
            return result;
        }
    }
    connected_mechanics_sim_app_record_stage(
        context,
        CONNECTED_MECHANICS_STAGE_RUN_LOOP);
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_RUN_LOOP);
}

ConnectedMechanicsResult connected_mechanics_sim_app_shutdown(
    ConnectedMechanicsAppContext *context) {
    ConnectedMechanicsResult result;
    if (context == NULL) {
        return connected_mechanics_sim_result_error(
            CONNECTED_MECHANICS_RESULT_INVALID_ARGUMENT,
            CONNECTED_MECHANICS_STAGE_SHUTDOWN,
            "null application context");
    }
    if (context->shutdown_complete) {
        return connected_mechanics_sim_result_ok(
            CONNECTED_MECHANICS_STAGE_SHUTDOWN);
    }

    cms_review_close(context);
    cms_control_stop(context);
    connected_mechanics_sim_render_pipeline_detach_vulkan(context);
    connected_mechanics_sim_backend_shutdown(context);
    connected_mechanics_sim_render_pipeline_shutdown(context);
    connected_mechanics_sim_viewport_shutdown(context);
    result = connected_mechanics_sim_control_shutdown(context);
    if (!connected_mechanics_sim_result_is_ok(result)) {
        return result;
    }
    connected_mechanics_sim_workspace_shutdown(context);
    connected_mechanics_sim_scalable_cloth_session_shutdown(context);
    connected_mechanics_sim_project_session_shutdown(
        &context->project_session);
    connected_mechanics_sim_runtime_policy_shutdown(context);
    context->runtime_started = false;
    context->subsystems_initialized = false;
    context->state_seeded = false;
    context->config_loaded = false;
    context->shutdown_complete = true;
    connected_mechanics_sim_app_record_stage(
        context,
        CONNECTED_MECHANICS_STAGE_SHUTDOWN);
    return connected_mechanics_sim_result_ok(
        CONNECTED_MECHANICS_STAGE_SHUTDOWN);
}
