APP_LIBRARY_SOURCES := \
	src/live3d/live3d_boundary.c \
	src/live3d/live3d_supported.c \
	src/live3d/live3d_flight.c \
	src/live3d/live3d_support.c \
	src/live3d/live3d_contact.c \
	src/live3d/live3d_examples.c \
	src/live3d/live3d_controls.c \
	src/live3d/live3d_material.c \
	src/live3d/live3d_initial.c \
	src/live3d/live3d_owner.c \
	src/live3d/live3d_session.c \
	src/live3d/live3d_checkpoint.c \
	src/live3d/live3d_render.c \
	src/world2d/world2d_presets.c \
	src/runtime/world2d_native.c \
	src/render/mechanics/world2d_view.c \
	src/render/pipeline/render_world2d.c \
	src/mechanics/mechanics_coupled_readback.c \
	src/control/control_coupled.c \
	src/mechanics/mechanics_coupled.c \
	src/mechanics/mechanics_coupled_contact.c \
	src/mechanics/mechanics_coupled_assembly.c \
	src/mechanics/mechanics_coupled_metric.c \
	src/cloth3d/cloth3d_energy.c \
	src/cloth3d/cloth3d_source.c \
	src/cloth3d/cloth3d_workflow.c \
	src/cloth3d/cloth3d_world.c \
	src/cloth3d/cloth3d_solver.c \
	src/cloth3d/cloth3d_tick.c \
	src/cloth3d/cloth3d_checkpoint.c \
	src/cloth3d/cloth3d_surface.c \
	src/cloth3d/cloth3d_render.c \
	src/render/pipeline/render_experiment.c \
	src/workspace/workspace_experiment.c \
	src/control/control_experiments.c \
	src/experiment/experiment_parameters.c \
	src/control/control_readback.c \
	src/control/control_checkpoint.c \
	src/control/control_world2d_checkpoint.c \
	src/control/control_world2d.c \
	src/control/control_world2d_candidate.c \
	src/control/control_world2d_readback.c \
	src/control/control_world2d_exports.c \
	src/control/control_artifacts.c \
	src/control/control_surfaces.c \
	src/surface/surface.c \
	src/surface/surface_manifest.c \
	src/control/control_jobs.c \
	src/control/control_commands.c \
	src/control/control_transport.c \
	src/render/pipeline/render_session_inspector.c \
	src/session/session_capability.c \
	src/session/session_entities.c \
	src/session/session_identity.c \
	src/session/session_operations.c \
	src/session/session_presets.c \
	src/session/session_readback.c \
	src/session/session_source.c \
	src/mechanics/mechanics_mass.c \
	src/mechanics/mechanics_energy.c \
	src/project/project_quit.c \
	src/diagnostics/session_log.c \
	src/workspace/workspace_mixed_editor.c \
	src/render/pipeline/render_mixed_editor.c \
	src/project/project_dialog.c \
	src/app/app_context.c \
	src/app/app_resources.c \
	src/app/app_lifecycle.c \
	src/app/app_main.c \
	src/app/shared_foundation.c \
	src/diagnostics/diagnostics_io.c \
	src/diagnostics/diagnostics_record.c \
	src/input/input_normalize.c \
	src/input/input_route.c \
	src/input/input_system.c \
	src/mechanics/mechanics_mixed_contact.c \
	src/mechanics/mechanics_mixed_material.c \
	src/mechanics/mechanics_mixed_edge_contact.c \
	src/mechanics/mechanics_edge_response.c \
	src/mechanics/mechanics_coulomb_response.c \
	src/mechanics/mechanics_rigid_material_response.c \
	src/mechanics/mechanics_edge_stick.c \
	src/mechanics/mechanics_boundary_contact.c \
	src/mechanics/mechanics_contact_presets.c \
	src/mechanics/mechanics_coupling.c \
	src/mechanics/mechanics_momentum.c \
	src/mechanics/mechanics_deformable.c \
	src/mechanics/mechanics_deformable_presets.c \
	src/mechanics/mechanics_material.c \
	src/mechanics/mechanics_surface_material.c \
	src/mechanics/mechanics_contact_material.c \
	src/mechanics/mechanics_contact_binding.c \
	src/project/project_contact_material_format.c \
	src/mechanics/mechanics_model.c \
	src/mechanics/mechanics_dynamic.c \
	src/mechanics/mechanics_world.c \
	src/mechanics/mechanics_rigid.c \
	src/mechanics/mechanics_rigid_presentation.c \
	src/mechanics/mechanics_fixture.c \
	src/mechanics/mechanics_strand.c \
	src/mechanics/mechanics_cloth.c \
	src/mechanics/mechanics_scalable_cloth.c \
	src/mechanics/mechanics_scalable_world.c \
	src/mechanics/mechanics_scalable_transaction.c \
	src/mechanics/mechanics_scalable_analysis.c \
	src/mechanics/mechanics_scalable_contact.c \
	src/mechanics/mechanics_preset.c \
	src/mechanics/mechanics_matrix.c \
	src/mechanics/mechanics_scene.c \
	src/mechanics/mechanics_contact.c \
	src/mechanics/mechanics_particle_response.c \
	src/mechanics/mechanics_authoring.c \
	src/mechanics/mechanics_solver.c \
	src/project/project_format.c \
	src/project/project_mechanics_format.c \
	src/project/project_roots.c \
	src/project/project_session.c \
	src/runtime/headless_runtime.c \
	src/runtime/command_system.c \
	src/runtime/interactive_input.c \
	src/runtime/interactive_runtime.c \
	src/runtime/interactive_window.c \
	src/runtime/runtime_policy.c \
	src/runtime/runtime_start.c \
	src/runtime/sim_control.c \
	src/runtime/sim_transaction.c \
	src/runtime/sim_passes.c \
	src/runtime/scalable_cloth_session.c \
	src/render/backend/backend_contract.c \
	src/render/backend/backend_frame.c \
	src/render/backend/backend_lifecycle.c \
	src/render/backend/backend_rollout.c \
	src/render/mechanics/mechanics_visual.c \
	src/render/mechanics/mechanics_scalable_presentation.c \
	src/render/mechanics/mechanics_annotation_facts.c \
	src/render/mechanics/mechanics_annotation_layout.c \
	src/render/mechanics/mechanics_annotation_policy.c \
	src/render/mechanics/mechanics_annotation_records.c \
	src/render/mechanics/mechanics_measurements.c \
	src/render/mechanics/mechanics_measurement_focus.c \
	src/render/mechanics/mechanics_measurement_layout.c \
	src/render/mechanics/mechanics_spring_geometry.c \
	src/render/mechanics/mechanics_visual_assets.c \
	src/render/mechanics/mechanics_visual_style.c \
	src/render/mechanics/mechanics_diagnostics_overlay.c \
	src/render/pipeline/render_pipeline.c \
	src/render/pipeline/render_update.c \
	src/render/pipeline/render_deformable_inspector.c \
	src/render/pipeline/render_cloth_inspector.c \
	src/render/pipeline/render_derive.c \
	src/render/pipeline/render_ordinary.c \
	src/render/pipeline/render_status.c \
	src/render/pipeline/render_property_inspector.c \
	src/render/pipeline/render_mechanics_overlay.c \
	src/render/pipeline/render_dynamic_overlay.c \
	src/render/pipeline/render_measurement_overlay.c \
	src/render/pipeline/render_submit.c \
	src/ui/workspace_visual.c \
	src/ui/workspace_ui.c \
	src/ui/ordinary_controls.c \
	src/viewport/viewport_state.c \
	src/viewport/viewport_2d.c \
	src/viewport/viewport_interaction.c \
	src/viewport/viewport_projection.c \
	src/viewport/viewport_pick.c \
	src/workspace/workspace_dynamic_hit.c \
	src/workspace/workspace_property_editor.c \
	src/workspace/workspace_mixed_scene.c \
	src/workspace/workspace_interaction.c \
	src/workspace/workspace_preset_rows.c \
	src/workspace/workspace_deformable_editor.c \
	src/workspace/workspace_layout.c

APP_LIBRARY_SOURCES += src/world2d/world2d_contact_pair.c src/world2d/world2d_ledger.c src/world2d/world2d_compile.c src/world2d/world2d_step.c src/world2d/world2d_material.c src/world2d/world2d_wire.c src/world2d/world2d_constraints.c src/world2d/world2d_contact_geometry.c src/world2d/world2d_contact_discovery.c src/world2d/world2d_contact_solver.c src/world2d/world2d_frame.c src/world2d/world2d_history.c src/runtime/world2d_session.c

APP_LIBRARY_SOURCES += src/review/review_codec.c src/review/review_load.c src/review/review_state.c src/review/review_input.c src/review/review_render.c

APP_LIBRARY_SOURCES += src/review/review_edge_codec.c src/review/review_edge_render.c

APP_LIBRARY_SOURCES += src/review/review_oblique_codec.c src/review/review_oblique_render.c

APP_LIBRARY_SOURCES += src/review/review3d_codec.c src/review/review3d_state.c src/review/review3d_input.c src/review/review3d_geometry.c src/review/review3d_render.c

APP_SOURCES := \
	src/main.c \
	$(APP_LIBRARY_SOURCES)

TEST_SUPPORT_SOURCES := tests/test_support/test_harness.c
LIFECYCLE_TEST_SOURCES := tests/lifecycle_contract_test.c
HARNESS_SELF_TEST_SOURCES := tests/harness_self_test.c
SIM_RUNTIME_TEST_SOURCES := tests/sim_runtime_contract_test.c
INPUT_RUNTIME_TEST_SOURCES := tests/input_runtime_contract_test.c
WORKSPACE_UI_TEST_SOURCES := tests/workspace_ui_contract_test.c
BACKEND_TEST_SOURCES := tests/backend_contract_test.c
RENDER_PIPELINE_TEST_SOURCES := tests/render_pipeline_contract_test.c
VIEWPORT_TEST_SOURCES := tests/viewport_contract_test.c
PROJECT_TEST_SOURCES := tests/project_contract_test.c
DIAGNOSTICS_TEST_SOURCES := tests/diagnostics_contract_test.c
MECHANICS_TEST_SOURCES := tests/mechanics_contract_test.c
MECHANICS_FIXTURE_TEST_SOURCES := tests/mechanics_fixture_contract_test.c
MECHANICS_WORLD_TEST_SOURCES := tests/mechanics_world_contract_test.c
MECHANICS_CONSTRAINT_TEST_SOURCES := tests/mechanics_constraint_contract_test.c
MECHANICS_STRAND_TEST_SOURCES := tests/mechanics_strand_contract_test.c
MECHANICS_CLOTH_TEST_SOURCES := tests/mechanics_cloth_contract_test.c
MECHANICS_SCENE_TEST_SOURCES := tests/mechanics_scene_contract_test.c
MECHANICS_RIGID_TEST_SOURCES := tests/mechanics_rigid_contract_test.c
TEST_SOURCES := \
	$(TEST_SUPPORT_SOURCES) \
	$(LIFECYCLE_TEST_SOURCES) \
	$(HARNESS_SELF_TEST_SOURCES) \
	$(SIM_RUNTIME_TEST_SOURCES) \
	$(INPUT_RUNTIME_TEST_SOURCES) \
	$(WORKSPACE_UI_TEST_SOURCES)
TEST_SOURCES += $(BACKEND_TEST_SOURCES)
TEST_SOURCES += $(RENDER_PIPELINE_TEST_SOURCES)
TEST_SOURCES += $(VIEWPORT_TEST_SOURCES)
TEST_SOURCES += $(PROJECT_TEST_SOURCES)
TEST_SOURCES += $(DIAGNOSTICS_TEST_SOURCES)
TEST_SOURCES += $(MECHANICS_TEST_SOURCES)
TEST_SOURCES += $(MECHANICS_FIXTURE_TEST_SOURCES)
TEST_SOURCES += $(MECHANICS_WORLD_TEST_SOURCES)
TEST_SOURCES += $(MECHANICS_CONSTRAINT_TEST_SOURCES)
TEST_SOURCES += $(MECHANICS_STRAND_TEST_SOURCES)
TEST_SOURCES += $(MECHANICS_CLOTH_TEST_SOURCES)
TEST_SOURCES += $(MECHANICS_SCENE_TEST_SOURCES)
TEST_SOURCES += $(MECHANICS_RIGID_TEST_SOURCES)
TEST_SOURCES += tests/session_contract_test.c
TEST_SOURCES += tests/accepted_state_contract_test.c tests/checkpoint_allocation_contract_test.c

APP_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(APP_SOURCES)) $(SHARED_LINK_OBJECTS)
APP_LIBRARY_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(APP_LIBRARY_SOURCES)) $(SHARED_LINK_OBJECTS)
TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(TEST_SOURCES))
TEST_SUPPORT_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(TEST_SUPPORT_SOURCES))
LIFECYCLE_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(LIFECYCLE_TEST_SOURCES))
HARNESS_SELF_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(HARNESS_SELF_TEST_SOURCES))
SIM_RUNTIME_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(SIM_RUNTIME_TEST_SOURCES))
INPUT_RUNTIME_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(INPUT_RUNTIME_TEST_SOURCES))
WORKSPACE_UI_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(WORKSPACE_UI_TEST_SOURCES))
BACKEND_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(BACKEND_TEST_SOURCES))
RENDER_PIPELINE_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(RENDER_PIPELINE_TEST_SOURCES))
VIEWPORT_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(VIEWPORT_TEST_SOURCES))
PROJECT_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(PROJECT_TEST_SOURCES))
DIAGNOSTICS_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(DIAGNOSTICS_TEST_SOURCES))
MECHANICS_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(MECHANICS_TEST_SOURCES))
MECHANICS_FIXTURE_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(MECHANICS_FIXTURE_TEST_SOURCES))
MECHANICS_WORLD_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(MECHANICS_WORLD_TEST_SOURCES))
MECHANICS_CONSTRAINT_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(MECHANICS_CONSTRAINT_TEST_SOURCES))
MECHANICS_STRAND_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(MECHANICS_STRAND_TEST_SOURCES))
MECHANICS_CLOTH_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(MECHANICS_CLOTH_TEST_SOURCES))
MECHANICS_SCENE_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(MECHANICS_SCENE_TEST_SOURCES))
MECHANICS_RIGID_TEST_OBJECTS := $(patsubst %.c,$(OBJ_DIR)/%.o,$(MECHANICS_RIGID_TEST_SOURCES))
DEPENDENCY_FILES := $(APP_OBJECTS:.o=.d) $(TEST_OBJECTS:.o=.d) $(wildcard $(OBJ_DIR)/tools/*.d) $(wildcard $(OBJ_DIR)/tests/*.d)

ifeq ($(shell uname -s),Darwin)
APP_OBJECTS += $(OBJ_DIR)/src/project/project_dialog_macos.o
APP_LIBRARY_OBJECTS += $(OBJ_DIR)/src/project/project_dialog_macos.o
DEPENDENCY_FILES += $(OBJ_DIR)/src/project/project_dialog_macos.d
endif

TEST_SOURCES += tests/control_contract_test.c

APP_LIBRARY_SOURCES += src/world2d/world2d_external.c

APP_LIBRARY_SOURCES += src/world2d/world2d_external_pair.c

APP_LIBRARY_SOURCES += src/cloth3d/cloth3d_external.c
