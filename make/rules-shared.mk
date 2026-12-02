$(SHARED_CORE_ACTION_OBJECT): $(SHARED_CORE_ACTION_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_BASE_OBJECT): $(SHARED_CORE_BASE_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_CONFIG_OBJECT): $(SHARED_CORE_CONFIG_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_QUEUE_OBJECT): $(SHARED_CORE_QUEUE_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_FONT_OBJECT): $(SHARED_CORE_FONT_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_PANE_OBJECT): $(SHARED_CORE_PANE_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_THEME_OBJECT): $(SHARED_CORE_THEME_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_IO_OBJECT): $(SHARED_CORE_IO_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/core_pack.o: $(SHARED_CORE_PACK_DIR)/src/core_pack.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/core_pack_vf2d.o: $(SHARED_CORE_PACK_DIR)/src/core_pack_vf2d.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/core_pack_vf3d.o: $(SHARED_CORE_PACK_DIR)/src/core_pack_vf3d.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_SIM_OBJECT): $(SHARED_CORE_SIM_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_TRACE_OBJECT): $(SHARED_CORE_TRACE_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_SIM_TRACE_OBJECT): $(SHARED_CORE_SIM_TRACE_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_TIME_OBJECT): $(SHARED_CORE_TIME_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_TIME_PLATFORM_OBJECT): $(SHARED_CORE_TIME_PLATFORM_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_WAKE_OBJECT): $(SHARED_CORE_WAKE_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_VIEWPORT2D_OBJECT): $(SHARED_CORE_VIEWPORT2D_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_VIEWPORT3D_OBJECT): $(SHARED_CORE_VIEWPORT3D_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_SCREEN_PICK_OBJECT): $(SHARED_CORE_SCREEN_PICK_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/core_collision2d.o: $(SHARED_CORE_COLLISION2D_DIR)/src/core_collision2d.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/core_collision2d_compound.o: $(SHARED_CORE_COLLISION2D_DIR)/src/core_collision2d_compound.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_CORE_RIGID2D_OBJECT): $(SHARED_CORE_RIGID2D_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_KIT_PANE_OBJECT): $(SHARED_KIT_PANE_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/kit_render.o: $(SHARED_KIT_RENDER_DIR)/src/kit_render.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/kit_render_backend_null.o: $(SHARED_KIT_RENDER_DIR)/src/kit_render_backend_null.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/kit_render_backend_vk.o: $(SHARED_KIT_RENDER_DIR)/src/kit_render_backend_vk.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(VK_RENDERER_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/kit_render_external_text.o: $(SHARED_KIT_RENDER_DIR)/src/kit_render_external_text.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(VK_RENDERER_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/kit_ui.o: $(SHARED_KIT_UI_DIR)/src/kit_ui.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/kit_ui_button.o: $(SHARED_KIT_UI_DIR)/src/kit_ui_button.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/kit_ui_hud.o: $(SHARED_KIT_UI_DIR)/src/kit_ui_hud.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_KIT_WORKSPACE_AUTHORING_OBJECT): $(SHARED_KIT_WORKSPACE_AUTHORING_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(SHARED_KIT_VIEWPORT3D_OBJECT): $(SHARED_KIT_VIEWPORT3D_SOURCE)
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/vk_renderer_%.o: $(SHARED_VK_RENDERER_DIR)/src/%.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(VK_RENDERER_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/vk_runtime_%.o: $(SHARED_VK_RUNTIME_DIR)/src/%.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(VK_RENDERER_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/core_mesh_asset.o: $(SHARED_ROOT)/core/core_mesh_asset/src/core_mesh_asset.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/core_mesh_asset_runtime_document.o: $(SHARED_ROOT)/core/core_mesh_asset/src/core_mesh_asset_runtime_document.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/core_object.o: $(SHARED_ROOT)/core/core_object/src/core_object.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/core_units.o: $(SHARED_ROOT)/core/core_units/src/core_units.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/cJSON.o: $(SHARED_ROOT)/shape/external/cjson/cJSON.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) -Wno-deprecated-declarations $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/core_sim_%.o: $(SHARED_CORE_SIM_DIR)/src/core_sim_%.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

# Additive UI/render foundation units; use renderer warning policy for platform adapters.
$(OBJ_DIR)/shared/kit_render_%.o: $(SHARED_KIT_RENDER_DIR)/src/kit_render_%.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(VK_RENDERER_CFLAGS) $(DEPFLAGS) -c $< -o $@
$(OBJ_DIR)/shared/kit_ui_window_%.o: $(SHARED_KIT_UI_DIR)/src/kit_ui_window_%.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(VK_RENDERER_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(OBJ_DIR)/shared/kit_ui_%.o: $(SHARED_KIT_UI_DIR)/src/kit_ui_%.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(VK_RENDERER_CFLAGS) $(DEPFLAGS) -c $< -o $@
