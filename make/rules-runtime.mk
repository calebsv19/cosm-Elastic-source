run: $(APP_BIN) prepare-runtime-resources
	@cd "$(abspath $(RUNTIME_RESOURCE_DIR))" && \
		CONNECTED_MECHANICS_RESOURCE_ROOT="$(abspath $(RUNTIME_RESOURCE_DIR))" \
		CONNECTED_MECHANICS_FONT_ROOT="$(abspath $(RUNTIME_SHARED_FONTS_DIR))" \
		"$(abspath $(APP_BIN))"

# Windowless smoke must not create or write a production Library namespace.
HEADLESS_SMOKE_ROOT ?= $(BUILD_DIR)/headless-smoke
run-headless: $(APP_BIN)
	@mkdir -p "$(abspath $(HEADLESS_SMOKE_ROOT))/runtime" "$(abspath $(HEADLESS_SMOKE_ROOT))/input" "$(abspath $(HEADLESS_SMOKE_ROOT))/output" "$(abspath $(HEADLESS_SMOKE_ROOT))/projects"
	@"$(APP_BIN)" --headless --runtime-root "$(abspath $(HEADLESS_SMOKE_ROOT))/runtime" --input-root "$(abspath $(HEADLESS_SMOKE_ROOT))/input" --output-root "$(abspath $(HEADLESS_SMOKE_ROOT))/output" --project-root "$(abspath $(HEADLESS_SMOKE_ROOT))/projects"

run-cloth-diagnostics: $(APP_BIN)
	@"$(APP_BIN)" --cloth-diagnostics

prepare-runtime-resources:
	@mkdir -p "$(RUNTIME_SHARED_FONTS_DIR)" "$(RUNTIME_RESOURCE_DIR)/shaders"
	@cp -R "$(SHARED_ROOT)/assets/fonts/." "$(RUNTIME_SHARED_FONTS_DIR)/"
	@cp -R "$(SHARED_VK_RENDERER_DIR)/shaders/." "$(RUNTIME_RESOURCE_DIR)/shaders/"

run-vulkan-smoke: $(APP_BIN) prepare-runtime-resources
	@cd "$(abspath $(RUNTIME_RESOURCE_DIR))" && \
		CONNECTED_MECHANICS_RESOURCE_ROOT="$(abspath $(RUNTIME_RESOURCE_DIR))" \
		CONNECTED_MECHANICS_FONT_ROOT="$(abspath $(RUNTIME_SHARED_FONTS_DIR))" \
		"$(abspath $(APP_BIN))" --vulkan-smoke

vulkan-rollout-contract:
	@python3 tools/verify-vulkan-rollout.py --shared-root "$(SHARED_ROOT)"

vulkan-rollout-self-test: $(APP_BIN) prepare-runtime-resources vulkan-rollout-contract
	@mkdir -p "$(VULKAN_ROLLOUT_DIR)"
	@rm -f "$(VULKAN_ROLLOUT_INITIAL_CAPTURE)" "$(VULKAN_ROLLOUT_RESIZED_CAPTURE)"
	@cd "$(abspath $(RUNTIME_RESOURCE_DIR))" && \
		CONNECTED_MECHANICS_RESOURCE_ROOT="$(abspath $(RUNTIME_RESOURCE_DIR))" \
		CONNECTED_MECHANICS_FONT_ROOT="$(abspath $(RUNTIME_SHARED_FONTS_DIR))" \
		CONNECTED_MECHANICS_VULKAN_ROLLOUT_INITIAL_CAPTURE="$(VULKAN_ROLLOUT_INITIAL_CAPTURE)" \
		CONNECTED_MECHANICS_VULKAN_ROLLOUT_RESIZED_CAPTURE="$(VULKAN_ROLLOUT_RESIZED_CAPTURE)" \
		"$(abspath $(APP_BIN))" --vulkan-rollout-self-test \
		--runtime-root "$(VULKAN_ROLLOUT_DIR)/runtime" --input-root "$(VULKAN_ROLLOUT_DIR)/input" \
		--output-root "$(VULKAN_ROLLOUT_DIR)/output" --project-root "$(VULKAN_ROLLOUT_DIR)/projects"
	@python3 tools/verify-vulkan-rollout.py --shared-root "$(SHARED_ROOT)" \
		--initial-capture "$(VULKAN_ROLLOUT_INITIAL_CAPTURE)" \
		--resized-capture "$(VULKAN_ROLLOUT_RESIZED_CAPTURE)"

VIEWPORT_SIZE ?= 1280x800
VIEWPORT_REVIEW_HOLD_MS ?= 20000

run-viewport-review: $(APP_BIN) prepare-runtime-resources
	@cd "$(abspath $(RUNTIME_RESOURCE_DIR))" && \
		CONNECTED_MECHANICS_RESOURCE_ROOT="$(abspath $(RUNTIME_RESOURCE_DIR))" \
		CONNECTED_MECHANICS_FONT_ROOT="$(abspath $(RUNTIME_SHARED_FONTS_DIR))" \
		"$(abspath $(APP_BIN))" --viewport-review --viewport-size "$(VIEWPORT_SIZE)" \
		--viewport-review-hold-ms "$(VIEWPORT_REVIEW_HOLD_MS)"

$(BIN_DIR)/cloth_request: $(APP_LIBRARY_OBJECTS) $(OBJ_DIR)/tools/cloth_request.o | $(BIN_DIR)
	$(PROGRAM_CC) $(LDFLAGS) $^ -o $@ $(LDLIBS)
cloth-request-tool: $(BIN_DIR)/cloth_request
