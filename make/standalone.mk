ifeq ($(wildcard third_party/codework_shared/core/core_base/include/core_base.h),)
$(error Prepare the inputs with tools/prepare_dependencies.py as described in README.md)
endif

.PHONY: all build run run-headless test source-inputs-verify source-ownership-contract \
        project-relocation-contract invalid-config-contract test-live3d-source vulkan-rollout-self-test
source-inputs-verify:
	@python3 tools/prepare_dependencies.py --verify

LIVE3D_SOURCE_INPUTS := $(wildcard src/contact3d/*.[ch] src/scheduled3d/*.[ch] src/cloth3d/*.[ch])
LIVE3D_SOURCE_INPUTS += $(wildcard include/connected_mechanics_sim/cloth3d/*.h include/connected_mechanics_sim/worker/*.h)
LIVE3D_SOURCE_INPUTS += $(wildcard third_party/collide/src/physics/collision3d/* third_party/collide/src/physics/rigid3d/*)
LIVE3D_SOURCE_INPUTS += $(wildcard third_party/codework_shared/core/core_sim/src/*.c third_party/codework_shared/core/*/include/*.h)

LIVE3D_SEAL := $(LIVE3D_LIBRARY:.dylib=.sha256)
$(LIVE3D_SEAL): tools/build_live3d.py SOURCE.json $(LIVE3D_SOURCE_INPUTS) | source-inputs-verify
	python3 tools/build_live3d.py --compiler "$(PROGRAM_CC)" --output "$(LIVE3D_LIBRARY)"

.PHONY: live3d-library-verify
live3d-library-verify: $(LIVE3D_SEAL)
	@cd "$(dir $(LIVE3D_LIBRARY))" && shasum -a 256 -c "$(notdir $(LIVE3D_SEAL))"

$(OBJ_DIR)/src/live3d/live3d_owner.o: src/live3d/live3d_owner.c $(LIVE3D_SEAL) make/standalone.mk | live3d-library-verify
	@mkdir -p "$(@D)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) \
		'-DCMS_LIVE3D_LIBRARY="$(LIVE3D_LIBRARY)"' \
		'-DCMS_LIVE3D_NATIVE_SHA="$(shell cut -d ' ' -f 1 "$(LIVE3D_SEAL)")"' \
		-c $< -o $@

$(APP_OBJECTS) $(TEST_OBJECTS): | source-inputs-verify

test: test-harness-self-test test-lifecycle test-sim-runtime test-input-runtime test-workspace-ui \
      invalid-config-contract test-backend test-render-pipeline test-viewport test-project \
      test-diagnostics test-mechanics test-mechanics-fixtures test-mechanics-world \
      test-mechanics-constraints test-mechanics-strands test-mechanics-cloth test-mechanics-scene \
      test-mechanics-rigid test-material test-material-request test-deformable test-momentum \
      test-surface-material test-project-quit test-accepted-state test-checkpoint-allocation \
      test-session test-control source-ownership-contract project-relocation-contract run-headless

$(TEST_DIR)/scheduled3d_native_test: tests/scheduled3d_native_test.c $(LIVE3D_SEAL) | $(TEST_DIR) live3d-library-verify
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(BASE_CFLAGS) $< "$(LIVE3D_LIBRARY)" -Wl,-rpath,"$(dir $(LIVE3D_LIBRARY))" -o "$@"

test-live3d-source: $(APP_BIN) $(TEST_DIR)/scheduled3d_native_test
	@"$(TEST_DIR)/scheduled3d_native_test"
	@set -eu; work=$$(mktemp -d "$(abspath $(BUILD_DIR))/live3d-test.XXXXXX"); \
		python3 tests/live3d_material_cli_test.py --bin "$(abspath $(APP_BIN))" --root "$$work/material"; \
		python3 tests/live3d_cli_test.py --bin "$(abspath $(APP_BIN))" --root "$$work/restart"; \
		python3 tests/live3d_refinement_cli_test.py --bin "$(abspath $(APP_BIN))" --root "$$work/refinement"
