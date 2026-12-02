PROJECT_KEY := connected_mechanics_sim
PRODUCT_NAME := Elastic
BUNDLE_ID := com.cosm.connectedmechanicssim

VERSION_FILE := VERSION
VERSION := $(strip $(shell sed -n '1p' "$(VERSION_FILE)" 2>/dev/null))
ifeq ($(VERSION),)
$(error Missing or empty VERSION file '$(VERSION_FILE)')
endif

HOST_CC ?= clang
PROGRAM_CC := $(HOST_CC)

# Validation is windowless and optimized by default. Explicit profiles still win;
# ordinary application builds retain their debug/Vulkan development behavior.
ifneq ($(filter test release-verification release-qualification-gates,$(MAKECMDGOALS)),)
BUILD_PROFILE ?= headless
endif
BUILD_PROFILE ?= debug
VALID_BUILD_PROFILES := debug strict release headless
ifeq ($(filter $(BUILD_PROFILE),$(VALID_BUILD_PROFILES)),)
$(error Unsupported BUILD_PROFILE '$(BUILD_PROFILE)'; expected one of: $(VALID_BUILD_PROFILES))
endif

BUILD_ROOT ?= build
BUILD_DIR := $(BUILD_ROOT)/$(BUILD_PROFILE)
OBJ_DIR := $(BUILD_DIR)/obj
BIN_DIR := $(BUILD_DIR)/bin
TEST_DIR := $(BUILD_DIR)/tests
APP_BIN := $(BIN_DIR)/$(PROJECT_KEY)
LIFECYCLE_TEST_BIN := $(TEST_DIR)/lifecycle_contract_test
HARNESS_SELF_TEST_BIN := $(TEST_DIR)/harness_self_test
SIM_RUNTIME_TEST_BIN := $(TEST_DIR)/sim_runtime_contract_test
INPUT_RUNTIME_TEST_BIN := $(TEST_DIR)/input_runtime_contract_test
WORKSPACE_UI_TEST_BIN := $(TEST_DIR)/workspace_ui_contract_test
BACKEND_TEST_BIN := $(TEST_DIR)/backend_contract_test
RENDER_PIPELINE_TEST_BIN := $(TEST_DIR)/render_pipeline_contract_test
VIEWPORT_TEST_BIN := $(TEST_DIR)/viewport_contract_test
PROJECT_TEST_BIN := $(TEST_DIR)/project_contract_test
DIAGNOSTICS_TEST_BIN := $(TEST_DIR)/diagnostics_contract_test
MECHANICS_TEST_BIN := $(TEST_DIR)/mechanics_contract_test
MECHANICS_FIXTURE_TEST_BIN := $(TEST_DIR)/mechanics_fixture_contract_test
MECHANICS_WORLD_TEST_BIN := $(TEST_DIR)/mechanics_world_contract_test
MECHANICS_CONSTRAINT_TEST_BIN := $(TEST_DIR)/mechanics_constraint_contract_test
MECHANICS_STRAND_TEST_BIN := $(TEST_DIR)/mechanics_strand_contract_test
MECHANICS_CLOTH_TEST_BIN := $(TEST_DIR)/mechanics_cloth_contract_test
MECHANICS_SCENE_TEST_BIN := $(TEST_DIR)/mechanics_scene_contract_test
MECHANICS_RIGID_TEST_BIN := $(TEST_DIR)/mechanics_rigid_contract_test


VULKAN_ROLLOUT_DIR := $(abspath $(BUILD_ROOT)/vulkan-rollout)
VULKAN_ROLLOUT_INITIAL_CAPTURE := $(VULKAN_ROLLOUT_DIR)/initial.bmp
VULKAN_ROLLOUT_RESIZED_CAPTURE := $(VULKAN_ROLLOUT_DIR)/resized.bmp
RUNTIME_RESOURCE_DIR := $(BUILD_ROOT)/runtime-resources
RUNTIME_SHARED_FONTS_DIR := $(RUNTIME_RESOURCE_DIR)/shared/assets/fonts
LIVE3D_LIBRARY := $(abspath $(BUILD_DIR)/native/scheduled3d.dylib)

PROGRAM_CPPFLAGS := -Iinclude \
	-DCONNECTED_MECHANICS_PROGRAM_VERSION=\"$(VERSION)\" \
	-DCONNECTED_MECHANICS_BUILD_PROFILE=\"$(BUILD_PROFILE)\" \
	$(filter-out -Iinclude,$(CPPFLAGS))
CMS_CHECKPOINT_SOURCE_ABI := $(shell python3 tools/checkpoint_abi.py)
PROGRAM_CPPFLAGS += -DCMS_CHECKPOINT_ABI=\"$(CMS_CHECKPOINT_SOURCE_ABI)\"
BASE_CFLAGS := -std=c17 -Wall -Wextra -Wpedantic
DEBUG_CFLAGS := -O0 -g3
STRICT_CFLAGS := -O0 -g3 -Werror -Wconversion -Wshadow \
	-Wstrict-prototypes -Wmissing-prototypes -Wformat=2 -Wundef
RELEASE_CFLAGS := -O2 -DNDEBUG
HEADLESS_CFLAGS := -O2 -g -DCONNECTED_MECHANICS_SIM_HEADLESS_ONLY=1

ifeq ($(BUILD_PROFILE),debug)
PROFILE_CFLAGS := $(DEBUG_CFLAGS)
else ifeq ($(BUILD_PROFILE),strict)
PROFILE_CFLAGS := $(STRICT_CFLAGS)
else ifeq ($(BUILD_PROFILE),release)
PROFILE_CFLAGS := $(RELEASE_CFLAGS)
else ifeq ($(BUILD_PROFILE),headless)
PROFILE_CFLAGS := $(HEADLESS_CFLAGS)
endif

PROGRAM_CFLAGS := $(BASE_CFLAGS) $(PROFILE_CFLAGS) $(CFLAGS)
VK_RENDERER_PROFILE_CFLAGS := $(PROFILE_CFLAGS)
ifeq ($(BUILD_PROFILE),strict)
VK_RENDERER_PROFILE_CFLAGS := $(DEBUG_CFLAGS) -Werror
endif
VK_RENDERER_CFLAGS := $(BASE_CFLAGS) $(VK_RENDERER_PROFILE_CFLAGS) $(CFLAGS)
DEPFLAGS := -MMD -MP
LDFLAGS ?=
LDLIBS ?=

