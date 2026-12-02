SHARED_ROOT ?= third_party/codework_shared

ifeq ($(origin SHARED_ROOT),command line)
SHARED_INTEGRATION_MODE := development-override
else
SHARED_INTEGRATION_MODE := vendored-subtree
endif

SHARED_CORE_BASE_DIR := $(SHARED_ROOT)/core/core_base
SHARED_CORE_CONFIG_DIR := $(SHARED_ROOT)/core/core_config
SHARED_CORE_QUEUE_DIR := $(SHARED_ROOT)/core/core_queue
SHARED_CORE_FONT_DIR := $(SHARED_ROOT)/core/core_font
SHARED_CORE_PANE_DIR := $(SHARED_ROOT)/core/core_pane
SHARED_CORE_THEME_DIR := $(SHARED_ROOT)/core/core_theme
SHARED_CORE_ACTION_DIR := $(SHARED_ROOT)/core/core_action
SHARED_CORE_IO_DIR := $(SHARED_ROOT)/core/core_io
SHARED_CORE_PACK_DIR := $(SHARED_ROOT)/core/core_pack
SHARED_CORE_SIM_DIR := $(SHARED_ROOT)/core/core_sim
SHARED_CORE_TRACE_DIR := $(SHARED_ROOT)/core/core_trace
SHARED_CORE_SIM_TRACE_DIR := $(SHARED_ROOT)/core/core_sim_trace
SHARED_CORE_TIME_DIR := $(SHARED_ROOT)/core/core_time
SHARED_CORE_WAKE_DIR := $(SHARED_ROOT)/core/core_wake
SHARED_CORE_VIEWPORT2D_DIR := $(SHARED_ROOT)/core/core_viewport2d
SHARED_CORE_VIEWPORT3D_DIR := $(SHARED_ROOT)/core/core_viewport3d
SHARED_CORE_SCREEN_PICK_DIR := $(SHARED_ROOT)/core/core_screen_pick
SHARED_CORE_COLLISION2D_DIR := $(SHARED_ROOT)/core/core_collision2d
SHARED_CORE_RIGID2D_DIR := $(SHARED_ROOT)/core/core_rigid2d
SHARED_KIT_PANE_DIR := $(SHARED_ROOT)/kit/kit_pane
SHARED_KIT_RENDER_DIR := $(SHARED_ROOT)/kit/kit_render
SHARED_KIT_UI_DIR := $(SHARED_ROOT)/kit/kit_ui
SHARED_KIT_WORKSPACE_AUTHORING_DIR := $(SHARED_ROOT)/kit/kit_workspace_authoring
SHARED_KIT_VIEWPORT3D_DIR := $(SHARED_ROOT)/kit/kit_viewport3d
SHARED_VK_RENDERER_DIR := $(SHARED_ROOT)/vk_renderer
SHARED_VK_RUNTIME_DIR := $(SHARED_ROOT)/vk_runtime
SHARED_CORE_ACTION_SOURCE := $(SHARED_CORE_ACTION_DIR)/src/core_action.c
SHARED_CORE_BASE_SOURCE := $(SHARED_CORE_BASE_DIR)/src/core_base.c
SHARED_CORE_CONFIG_SOURCE := $(SHARED_CORE_CONFIG_DIR)/src/core_config.c
SHARED_CORE_QUEUE_SOURCE := $(SHARED_CORE_QUEUE_DIR)/src/core_queue.c
SHARED_CORE_FONT_SOURCE := $(SHARED_CORE_FONT_DIR)/src/core_font.c
SHARED_CORE_PANE_SOURCE := $(SHARED_CORE_PANE_DIR)/src/core_pane.c
SHARED_CORE_THEME_SOURCE := $(SHARED_CORE_THEME_DIR)/src/core_theme.c
SHARED_CORE_IO_SOURCE := $(SHARED_CORE_IO_DIR)/src/core_io.c
SHARED_CORE_PACK_SOURCES := \
	$(SHARED_CORE_PACK_DIR)/src/core_pack.c \
	$(SHARED_CORE_PACK_DIR)/src/core_pack_vf2d.c \
	$(SHARED_CORE_PACK_DIR)/src/core_pack_vf3d.c
SHARED_CORE_SIM_SOURCE := $(SHARED_CORE_SIM_DIR)/src/core_sim.c
SHARED_CORE_TRACE_SOURCE := $(SHARED_CORE_TRACE_DIR)/src/core_trace.c
SHARED_CORE_SIM_TRACE_SOURCE := $(SHARED_CORE_SIM_TRACE_DIR)/src/core_sim_trace.c
SHARED_CORE_TIME_SOURCE := $(SHARED_CORE_TIME_DIR)/src/core_time.c
ifeq ($(shell uname -s),Darwin)
SHARED_CORE_TIME_PLATFORM_SOURCE := $(SHARED_CORE_TIME_DIR)/src/core_time_mac.c
else
SHARED_CORE_TIME_PLATFORM_SOURCE := $(SHARED_CORE_TIME_DIR)/src/core_time_posix.c
endif
SHARED_CORE_WAKE_SOURCE := $(SHARED_CORE_WAKE_DIR)/src/core_wake.c
SHARED_CORE_VIEWPORT2D_SOURCE := $(SHARED_CORE_VIEWPORT2D_DIR)/src/core_viewport2d.c
SHARED_CORE_VIEWPORT3D_SOURCE := $(SHARED_CORE_VIEWPORT3D_DIR)/src/core_viewport3d.c
SHARED_CORE_SCREEN_PICK_SOURCE := $(SHARED_CORE_SCREEN_PICK_DIR)/src/core_screen_pick.c
SHARED_CORE_COLLISION2D_SOURCES := \
	$(SHARED_CORE_COLLISION2D_DIR)/src/core_collision2d.c \
	$(SHARED_CORE_COLLISION2D_DIR)/src/core_collision2d_compound.c
SHARED_CORE_RIGID2D_SOURCE := $(SHARED_CORE_RIGID2D_DIR)/src/core_rigid2d.c
SHARED_KIT_PANE_SOURCE := $(SHARED_KIT_PANE_DIR)/src/kit_pane.c
SHARED_KIT_RENDER_SOURCES := \
	$(SHARED_KIT_RENDER_DIR)/src/kit_render.c \
	$(SHARED_KIT_RENDER_DIR)/src/kit_render_backend_null.c \
	$(SHARED_KIT_RENDER_DIR)/src/kit_render_backend_vk.c \
	$(SHARED_KIT_RENDER_DIR)/src/kit_render_external_text.c
SHARED_KIT_UI_SOURCES := \
	$(SHARED_KIT_UI_DIR)/src/kit_ui.c \
	$(SHARED_KIT_UI_DIR)/src/kit_ui_button.c \
	$(SHARED_KIT_UI_DIR)/src/kit_ui_hud.c
SHARED_KIT_WORKSPACE_AUTHORING_SOURCE := \
	$(SHARED_KIT_WORKSPACE_AUTHORING_DIR)/src/kit_workspace_authoring.c
SHARED_KIT_VIEWPORT3D_SOURCE := $(SHARED_KIT_VIEWPORT3D_DIR)/src/kit_viewport3d.c
SHARED_VK_RENDERER_SOURCES := $(wildcard $(SHARED_VK_RENDERER_DIR)/src/*.c)
SHARED_VK_RUNTIME_SOURCES := $(wildcard $(SHARED_VK_RUNTIME_DIR)/src/*.c)
SHARED_CORE_ACTION_OBJECT := $(OBJ_DIR)/shared/core_action.o
SHARED_CORE_BASE_OBJECT := $(OBJ_DIR)/shared/core_base.o
SHARED_CORE_CONFIG_OBJECT := $(OBJ_DIR)/shared/core_config.o
SHARED_CORE_QUEUE_OBJECT := $(OBJ_DIR)/shared/core_queue.o
SHARED_CORE_FONT_OBJECT := $(OBJ_DIR)/shared/core_font.o
SHARED_CORE_PANE_OBJECT := $(OBJ_DIR)/shared/core_pane.o
SHARED_CORE_THEME_OBJECT := $(OBJ_DIR)/shared/core_theme.o
SHARED_CORE_IO_OBJECT := $(OBJ_DIR)/shared/core_io.o
SHARED_CORE_PACK_OBJECTS := \
	$(OBJ_DIR)/shared/core_pack.o \
	$(OBJ_DIR)/shared/core_pack_vf2d.o \
	$(OBJ_DIR)/shared/core_pack_vf3d.o
SHARED_CORE_SIM_OBJECT := $(OBJ_DIR)/shared/core_sim.o
SHARED_CORE_SIM_COORDINATION_OBJECTS := $(foreach name,time schedule exchange progress,$(OBJ_DIR)/shared/core_sim_$(name).o)
SHARED_CORE_TRACE_OBJECT := $(OBJ_DIR)/shared/core_trace.o
SHARED_CORE_SIM_TRACE_OBJECT := $(OBJ_DIR)/shared/core_sim_trace.o
SHARED_CORE_TIME_OBJECT := $(OBJ_DIR)/shared/core_time.o
SHARED_CORE_TIME_PLATFORM_OBJECT := $(OBJ_DIR)/shared/core_time_platform.o
SHARED_CORE_WAKE_OBJECT := $(OBJ_DIR)/shared/core_wake.o
SHARED_CORE_VIEWPORT2D_OBJECT := $(OBJ_DIR)/shared/core_viewport2d.o
SHARED_CORE_VIEWPORT3D_OBJECT := $(OBJ_DIR)/shared/core_viewport3d.o
SHARED_CORE_SCREEN_PICK_OBJECT := $(OBJ_DIR)/shared/core_screen_pick.o
SHARED_CORE_COLLISION2D_OBJECTS := \
	$(OBJ_DIR)/shared/core_collision2d.o \
	$(OBJ_DIR)/shared/core_collision2d_compound.o
SHARED_CORE_RIGID2D_OBJECT := $(OBJ_DIR)/shared/core_rigid2d.o
SHARED_KIT_PANE_OBJECT := $(OBJ_DIR)/shared/kit_pane.o
SHARED_KIT_RENDER_OBJECTS := \
	$(OBJ_DIR)/shared/kit_render.o \
	$(OBJ_DIR)/shared/kit_render_backend_null.o \
	$(OBJ_DIR)/shared/kit_render_backend_vk.o \
	$(OBJ_DIR)/shared/kit_render_external_text.o
SHARED_KIT_UI_OBJECTS := \
	$(OBJ_DIR)/shared/kit_ui.o \
	$(OBJ_DIR)/shared/kit_ui_button.o \
	$(OBJ_DIR)/shared/kit_ui_hud.o
SHARED_KIT_WORKSPACE_AUTHORING_OBJECT := \
	$(OBJ_DIR)/shared/kit_workspace_authoring.o
SHARED_KIT_VIEWPORT3D_OBJECT := $(OBJ_DIR)/shared/kit_viewport3d.o
SHARED_VK_RENDERER_OBJECTS := \
	$(patsubst $(SHARED_VK_RENDERER_DIR)/src/%.c,$(OBJ_DIR)/shared/vk_renderer_%.o,$(SHARED_VK_RENDERER_SOURCES))
SHARED_VK_RUNTIME_OBJECTS := \
	$(patsubst $(SHARED_VK_RUNTIME_DIR)/src/%.c,$(OBJ_DIR)/shared/vk_runtime_%.o,$(SHARED_VK_RUNTIME_SOURCES))
SHARED_KIT_RENDER_OBJECTS += $(addprefix $(OBJ_DIR)/shared/kit_render_,$(addsuffix .o,command_validation native_font backend_vk_commands))
SHARED_KIT_UI_OBJECTS += $(OBJ_DIR)/shared/kit_ui_window_sdl.o $(OBJ_DIR)/shared/kit_ui_window_probe_sdl.o
SHARED_LINK_OBJECTS := \
	$(SHARED_CORE_ACTION_OBJECT) \
	$(SHARED_CORE_BASE_OBJECT) \
	$(SHARED_CORE_CONFIG_OBJECT) \
	$(SHARED_CORE_QUEUE_OBJECT) \
	$(SHARED_CORE_FONT_OBJECT) \
	$(SHARED_CORE_PANE_OBJECT) \
	$(SHARED_CORE_THEME_OBJECT) \
	$(SHARED_CORE_IO_OBJECT) \
	$(SHARED_CORE_PACK_OBJECTS) \
	$(SHARED_CORE_SIM_OBJECT) \
	$(SHARED_CORE_SIM_COORDINATION_OBJECTS) \
	$(SHARED_CORE_TRACE_OBJECT) \
	$(SHARED_CORE_SIM_TRACE_OBJECT) \
	$(SHARED_CORE_TIME_OBJECT) \
	$(SHARED_CORE_TIME_PLATFORM_OBJECT) \
	$(SHARED_CORE_WAKE_OBJECT)
SHARED_LINK_OBJECTS += \
	$(SHARED_CORE_VIEWPORT2D_OBJECT) \
	$(SHARED_CORE_VIEWPORT3D_OBJECT) \
	$(SHARED_CORE_SCREEN_PICK_OBJECT)
SHARED_LINK_OBJECTS += \
	$(SHARED_CORE_COLLISION2D_OBJECTS) \
	$(SHARED_CORE_RIGID2D_OBJECT)
SHARED_LINK_OBJECTS += \
	$(SHARED_KIT_RENDER_OBJECTS) \
	$(SHARED_KIT_UI_OBJECTS) \
	$(SHARED_KIT_PANE_OBJECT) \
	$(SHARED_KIT_WORKSPACE_AUTHORING_OBJECT) \
	$(SHARED_KIT_VIEWPORT3D_OBJECT) \
	$(SHARED_VK_RUNTIME_OBJECTS) \
	$(SHARED_VK_RENDERER_OBJECTS)
SHARED_ADOPTION_MANIFEST := config/shared_adoption.tsv
SHARED_CONDITIONAL_MANIFEST := config/shared_conditional_adoption.tsv
SHARED_TRANSITIVE_MANIFEST := config/shared_transitive_dependencies.tsv
SHARED_SNAPSHOT_MANIFEST := config/shared_snapshot.tsv
SHARED_SOURCE_COMMIT := $(strip $(shell awk '$$1 == "source_commit" { print $$2 }' "$(SHARED_SNAPSHOT_MANIFEST)"))

PROGRAM_CPPFLAGS += \
	-I$(SHARED_CORE_BASE_DIR)/include \
	-I$(SHARED_CORE_CONFIG_DIR)/include \
	-I$(SHARED_CORE_QUEUE_DIR)/include \
	-I$(SHARED_CORE_FONT_DIR)/include \
	-I$(SHARED_CORE_PANE_DIR)/include \
	-I$(SHARED_CORE_THEME_DIR)/include \
	-I$(SHARED_CORE_ACTION_DIR)/include \
	-I$(SHARED_CORE_IO_DIR)/include \
	-I$(SHARED_CORE_PACK_DIR)/include \
	-I$(SHARED_CORE_SIM_DIR)/include \
	-I$(SHARED_CORE_TRACE_DIR)/include \
	-I$(SHARED_CORE_SIM_TRACE_DIR)/include \
	-I$(SHARED_CORE_TIME_DIR)/include \
	-I$(SHARED_CORE_WAKE_DIR)/include \
	-I$(SHARED_CORE_VIEWPORT2D_DIR)/include \
	-I$(SHARED_CORE_VIEWPORT3D_DIR)/include \
	-I$(SHARED_CORE_SCREEN_PICK_DIR)/include \
	-I$(SHARED_CORE_COLLISION2D_DIR)/include \
	-I$(SHARED_CORE_RIGID2D_DIR)/include \
	-I$(SHARED_KIT_PANE_DIR)/include \
	-I$(SHARED_KIT_RENDER_DIR)/include \
	-I$(SHARED_KIT_UI_DIR)/include \
	-I$(SHARED_KIT_WORKSPACE_AUTHORING_DIR)/include \
	-I$(SHARED_KIT_VIEWPORT3D_DIR)/include \
	-I$(SHARED_VK_RUNTIME_DIR)/include \
	-I$(SHARED_VK_RENDERER_DIR)/include
PROGRAM_CPPFLAGS += \
	-DCONNECTED_MECHANICS_SHARED_SOURCE_COMMIT=\"$(SHARED_SOURCE_COMMIT)\" \
	-DCONNECTED_MECHANICS_SHARED_INTEGRATION_MODE=\"$(SHARED_INTEGRATION_MODE)\"

VULKAN_CFLAGS := $(shell pkg-config --cflags vulkan 2>/dev/null)
SDL_CFLAGS := $(shell pkg-config --cflags sdl2 2>/dev/null)
VULKAN_LIBS := $(shell pkg-config --libs vulkan 2>/dev/null)
SDL_LIBS := $(shell pkg-config --libs sdl2 2>/dev/null)
SDL_TTF_CFLAGS := $(shell pkg-config --cflags SDL2_ttf 2>/dev/null)
SDL_TTF_LIBS := $(shell pkg-config --libs SDL2_ttf 2>/dev/null)
VULKAN_VALIDATION_PREFIX := $(shell HOMEBREW_NO_ANALYTICS=1 brew --prefix vulkan-validationlayers 2>/dev/null)

PROGRAM_CPPFLAGS += -DKIT_RENDER_ENABLE_VK_BACKEND=1 \
	-DVK_RUNTIME_BUILD_VERSION=\"$(strip $(shell sed -n '1p' $(SHARED_VK_RUNTIME_DIR)/VERSION))\" \
	$(VULKAN_CFLAGS) $(SDL_TTF_CFLAGS) -D_THREAD_SAFE -DVK_USE_PLATFORM_METAL_EXT \
	-DVK_RENDERER_SHADER_ROOT=\"$(abspath $(SHARED_VK_RENDERER_DIR))\" \
	-DCONNECTED_MECHANICS_VK_RESOURCE_ROOT=\"$(abspath $(SHARED_VK_RENDERER_DIR))\" \
	-DCONNECTED_MECHANICS_MECHANICS_VISUAL_RESOURCE_ROOT=\"$(abspath assets/mechanics)\"

PROGRAM_CFLAGS += -pthread
LDLIBS += -pthread
LDLIBS += $(VULKAN_LIBS) $(SDL_TTF_LIBS)
ifeq ($(shell uname -s),Darwin)
LDLIBS += -framework Metal -framework QuartzCore -framework Cocoa \
	-framework IOKit -framework CoreVideo -framework CoreText -framework CoreGraphics -framework CoreFoundation
ifneq ($(VULKAN_VALIDATION_PREFIX),)
VULKAN_VALIDATION_RPATH := -Wl,-rpath,$(VULKAN_VALIDATION_PREFIX)/lib
ifeq ($(filter $(VULKAN_VALIDATION_RPATH),$(LDFLAGS)),)
LDFLAGS += $(VULKAN_VALIDATION_RPATH)
endif
endif
endif

# P5 accepted surface: existing managed mesh contract and supporting codecs.
CMS_SURFACE_SHARED_NAMES := core_mesh_asset core_mesh_asset_runtime_document core_object core_units cJSON
CMS_SURFACE_SHARED_OBJECTS := $(addprefix $(OBJ_DIR)/shared/,$(addsuffix .o,$(CMS_SURFACE_SHARED_NAMES)))
SHARED_LINK_OBJECTS += $(CMS_SURFACE_SHARED_OBJECTS)
PROGRAM_CPPFLAGS += $(foreach m,core_mesh_asset core_object core_units,-I$(SHARED_ROOT)/core/$(m)/include)

# Existing kit_ui0.18 optional ordinary surface/SDL interaction units.
SHARED_ORDINARY_OBJECTS := $(addprefix $(OBJ_DIR)/shared/kit_ui_,$(addsuffix .o,interaction interaction_sdl surface))
SHARED_LINK_OBJECTS += $(SHARED_ORDINARY_OBJECTS)
