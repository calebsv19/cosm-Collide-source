SDL_CFLAGS :=
SDL_LDFLAGS :=
SDL_LIBS := -lSDL2 -lm
SDL_TTF_CFLAGS := $(shell pkg-config --cflags SDL2_ttf 2>/dev/null)
SDL_TTF_LDFLAGS := $(shell pkg-config --libs-only-L SDL2_ttf 2>/dev/null)
SDL_TTF_LIBS := $(shell pkg-config --libs-only-l SDL2_ttf 2>/dev/null)
SDL_CFLAGS += $(SDL_TTF_CFLAGS)
SDL_LDFLAGS += $(SDL_TTF_LDFLAGS)
SDL_LIBS += $(SDL_TTF_LIBS)

ifeq ($(UNAME_S),Darwin)
  ifneq ($(wildcard /opt/homebrew/include/SDL2/SDL.h),)
    SDL_CFLAGS += -I/opt/homebrew/include -D_THREAD_SAFE
    SDL_LDFLAGS += -L/opt/homebrew/lib
  endif
  ifneq ($(wildcard /usr/local/include/SDL2/SDL.h),)
    SDL_CFLAGS += -I/usr/local/include -D_THREAD_SAFE
    SDL_LDFLAGS += -L/usr/local/lib
  endif
endif

ifeq ($(strip $(SDL_CFLAGS)),)
  SDL_CFLAGS := $(shell pkg-config --cflags sdl2 2>/dev/null)
endif
ifeq ($(strip $(SDL_LDFLAGS) $(SDL_LIBS)),)
  SDL_LDFLAGS := $(shell pkg-config --libs-only-L sdl2 2>/dev/null)
  SDL_LIBS := $(shell pkg-config --libs-only-l sdl2 2>/dev/null)
endif
ifeq ($(strip $(SDL_CFLAGS)),)
  SDL_CFLAGS := $(shell sdl2-config --cflags 2>/dev/null)
endif
ifeq ($(strip $(SDL_LDFLAGS) $(SDL_LIBS)),)
  SDL_LDFLAGS := $(shell sdl2-config --libs 2>/dev/null)
endif

ifeq ($(strip $(SDL_CFLAGS)),)
  SDL_CFLAGS := -I/opt/homebrew/include -D_THREAD_SAFE
endif
ifeq ($(strip $(SDL_LDFLAGS)),)
  SDL_LDFLAGS := -L/opt/homebrew/lib
endif

CSTD := -std=c11
WARN := -Wall -Wextra -Wpedantic
DEBUG := -O0 -g
COMMON_CFLAGS := $(CSTD) $(WARN) $(DEBUG)
SHARED_CFLAGS := -I$(SHARED_ROOT)/core/core_collision3d/include -I$(SHARED_ROOT)/shape/external/cjson -Iinclude -Isrc -I$(FISICS_INCLUDE_DIR) -I$(SHARED_ROOT)/core/core_base/include -I$(SHARED_ROOT)/core/core_io/include -I$(SHARED_ROOT)/core/core_object/include -I$(SHARED_ROOT)/core/core_units/include -I$(SHARED_ROOT)/core/core_mesh_asset/include -I$(SHARED_ROOT)/core/core_mesh_compile/include -I$(SHARED_ROOT)/core/core_scene/include -I$(SHARED_ROOT)/core/core_sim/include -I$(SHARED_ROOT)/core/core_space/include -I$(SHARED_ROOT)/core/core_theme/include -I$(SHARED_ROOT)/core/core_font/include
CORE_COLLISION2D_CFLAGS := -I$(SHARED_ROOT)/core/core_collision2d/include
CORE_RIGID2D_CFLAGS := $(CORE_COLLISION2D_CFLAGS) -I$(SHARED_ROOT)/core/core_rigid2d/include
CLANG_CFLAGS := $(COMMON_CFLAGS) $(SHARED_CFLAGS) $(CORE_RIGID2D_CFLAGS)
APP_CORE_DEFAULT_DEFS := -DBALL_COLLISION2D_USE_CORE_CIRCLE_DEFAULT -DBALL_COLLISION2D_USE_CORE_BOX_DEFAULT -DBALL_COLLISION2D_USE_CORE_POLYGON_DEFAULT -DBALL_COLLISION2D_USE_CORE_COMPOUND_DESCRIPTOR_OPT_IN
VULKAN_CFLAGS := $(shell pkg-config --cflags vulkan 2>/dev/null)
VULKAN_LIBS := $(shell pkg-config --libs vulkan 2>/dev/null)
ifeq ($(strip $(VULKAN_CFLAGS)),)
  VULKAN_CFLAGS := -I/opt/homebrew/include
endif
ifeq ($(strip $(VULKAN_LIBS)),)
  VULKAN_LIBS := -L/opt/homebrew/lib -lvulkan
endif
VK_RUNTIME_DIR := $(SHARED_ROOT)/vk_runtime
VK_RENDERER_DIR := $(SHARED_ROOT)/vk_renderer
VK_RUNTIME_LIB := $(abspath $(BUILD_DIR))/shared/vk_runtime/lib/libvkruntime.a
VK_RENDERER_LIB := $(abspath $(BUILD_DIR))/shared/vk_renderer/lib/libvkrenderer.a
VK_RUNTIME_DEPS := $(shell find $(VK_RUNTIME_DIR)/src $(VK_RUNTIME_DIR)/include -type f 2>/dev/null) $(VK_RUNTIME_DIR)/VERSION $(VK_RUNTIME_DIR)/Makefile
VK_RENDERER_DEPS := $(shell find $(VK_RENDERER_DIR)/src $(VK_RENDERER_DIR)/include -type f 2>/dev/null) $(VK_RENDERER_DIR)/VERSION $(VK_RENDERER_DIR)/Makefile
VULKAN_APP_LIBS := $(VK_RENDERER_LIB) $(VK_RUNTIME_LIB)
VULKAN_FRAMEWORKS :=
ifeq ($(UNAME_S),Darwin)
  VULKAN_FRAMEWORKS := -framework Metal -framework QuartzCore -framework Cocoa -framework IOKit -framework CoreVideo
endif
VULKAN_APP_CFLAGS := $(VULKAN_CFLAGS) -I$(VK_RUNTIME_DIR)/include -I$(VK_RENDERER_DIR)/include -DBALL_BOUNCE_SIM_USE_VULKAN=1 -DVK_USE_PLATFORM_METAL_EXT -DBALL_BOUNCE_SIM_VK_RENDERER_ROOT=\"$(abspath $(VK_RENDERER_DIR))\"
CLANG_APP_CFLAGS := $(CLANG_CFLAGS) $(APP_CORE_DEFAULT_DEFS) $(VULKAN_APP_CFLAGS)
ifneq ($(strip $(BALL_APP_DISPLAY_NAME)),)
CLANG_APP_CFLAGS += '-DBALL_APP_DISPLAY_NAME="$(BALL_APP_DISPLAY_NAME)"'
endif
FISICS_FLAGS := --overlay=physics-units
FISICS_APP_CFLAGS := $(FISICS_FLAGS) $(SHARED_CFLAGS) $(CORE_RIGID2D_CFLAGS) $(SDL_CFLAGS) $(APP_CORE_DEFAULT_DEFS) -DBALL_BOUNCE_SIM_SINGLE_THREAD_RECORDER=1
VISUAL_ARTIFACT_DIR := $(BUILD_DIR)/visual_artifacts
