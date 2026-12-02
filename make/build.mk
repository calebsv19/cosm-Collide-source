clang-build: shared-input-parity $(CLANG_BIN)

$(VK_RUNTIME_LIB): $(VK_RUNTIME_DEPS) | build-output-root
	$(MAKE) -B -C $(VK_RUNTIME_DIR) BUILD_DIR="$(abspath $(BUILD_DIR))/shared/vk_runtime" CC="python3 $(abspath scripts/host_compile.py) -- $(CLANG)" $(VK_RUNTIME_LIB)

# The adopted renderer Makefile hardcodes build/. Compile its unchanged sources
# here so application builds never write into the shared source checkout.
VK_RENDERER_OBJECTS := $(patsubst $(VK_RENDERER_DIR)/src/%.c,$(abspath $(BUILD_DIR))/shared/vk_renderer/obj/%.o,$(wildcard $(VK_RENDERER_DIR)/src/*.c))
$(VK_RENDERER_LIB): $(VK_RENDERER_OBJECTS) | build-output-root
	mkdir -p "$(dir $@)"
	ar rcs "$@" $(VK_RENDERER_OBJECTS)
$(abspath $(BUILD_DIR))/shared/vk_renderer/obj/%.o: $(VK_RENDERER_DIR)/src/%.c $(VK_RENDERER_DEPS) | build-output-root
	mkdir -p "$(dir $@)"
	$(L4_CLANG) -O2 -std=c11 -Wall -Wextra -Wpedantic -I$(VK_RENDERER_DIR)/include -I$(VK_RUNTIME_DIR)/include $(VULKAN_CFLAGS) $(SDL_CFLAGS) -D_THREAD_SAFE -DVK_USE_PLATFORM_METAL_EXT -DVK_RENDERER_SHADER_ROOT=\"$(abspath $(VK_RENDERER_DIR))\" -MMD -MP -c "$<" -o "$@"
-include $(VK_RENDERER_OBJECTS:.o=.d)

# Conservatively watch adopted modules as well as exact compiler-discovered
# dependencies. No global shared source discovery or implicit source adoption.
APP_HEADER_ROOTS := src include $(sort $(dir $(filter $(SHARED_ROOT)/%,$(CLANG_SRC)))) $(sort $(patsubst -I%,%,$(filter -I%,$(SHARED_CFLAGS) $(CORE_RIGID2D_CFLAGS))))
APP_HEADER_ROOTS += $(SHARED_ROOT)/kit/kit_ui/include $(SHARED_ROOT)/kit/kit_render/include
APP_HEADERS := $(shell find $(APP_HEADER_ROOTS) -type f \( -name '*.h' -o -name '*.inc' \) 2>/dev/null)
APP_BUILD_RULES := Makefile $(wildcard make/*.mk) $(wildcard scripts/*_identity.py)
-include $(CLANG_BIN).d

$(CLANG_BIN): $(CLANG_SRC) $(APP_HEADERS) $(APP_BUILD_RULES) $(VULKAN_APP_LIBS) | $(CLANG_BUILD_DIR)
	mkdir -p $(dir $@)
	$(L4_CLANG) $(CLANG_APP_CFLAGS) $(SDL_CFLAGS) $(CLANG_SRC) $(VULKAN_APP_LIBS) -o $@ $(SDL_LDFLAGS) $(SDL_LIBS) $(VULKAN_LIBS) $(VULKAN_FRAMEWORKS)
