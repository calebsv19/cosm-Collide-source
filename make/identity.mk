# Use the release's scene, checkpoint, and control-support identity generators.
SESSION_FLAGS := $(COMMON_CFLAGS) $(SHARED_CFLAGS)
SCENE_HEADERS := -I$(SHARED_ROOT)/core/core_scene_compile/include
SCENE_FLAGS := $(SESSION_FLAGS) $(SCENE_HEADERS) -I$(SHARED_ROOT)/core/core_time/include
CONTROL_HEADERS := -I$(SHARED_ROOT)/core/core_jobs/include -I$(SHARED_ROOT)/core/core_time/include -I$(SHARED_ROOT)/core/core_headless_job/include
WORKBENCH_HEADERS := -I$(SHARED_ROOT)/kit/kit_ui/include -I$(SHARED_ROOT)/kit/kit_render/include

SESSION_ID := $(shell python3 scripts/session_engine_identity.py --compiler '$(CLANG)' --flags='$(SESSION_FLAGS)' --shared-root '$(SHARED_ROOT)')
SCENE_ID := $(shell python3 scripts/scene_engine_identity.py --compiler '$(CLANG)' --flags='$(SCENE_FLAGS)' --shared-root '$(SHARED_ROOT)')
CONTROL_ID := $(shell python3 scripts/control_support_identity.py '$(SHARED_ROOT)')

CLANG_APP_CFLAGS += $(WORKBENCH_HEADERS) $(SCENE_HEADERS) $(CONTROL_HEADERS)
CLANG_APP_CFLAGS += -DBALL_SESSION_ENGINE_ID=\"$(SESSION_ID)\" -DBALL_SCENE_ENGINE_SHA256=\"$(SCENE_ID)\" -DBALL_CONTROL_SUPPORT_SHA256=\"$(CONTROL_ID)\"

.PHONY: identity-check
identity-check:
$(BUILD_DIR)/engine-identities.txt: identity-check | build-output-root
	@test "$(shell printf '%s\n' '$(SESSION_ID)' '$(SCENE_ID)' '$(CONTROL_ID)' | grep -cE '^[0-9a-f]{64}$$')" -eq 3
	@printf '%s\n' '$(SESSION_ID)' '$(SCENE_ID)' '$(CONTROL_ID)' > "$@.tmp"
	@cmp -s "$@.tmp" "$@" || mv "$@.tmp" "$@"
	@rm -f "$@.tmp"

$(CLANG_BIN): $(BUILD_DIR)/engine-identities.txt
