.DEFAULT_GOAL := all

UNAME_S := $(shell uname -s)
PROGRAM := ball_bounce_sim
BUILD_DIR ?= build/working
SHARED_ROOT ?= $(CURDIR)/dependencies/shared
FISICS_INCLUDE_DIR := $(CURDIR)/third_party/fisics-headers/include
CLANG ?= clang

ifeq ($(wildcard $(SHARED_ROOT)/core/core_sim/src/core_sim.c),)
$(error Prepare the pinned inputs with tools/prepare_dependencies.py as described in README.md)
endif
L4_CLANG = python3 scripts/host_compile.py -- $(CLANG)

OUTPUT_GUARD := python3 scripts/build_output_guard.py --repo "$(CURDIR)" --root "$(abspath $(BUILD_DIR))"
OUTPUT_ROOT_ERROR := $(shell $(OUTPUT_GUARD) check 2>&1)
ifneq ($(strip $(OUTPUT_ROOT_ERROR)),)
$(error $(OUTPUT_ROOT_ERROR))
endif

CLANG_BUILD_DIR := $(BUILD_DIR)/clang
CLANG_BIN := $(CLANG_BUILD_DIR)/$(PROGRAM)
CONTRACT_BUILD_DIR := $(BUILD_DIR)/contracts
APP_SHELL_STATE_CONTRACT_BIN := $(CONTRACT_BUILD_DIR)/app_shell_state_contract
APP_SESSION_MENU_CONTRACT_BIN := $(CONTRACT_BUILD_DIR)/app_session_menu_contract
SCENE_PROJECT_LIBRARY_CONTRACT_BIN := $(CONTRACT_BUILD_DIR)/scene_project_library_contract
SIMULATION_SCHEDULE_CONTRACT_BIN := $(CONTRACT_BUILD_DIR)/simulation_schedule_contract
RIGID_SHAPE_CONTRACT_BIN := $(CONTRACT_BUILD_DIR)/rigid_shape_contract
COLLISION_GEOMETRY_CONTRACT_BIN := $(CONTRACT_BUILD_DIR)/collision_geometry_contract
RIGID_BODY_CONTRACT_BIN := $(CONTRACT_BUILD_DIR)/rigid_body_contract
RIGID_WORLD_CONTRACT_BIN := $(CONTRACT_BUILD_DIR)/rigid_world_contract
RIGID_SOLVER_CONTRACT_BIN := $(CONTRACT_BUILD_DIR)/rigid_solver_contract
SOURCE_CONTRACTS := app-shell-state-contract app-session-menu-contract scene-project-library-contract \
                    simulation-schedule-contract rigid-shape-contract collision-geometry-contract \
                    rigid-body-contract rigid-world-contract rigid-solver-contract

include make/sources.mk
include make/flags.mk
include make/identity.mk
include make/build.mk
include make/runtime.mk
include make/tests.mk

.PHONY: all test clang-build run-headless-smoke shared-input-parity build-output-root $(SOURCE_CONTRACTS)
all: clang-build
test: run-headless-smoke $(SOURCE_CONTRACTS)

shared-input-parity:
	@python3 scripts/verify_shared_inputs.py --shared-root "$(SHARED_ROOT)"

build-output-root: shared-input-parity
	@$(OUTPUT_GUARD) claim

$(CLANG_BUILD_DIR) $(CONTRACT_BUILD_DIR): | build-output-root
	mkdir -p "$@"

SOURCE_TEST_BINS := $(addprefix $(CONTRACT_BUILD_DIR)/,$(subst -,_,$(SOURCE_CONTRACTS)))
$(CLANG_BIN) $(SOURCE_TEST_BINS): | shared-input-parity
-include $(wildcard $(CONTRACT_BUILD_DIR)/*.d)
