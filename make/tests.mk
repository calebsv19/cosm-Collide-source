app-shell-state-contract: $(APP_SHELL_STATE_CONTRACT_BIN)
	$(APP_SHELL_STATE_CONTRACT_BIN)

$(APP_SHELL_STATE_CONTRACT_BIN): tests/app_shell_state_contract.c src/app/app_shell_state.c src/app/app_shell_state.h src/input/ball_bounce_sim_input_routing.c src/input/ball_bounce_sim_input_routing.h src/app/ball_bounce_sim_types.h | $(CONTRACT_BUILD_DIR)
	$(L4_CLANG) $(CLANG_CFLAGS) $(SDL_CFLAGS) tests/app_shell_state_contract.c src/app/app_shell_state.c src/input/ball_bounce_sim_input_routing.c -o $@ $(SDL_LDFLAGS) $(SDL_LIBS)

app-session-menu-contract: $(APP_SESSION_MENU_CONTRACT_BIN)
	$(APP_SESSION_MENU_CONTRACT_BIN)

$(APP_SESSION_MENU_CONTRACT_BIN): tests/app_session_menu_contract.c src/app/app_session_control.c src/app/app_simulation_menu_model.c src/app/app_simulation_menu_search.c src/app/app_simulation_menu_style.c src/app/app_simulation_menu_layout.c src/render/ball_bounce_sim_viewport.c src/render/ball_bounce_sim_render3d_viewport.c src/catalog/simulation_catalog.c src/schedule/simulation_schedule.c src/scene/scene_project.c src/scene/scene_library.c $(SCENE_IO_SRC) $(SHARED_ROOT)/core/core_theme/src/core_theme.c $(SHARED_ROOT)/core/core_font/src/core_font.c | $(CONTRACT_BUILD_DIR)
	$(L4_CLANG) $(CLANG_CFLAGS) $(SDL_CFLAGS) tests/app_session_menu_contract.c src/app/app_session_control.c src/app/app_simulation_menu_model.c src/app/app_simulation_menu_search.c src/app/app_simulation_menu_style.c src/app/app_simulation_menu_layout.c src/render/ball_bounce_sim_viewport.c src/render/ball_bounce_sim_render3d_viewport.c src/catalog/simulation_catalog.c src/schedule/simulation_schedule.c src/scene/scene_project.c src/scene/scene_library.c $(SCENE_IO_SRC) $(SHARED_ROOT)/core/core_theme/src/core_theme.c $(SHARED_ROOT)/core/core_font/src/core_font.c -o $@ $(SDL_LDFLAGS) $(SDL_LIBS) -lm

scene-project-library-contract: $(SCENE_PROJECT_LIBRARY_CONTRACT_BIN)
	$(SCENE_PROJECT_LIBRARY_CONTRACT_BIN)

$(SCENE_PROJECT_LIBRARY_CONTRACT_BIN): tests/scene_project_library_contract.c src/catalog/simulation_catalog.c src/schedule/simulation_schedule.c src/scene/scene_project.c src/scene/scene_library.c $(SCENE_IO_SRC) src/launch/simulation_launch_resolver.c | $(CONTRACT_BUILD_DIR)
	$(L4_CLANG) $(CLANG_CFLAGS) tests/scene_project_library_contract.c src/catalog/simulation_catalog.c src/schedule/simulation_schedule.c src/scene/scene_project.c src/scene/scene_library.c $(SCENE_IO_SRC) src/launch/simulation_launch_resolver.c -o $@

simulation-schedule-contract: $(SIMULATION_SCHEDULE_CONTRACT_BIN)
	$(SIMULATION_SCHEDULE_CONTRACT_BIN)

$(SIMULATION_SCHEDULE_CONTRACT_BIN): tests/simulation_schedule_contract.c src/catalog/simulation_catalog.c src/schedule/simulation_schedule.c | $(CONTRACT_BUILD_DIR)
	$(L4_CLANG) $(CLANG_CFLAGS) tests/simulation_schedule_contract.c src/catalog/simulation_catalog.c src/schedule/simulation_schedule.c -o $@

rigid-shape-contract: $(RIGID_SHAPE_CONTRACT_BIN)
	$(RIGID_SHAPE_CONTRACT_BIN)

$(RIGID_SHAPE_CONTRACT_BIN): src/physics/collision2d/collision_shapes_2d.c src/physics/collision2d/collision_shapes_2d.h tests/rigid_shape_contract.c | $(CONTRACT_BUILD_DIR)
	$(L4_CLANG) $(CLANG_CFLAGS) -Isrc tests/rigid_shape_contract.c src/physics/collision2d/collision_shapes_2d.c -o $@ -lm

collision-geometry-contract: $(COLLISION_GEOMETRY_CONTRACT_BIN)
	$(COLLISION_GEOMETRY_CONTRACT_BIN)

$(COLLISION_GEOMETRY_CONTRACT_BIN): src/physics/collision2d/collision_geometry_2d.c src/physics/collision2d/collision_geometry_2d.h src/physics/collision2d/collision_shapes_2d.c src/physics/collision2d/collision_shapes_2d.h tests/collision_geometry_contract.c | $(CONTRACT_BUILD_DIR)
	$(L4_CLANG) $(CLANG_CFLAGS) -Isrc tests/collision_geometry_contract.c src/physics/collision2d/collision_geometry_2d.c src/physics/collision2d/collision_shapes_2d.c -o $@ -lm

rigid-body-contract: $(RIGID_BODY_CONTRACT_BIN)
	$(RIGID_BODY_CONTRACT_BIN)

$(RIGID_BODY_CONTRACT_BIN): src/physics/collision2d/collision_shapes_2d.c src/physics/collision2d/collision_shapes_2d.h src/physics/rigid2d/rigid_body_2d.c src/physics/rigid2d/rigid_body_2d.h tests/rigid_body_contract.c | $(CONTRACT_BUILD_DIR)
	$(L4_CLANG) $(CLANG_CFLAGS) -Isrc tests/rigid_body_contract.c src/physics/rigid2d/rigid_body_2d.c src/physics/collision2d/collision_shapes_2d.c -o $@ -lm

rigid-world-contract: $(RIGID_WORLD_CONTRACT_BIN)
	$(RIGID_WORLD_CONTRACT_BIN)

$(RIGID_WORLD_CONTRACT_BIN): src/physics/collision2d/collision_shapes_2d.c src/physics/collision2d/collision_shapes_2d.h src/physics/rigid2d/rigid_body_2d.c src/physics/rigid2d/rigid_body_2d.h src/physics/rigid2d/rigid_world_2d.c src/physics/rigid2d/rigid_world_2d.h tests/rigid_world_contract.c src/app/ball_bounce_sim_types.h | $(CONTRACT_BUILD_DIR)
	$(L4_CLANG) $(CLANG_CFLAGS) $(SDL_CFLAGS) -Isrc tests/rigid_world_contract.c src/physics/rigid2d/rigid_world_2d.c src/physics/rigid2d/rigid_body_2d.c src/physics/collision2d/collision_shapes_2d.c -o $@ -lm

rigid-solver-contract: $(RIGID_SOLVER_CONTRACT_BIN)
	$(RIGID_SOLVER_CONTRACT_BIN)

$(RIGID_SOLVER_CONTRACT_BIN): src/physics/collision2d/collision_shapes_2d.c src/physics/collision2d/collision_shapes_2d.h src/physics/collision2d/collision_manifold_2d.c src/physics/collision2d/collision_manifold_2d.h src/physics/rigid2d/rigid_body_2d.c src/physics/rigid2d/rigid_body_2d.h src/physics/rigid2d/rigid_solver_2d.c src/physics/rigid2d/rigid_solver_2d.h tests/rigid_solver_contract.c | $(CONTRACT_BUILD_DIR)
	$(L4_CLANG) $(CLANG_CFLAGS) -Isrc tests/rigid_solver_contract.c src/physics/rigid2d/rigid_solver_2d.c src/physics/rigid2d/rigid_body_2d.c src/physics/collision2d/collision_manifold_2d.c src/physics/collision2d/collision_shapes_2d.c -o $@ -lm
