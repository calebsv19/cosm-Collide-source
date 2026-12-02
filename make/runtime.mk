run-headless-smoke: clang-build
	$(CLANG_BIN) --validate-scenarios
	$(CLANG_BIN) --headless-summary=impact-gauntlet > $(BUILD_DIR)/clang/run_headless_smoke_summary.txt
	$(OUTPUT_GUARD) reset --child $(BUILD_DIR)/run_headless_smoke
	$(CLANG_BIN) --headless-run=impact-gauntlet --output-dir=$(BUILD_DIR)/run_headless_smoke
	test -f $(BUILD_DIR)/run_headless_smoke/summary.json
	test -f $(BUILD_DIR)/run_headless_smoke/preview.bmp
