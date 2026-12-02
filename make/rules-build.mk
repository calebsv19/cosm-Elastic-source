all: build

build: $(APP_BIN)

$(APP_BIN): $(APP_OBJECTS) | $(BIN_DIR)
	$(PROGRAM_CC) $(LDFLAGS) $(APP_OBJECTS) -o $@ $(LDLIBS)

$(OBJ_DIR)/%.o: %.c
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

$(BIN_DIR) $(TEST_DIR):
	mkdir -p "$@"

-include $(DEPENDENCY_FILES)

$(OBJ_DIR)/%.o: %.m
	@mkdir -p "$(dir $@)"
	$(PROGRAM_CC) $(PROGRAM_CPPFLAGS) $(PROGRAM_CFLAGS) $(DEPFLAGS) -c $< -o $@

.PHONY: checkpoint-abi-refresh
checkpoint-abi-refresh:
$(OBJ_DIR)/src/control/control_checkpoint.o: checkpoint-abi-refresh
