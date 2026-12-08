CC      ?= gcc
CFLAGS  := -std=c99 -Wall -Wextra -O1 -I../src
BUILD   := build

all: $(BUILD)/test_bms_logic
	./$(BUILD)/test_bms_logic

$(BUILD)/test_bms_logic: test_bms_logic.c ../src/bms_logic.c ../src/bms_logic.h ../src/bms_config.h
	mkdir -p $(BUILD)
	$(CC) $(CFLAGS) -o $@ test_bms_logic.c ../src/bms_logic.c -lm

clean:
	rm -rf $(BUILD)

.PHONY: all clean
