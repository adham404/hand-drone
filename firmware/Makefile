# Host tests of the shared firmware code: make -C firmware test
CC ?= cc
CFLAGS ?= -std=gnu11 -O2 -Wall -Wextra -Werror -Wno-unused-parameter
COMMON := common/src/mapping.c common/src/protocol.c common/src/fusion.c common/src/link_logic.c
TESTS := $(wildcard common/tests/*.c)
BUILD := build/host

test: $(BUILD)/tests
	$(BUILD)/tests

$(BUILD)/fixtures_data.h: ../spec/fixtures/control-mapping.json ../spec/tools/fixtures-to-c.mjs
	mkdir -p $(BUILD)
	node ../spec/tools/fixtures-to-c.mjs $@

$(BUILD)/tests: $(COMMON) $(TESTS) $(BUILD)/fixtures_data.h $(wildcard common/include/hd/*.h)
	$(CC) $(CFLAGS) -Icommon/include -Icommon/tests -I$(BUILD) $(COMMON) $(TESTS) -lm -o $@

clean:
	rm -rf build

.PHONY: test clean
