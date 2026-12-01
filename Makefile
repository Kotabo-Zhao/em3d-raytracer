CC      ?= gcc
CFLAGS  := -O2 -std=c11 -Wall -Wextra -Wno-unused-parameter -Iinclude -Isrc/core
LDFLAGS := -lm

UNAME_S := $(shell uname -s 2>/dev/null || echo Windows)
ifeq ($(UNAME_S),Windows)
    SRV_LDFLAGS := $(LDFLAGS) -lws2_32
else
    LDFLAGS += -lpthread
    SRV_LDFLAGS := $(LDFLAGS)
endif

BUILD_DIR := build
CORE_SRCS := \
    src/core/platform.c src/core/scene.c src/core/curved.c src/core/rt3.c \
    src/core/channel.c src/core/models.c src/core/interf.c src/core/phy_legacy.c \
    src/core/rawce.c src/core/ne_engine.c src/core/mimo_rx.c src/core/pdcch_rx.c \
    src/core/nrldpc.c src/core/nr_phy.c

CORE_OBJS := $(patsubst src/core/%.c,$(BUILD_DIR)/obj/%.o,$(CORE_SRCS))
CORE_LIB  := $(BUILD_DIR)/libem3d_core.a
CLI_BIN   := $(BUILD_DIR)/em3d_cli
SRV_BIN   := $(BUILD_DIR)/em3d_server
TEST_BINS := $(BUILD_DIR)/test_rt3_physics $(BUILD_DIR)/test_nr_3gpp $(BUILD_DIR)/test_nr_baseband $(BUILD_DIR)/test_nr_rx_algos

.PHONY: all test clean

all: $(CORE_LIB) $(CLI_BIN) $(SRV_BIN)

$(BUILD_DIR)/obj:
	mkdir -p $(BUILD_DIR)/obj

$(BUILD_DIR)/obj/%.o: src/core/%.c | $(BUILD_DIR)/obj
	$(CC) $(CFLAGS) -c $< -o $@

$(CORE_LIB): $(CORE_OBJS)
	ar rcs $@ $^

$(CLI_BIN): src/cli/main.c $(CORE_LIB)
	$(CC) $(CFLAGS) src/cli/main.c $(CORE_LIB) -o $@ $(LDFLAGS)

$(SRV_BIN): src/server/em3d_server.c $(CORE_LIB)
	$(CC) $(CFLAGS) src/server/em3d_server.c $(CORE_LIB) -o $@ $(SRV_LDFLAGS)

$(BUILD_DIR)/test_%: tests/test_%.c $(CORE_LIB)
	$(CC) $(CFLAGS) $< $(CORE_LIB) -o $@ $(LDFLAGS)

test: $(TEST_BINS)
	@set -e; \
	for t in $(TEST_BINS); do \
		echo "=== Running $$t ==="; \
		./$$t; \
	done; \
	echo "ALL UNIT TESTS PASSED!"

clean:
	rm -rf $(BUILD_DIR)
