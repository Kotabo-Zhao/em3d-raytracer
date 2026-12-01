CC      ?= gcc
CFLAGS  := -O2 -std=c11 -Wall -Wextra -Wno-unused-parameter -Iinclude -Isrc/core
LDFLAGS := -lm

UNAME_S := $(shell uname -s 2>/dev/null || echo Windows)
ifneq ($(UNAME_S),Windows)
    LDFLAGS += -lpthread
endif

BUILD_DIR := build
CORE_SRCS := \
    src/core/platform.c src/core/scene.c src/core/curved.c src/core/rt3.c \
    src/core/channel.c src/core/models.c src/core/interf.c src/core/phy_legacy.c \
    src/core/rawce.c src/core/ne_engine.c src/core/mimo_rx.c src/core/pdcch_rx.c \
    src/core/nrldpc.c src/core/nr_phy.c

GUI_SRCS := \
    src/gui_win32/main.c src/gui_win32/app.c src/gui_win32/glcore.c \
    src/gui_win32/gfx.c src/gui_win32/render.c src/gui_win32/ui.c

CORE_OBJS := $(patsubst src/core/%.c,$(BUILD_DIR)/obj/%.o,$(CORE_SRCS))
CORE_LIB  := $(BUILD_DIR)/libem3d_core.a
CLI_BIN   := $(BUILD_DIR)/em3d_cli
TEST_BINS := $(BUILD_DIR)/test_rt3_physics $(BUILD_DIR)/test_nr_3gpp $(BUILD_DIR)/test_nr_baseband $(BUILD_DIR)/test_nr_rx_algos

WINCC     ?= x86_64-w64-mingw32-gcc
WINFLAGS  := -O2 -std=c11 -Wall -Wextra -Wno-unused-parameter -DUNICODE -D_UNICODE -Iinclude -Isrc/core -Isrc/gui_win32
WINLIBS   := -mwindows -municode -static-libgcc -lopengl32 -lgdi32 -luser32 -lcomdlg32 -ldwmapi -lm

.PHONY: all test win64 clean

all: $(CORE_LIB) $(CLI_BIN)

$(BUILD_DIR)/obj:
	mkdir -p $(BUILD_DIR)/obj

$(BUILD_DIR)/obj/%.o: src/core/%.c | $(BUILD_DIR)/obj
	$(CC) $(CFLAGS) -c $< -o $@

$(CORE_LIB): $(CORE_OBJS)
	ar rcs $@ $^

$(CLI_BIN): src/cli/main.c $(CORE_LIB)
	$(CC) $(CFLAGS) src/cli/main.c $(CORE_LIB) -o $@ $(LDFLAGS)

$(BUILD_DIR)/test_%: tests/test_%.c $(CORE_LIB)
	$(CC) $(CFLAGS) $< $(CORE_LIB) -o $@ $(LDFLAGS)

test: $(TEST_BINS)
	@set -e; \
	for t in $(TEST_BINS); do \
		echo "=== Running $$t ==="; \
		./$$t; \
	done; \
	echo "ALL UNIT TESTS PASSED!"

win64: | $(BUILD_DIR)/obj
	$(WINCC) $(WINFLAGS) $(CORE_SRCS) $(GUI_SRCS) -o $(BUILD_DIR)/em3d_studio.exe $(WINLIBS)
	@echo "[OK] Built $(BUILD_DIR)/em3d_studio.exe"

clean:
	rm -rf $(BUILD_DIR)
