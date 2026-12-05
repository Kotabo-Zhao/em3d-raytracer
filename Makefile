CC      ?= gcc
CFLAGS  := -O3 -funroll-loops -fno-math-errno -fno-trapping-math -std=c11 -Wall -Wextra -Wno-unused-parameter -Iinclude -Isrc/core
LDFLAGS := -lm
# 供 sanitizer 等变体构建追加编译/链接选项 (见 tsan / asan 目标)
EXTRA_CFLAGS  ?=
EXTRA_LDFLAGS ?=
CFLAGS  += $(EXTRA_CFLAGS)
LDFLAGS += $(EXTRA_LDFLAGS)

UNAME_S := $(shell uname -s 2>/dev/null || echo Windows)
# MSYS2/MinGW 下 uname -s 返回 MINGW64_NT-*/MSYS_NT-*/CYGWIN_NT-*, 但目标仍是 Windows:
# 没有 libdl.a (dlopen 等在 ucrt 里), 追加 -ldl 会让所有测试链接失败。
IS_WINDOWS := $(if $(filter Windows MINGW% MSYS% CYGWIN% %_NT-%,$(UNAME_S)),1,)
ifeq ($(IS_WINDOWS),)
    LDFLAGS += -lpthread -ldl
endif

BUILD_DIR := build
HDRS      := $(wildcard include/em3d/*.h)
GUI_HDRS  := $(wildcard src/gui_win32/*.hpp)
CORE_SRCS := \
    src/core/platform.c src/core/scene.c src/core/curved.c src/core/rt3.c \
    src/core/channel.c src/core/models.c src/core/interf.c src/core/phy_legacy.c \
    src/core/rawce.c src/core/ne_engine.c src/core/mimo_rx.c src/core/pdcch_rx.c \
    src/core/gpu_pack.c src/core/nrldpc.c src/core/nr_tx.c src/core/nr_ce.c src/core/nr_csi.c src/core/lte_turbo.c src/core/nr_phy.c src/core/nr_ic_audit.c \
    src/core/json.c src/core/npy.c src/core/nr_cfg.c src/core/nr_grid.c src/core/chan38901.c src/core/nr_rx.c src/core/nr_rf.c src/core/fxp.c src/core/nr_sls.c src/core/edu.c src/core/anim.c src/core/anim_lib.c src/core/trace.c src/core/algo.c

GL_C_SRCS := src/gui_win32/glcore.c src/gui_win32/gfx.c src/gui_win32/render.c
IMGUI_SRCS := \
    third_party/imgui/imgui.cpp third_party/imgui/imgui_draw.cpp \
    third_party/imgui/imgui_tables.cpp third_party/imgui/imgui_widgets.cpp \
    third_party/imgui/imgui_impl_win32.cpp third_party/imgui/imgui_impl_opengl3.cpp \
    third_party/implot/implot.cpp third_party/implot/implot_items.cpp \
    src/gui_win32/studio_app.cpp

# 源码版本写进库 (em3d_git_hash), 结果文件元数据据此追溯。只在版本变化时更新 stamp, 避免每次全量重编
GIT_HASH := $(shell git describe --always --dirty --abbrev=12 2>/dev/null || echo unknown)
GIT_STAMP = $(BUILD_DIR)/git_hash.stamp

CORE_OBJS := $(patsubst src/core/%.c,$(BUILD_DIR)/obj/%.o,$(CORE_SRCS))
CORE_LIB  := $(BUILD_DIR)/libem3d_core.a
CLI_BIN   := $(BUILD_DIR)/em3d_cli
BENCH_BIN := $(BUILD_DIR)/em3d_bench
TEST_BINS := $(BUILD_DIR)/test_rt3_physics $(BUILD_DIR)/test_nr_3gpp $(BUILD_DIR)/test_nr_baseband $(BUILD_DIR)/test_nr_rx_algos $(BUILD_DIR)/test_calibration_gold $(BUILD_DIR)/test_full_pipeline_coverage $(BUILD_DIR)/test_thread_safety $(BUILD_DIR)/test_gpu_pack $(BUILD_DIR)/test_bvh_brute $(BUILD_DIR)/test_run_meta $(BUILD_DIR)/test_nr_grid $(BUILD_DIR)/test_chan38901 $(BUILD_DIR)/test_nr_rx $(BUILD_DIR)/test_nr_rf $(BUILD_DIR)/test_fxp $(BUILD_DIR)/test_nr_sls $(BUILD_DIR)/test_edu $(BUILD_DIR)/test_anim $(BUILD_DIR)/test_trace $(BUILD_DIR)/test_algo $(BUILD_DIR)/test_trace_off

WINCC     ?= x86_64-w64-mingw32-gcc
WINCXX    ?= x86_64-w64-mingw32-g++
WIN_INC   := -Iinclude -Isrc/core -Isrc/gui_win32 -Ithird_party/imgui -Ithird_party/implot
WIN_CFLAGS:= -O3 -msse4.2 -funroll-loops -fno-math-errno -fno-trapping-math -std=c11 -DUNICODE -D_UNICODE $(WIN_INC)
WIN_CXXF  := -O3 -msse4.2 -std=c++17 -DUNICODE -D_UNICODE $(WIN_INC)
WIN_LIBS  := -mwindows -municode -static -static-libgcc -static-libstdc++ -lopengl32 -lgdi32 -luser32 -lcomdlg32 -ldwmapi -lm

WIN_C_OBJS   := $(patsubst %.c,$(BUILD_DIR)/winobj/%.o,$(CORE_SRCS) $(GL_C_SRCS))
WIN_CXX_OBJS := $(patsubst %.cpp,$(BUILD_DIR)/winobj/%.o,$(IMGUI_SRCS))

.PHONY: anim-gui-check rtl rtl-rom rtl-sim rtl-synth rtl-anim all test win64 gui gui-smoke package package-win quickstart-test clean tsan asan glsl-check bench bench-quick shared test-py algo-map

all: $(CORE_LIB) $(CLI_BIN)

$(BUILD_DIR)/obj:
	mkdir -p $(BUILD_DIR)/obj

$(BUILD_DIR)/obj/%.o: src/core/%.c $(HDRS) | $(BUILD_DIR)/obj
	$(CC) $(CFLAGS) -c $< -o $@

$(GIT_STAMP): FORCE | $(BUILD_DIR)/obj
	@echo '$(GIT_HASH)' | cmp -s - $@ || echo '$(GIT_HASH)' > $@
$(BUILD_DIR)/obj/platform.o: $(GIT_STAMP)
$(BUILD_DIR)/obj/platform.o: CFLAGS += -DEM3D_GIT_HASH='"$(GIT_HASH)"'
$(BUILD_DIR)/winobj/src/core/platform.o: $(GIT_STAMP)
$(BUILD_DIR)/winobj/src/core/platform.o: WIN_CFLAGS += -DEM3D_GIT_HASH='"$(GIT_HASH)"'
.PHONY: FORCE
FORCE:

$(CORE_LIB): $(CORE_OBJS)
	ar rcs $@ $^

$(CLI_BIN): src/cli/main.c $(CORE_LIB)
	$(CC) $(CFLAGS) src/cli/main.c $(CORE_LIB) -o $@ $(LDFLAGS)

$(BUILD_DIR)/test_%: tests/test_%.c tests/test_harness.h $(CORE_LIB)
	$(CC) $(CFLAGS) $< $(CORE_LIB) -o $@ $(LDFLAGS)

# Release 宏展开为空: 必须在包含 trace.h 之前定义 EM3D_TRACE=0
$(BUILD_DIR)/test_trace_off: tests/test_trace_off.c tests/test_harness.h $(CORE_LIB)
	$(CC) $(CFLAGS) -DEM3D_TRACE=0 $< $(CORE_LIB) -o $@ $(LDFLAGS)

algo-map:
	python3 tools/gen_algo_map.py docs/algo_map.json

$(BENCH_BIN): bench/em3d_bench.c $(CORE_LIB)
	$(CC) $(CFLAGS) bench/em3d_bench.c $(CORE_LIB) -o $@ $(LDFLAGS)

# Python 绑定 (tools/em3d.py, ctypes) 用的共享库: 同一组核心源码以 -fPIC 另编一份
PIC_OBJS  := $(patsubst src/core/%.c,$(BUILD_DIR)/picobj/%.o,$(CORE_SRCS))
SHARED_LIB := $(BUILD_DIR)/libem3d.so
$(BUILD_DIR)/picobj/%.o: src/core/%.c $(HDRS)
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -fPIC -c $< -o $@
$(BUILD_DIR)/picobj/platform.o: $(GIT_STAMP)
$(BUILD_DIR)/picobj/platform.o: CFLAGS += -DEM3D_GIT_HASH='"$(GIT_HASH)"'
$(SHARED_LIB): $(PIC_OBJS)
	$(CC) -shared $^ -o $@ $(LDFLAGS)
shared: $(SHARED_LIB)
test-py: $(SHARED_LIB) $(CLI_BIN)
	python3 tests/test_python_binding.py
	python3 tests/test_nr_grid_ref.py
	python3 tests/test_chan38901_ref.py
	python3 tests/test_nr_rx_ref.py
	python3 tests/test_nr_rf_ref.py
	python3 tests/test_fxp_ref.py
	python3 tests/test_nr_sls_ref.py

# 固定种子基准: 输出耗时与结果校验和 (校验和在重复/线程数之间不一致时退出码 2)
bench: $(BENCH_BIN)
	./$(BENCH_BIN) --csv $(BUILD_DIR)/bench.csv
bench-quick: $(BENCH_BIN)
	./$(BENCH_BIN) --quick --csv $(BUILD_DIR)/bench_quick.csv

test: $(TEST_BINS) $(CLI_BIN)
	@set -e; \
	for t in $(TEST_BINS); do \
		echo "=== Running $$t ==="; \
		./$$t; \
	done; \
	echo "=== Running tests/test_cli_repro.sh ==="; \
	sh tests/test_cli_repro.sh $(CLI_BIN); \
	echo "ALL UNIT TESTS PASSED!"

$(BUILD_DIR)/winobj/%.o: %.c $(HDRS)
	@mkdir -p $(dir $@)
	$(WINCC) $(WIN_CFLAGS) -c $< -o $@

$(BUILD_DIR)/winobj/%.o: %.cpp $(HDRS) $(GUI_HDRS)
	@mkdir -p $(dir $@)
	$(WINCXX) $(WIN_CXXF) -c $< -o $@

win64: $(WIN_C_OBJS) $(WIN_CXX_OBJS)
	$(WINCXX) -O3 $(WIN_C_OBJS) $(WIN_CXX_OBJS) -o $(BUILD_DIR)/em3d_studio.exe $(WIN_LIBS)
	@echo "[OK] Built $(BUILD_DIR)/em3d_studio.exe"

# ---- 原生 GUI (Linux / macOS, P8): 同一份 studio_app.cpp, 窗口与输入用 GLFW (Debian/Ubuntu: libglfw3-dev; macOS: brew install glfw) ----
GUI_BIN      := $(BUILD_DIR)/em3d_studio
GLFW_CFLAGS  ?= $(shell pkg-config --cflags glfw3 2>/dev/null)
GLFW_LIBS    ?= $(shell pkg-config --libs glfw3 2>/dev/null || echo -lglfw)
ifeq ($(UNAME_S),Darwin)
    GUI_SYS_LIBS := -framework OpenGL -framework Cocoa -framework IOKit
else
    GUI_SYS_LIBS := -ldl
endif
GUI_INC      := -Iinclude -Isrc/core -Isrc/gui_win32 -Ithird_party/imgui -Ithird_party/implot
GUI_CXXFLAGS := -O2 -std=c++17 $(GUI_INC) $(GLFW_CFLAGS) $(EXTRA_CFLAGS)
GUI_CFLAGS   := -O2 -std=c11 $(GUI_INC) $(EXTRA_CFLAGS)
GUI_IMGUI    := third_party/imgui/imgui.cpp third_party/imgui/imgui_draw.cpp third_party/imgui/imgui_tables.cpp \
                third_party/imgui/imgui_widgets.cpp third_party/imgui/imgui_impl_glfw.cpp third_party/imgui/imgui_impl_opengl3.cpp \
                third_party/implot/implot.cpp third_party/implot/implot_items.cpp
GUI_C_OBJS   := $(patsubst %.c,$(BUILD_DIR)/guiobj/%.o,$(GL_C_SRCS))
GUI_CXX_OBJS := $(patsubst %.cpp,$(BUILD_DIR)/guiobj/%.o,$(GUI_IMGUI) src/gui_win32/studio_app.cpp)
$(BUILD_DIR)/guiobj/%.o: %.c $(GUI_HDRS) src/gui_win32/gfx.h src/gui_win32/render.h src/gui_win32/glcore.h
	@mkdir -p $(dir $@)
	$(CC) $(GUI_CFLAGS) -c $< -o $@
$(BUILD_DIR)/guiobj/%.o: %.cpp $(HDRS) $(GUI_HDRS) src/gui_win32/gui_port.h src/gui_win32/main_glfw.inc
	@mkdir -p $(dir $@)
	$(CXX) $(GUI_CXXFLAGS) -c $< -o $@
$(GUI_BIN): $(GUI_C_OBJS) $(GUI_CXX_OBJS) $(CORE_LIB)
	$(CXX) $(GUI_C_OBJS) $(GUI_CXX_OBJS) $(CORE_LIB) -o $@ $(GLFW_LIBS) $(GUI_SYS_LIBS) $(LDFLAGS) $(EXTRA_LDFLAGS)
gui: $(GUI_BIN)
	@echo "[OK] Built $(GUI_BIN)"
# 无显示器环境 (CI) 用 Xvfb 启动 GUI 渲染 30 帧, 检查确实画出了界面
gui-smoke: $(GUI_BIN)
	sh tools/gui_smoke.sh $(GUI_BIN)
# 动画时间轴无头录制: PNG 张数 = 帧数, GUI 与 CLI 校验和一致, 有 ffmpeg 时合成 MP4 (P10)
anim-gui-check: $(GUI_BIN) $(CLI_BIN)
	sh tools/anim_gui_check.sh $(GUI_BIN) $(CLI_BIN) a03 $(BUILD_DIR)/anim_rec

# 安装包: Linux tar.gz + .deb / macOS tar.gz (含 GUI 时先 make gui); Windows zip 用 make package-win (先 make win64)
package: $(CLI_BIN) $(SHARED_LIB)
	sh tools/package.sh
package-win:
	sh tools/package.sh --windows
quickstart-test:
	sh tests/test_quickstart.sh

# ---- ASIC 参考设计线 (P9): RTL 与 bit-true 模型逐位比对 + 综合/时序 ----
# 依赖: iverilog, yosys, opensta(sta), python3 -m pip install cocotb
# rtl-rom: 从 em3d 导出的 ROM 向量重新生成 hw/rtl/*.svh (CI 用 git diff 检查同源)
rtl-rom: $(CLI_BIN)
	mkdir -p $(BUILD_DIR)/rtl/rom
	$(CLI_BIN) fx-vectors --dir $(BUILD_DIR)/rtl/rom --n 64 --out - > /dev/null
	python3 hw/gen_rom.py $(BUILD_DIR)/rtl/rom
	python3 hw/lib/gen_lib.py
rtl-sim: $(CLI_BIN)
	python3 hw/run_rtl.py --cli $(CLI_BIN) --out $(BUILD_DIR)/rtl
rtl-synth:
	python3 hw/synth.py --out $(BUILD_DIR)/rtl
rtl-anim: $(CLI_BIN)
	python3 hw/wave_anim.py --cli $(CLI_BIN) --out $(BUILD_DIR)/rtl
rtl: rtl-sim rtl-synth rtl-anim

# ---- Sanitizer 变体 (Linux / macOS, GCC 或 Clang) ----
# ThreadSanitizer: 发现数据竞争时测试进程以退出码 66 结束, make test 随之失败
tsan:
	$(MAKE) BUILD_DIR=build/tsan EXTRA_CFLAGS="-O1 -g -fsanitize=thread" EXTRA_LDFLAGS="-fsanitize=thread" test
# AddressSanitizer + UndefinedBehaviorSanitizer
asan:
	$(MAKE) BUILD_DIR=build/asan EXTRA_CFLAGS="-O1 -g -fno-omit-frame-pointer -fsanitize=address,undefined -fno-sanitize-recover=undefined" EXTRA_LDFLAGS="-fsanitize=address,undefined" test

# GPU compute shader 离线编译检查 (需要 glslangValidator, Debian/Ubuntu: glslang-tools)
glsl-check:
	python3 tools/extract_gpu_shader.py $(BUILD_DIR)/em3d_rt.comp
	glslangValidator -S comp $(BUILD_DIR)/em3d_rt.comp

clean:
	rm -rf $(BUILD_DIR)
