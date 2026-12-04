cmake_minimum_required(VERSION 3.16)
project(em3d_studio C CXX)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

file(GLOB CORE_SRCS "src/core/*.c")
add_library(em3d_core STATIC ${CORE_SRCS})

# 源码版本写进库 (em3d_git_hash), 结果文件元数据据此追溯 (配置时取值, 与 Makefile 口径一致)
find_package(Git QUIET)
set(EM3D_GIT_HASH "unknown")
if(GIT_FOUND)
    execute_process(COMMAND ${GIT_EXECUTABLE} describe --always --dirty --abbrev=12
                    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR} OUTPUT_VARIABLE EM3D_GIT_HASH
                    OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    if(NOT EM3D_GIT_HASH)
        set(EM3D_GIT_HASH "unknown")
    endif()
endif()
set_source_files_properties(src/core/platform.c PROPERTIES COMPILE_DEFINITIONS "EM3D_GIT_HASH=\"${EM3D_GIT_HASH}\"")
target_include_directories(em3d_core PUBLIC include src/core)
if(UNIX)
    target_link_libraries(em3d_core PUBLIC m pthread)
endif()

add_executable(em3d_cli src/cli/main.c)
target_link_libraries(em3d_cli PRIVATE em3d_core ${CMAKE_DL_LIBS})

# 固定种子基准 (见 bench/em3d_bench.c)
add_executable(em3d_bench bench/em3d_bench.c)
target_link_libraries(em3d_bench PRIVATE em3d_core)

# 单元测试 (ctest)。与 Makefile 的 `make test` 使用同一组 tests/test_*.c。
enable_testing()
file(GLOB EM3D_TEST_SRCS "tests/test_*.c")
foreach(src ${EM3D_TEST_SRCS})
    get_filename_component(tname ${src} NAME_WE)
    add_executable(${tname} ${src})
    target_link_libraries(${tname} PRIVATE em3d_core)
    if(tname STREQUAL "test_trace_off")
        # 与 Makefile 一致: 该测试必须在宏展开为空的编译单元里运行
        target_compile_definitions(${tname} PRIVATE EM3D_TRACE=0)
    endif()
    add_test(NAME ${tname} COMMAND ${tname})
endforeach()

if(WIN32)
    set(STUDIO_SRCS
        src/gui_win32/glcore.c src/gui_win32/gfx.c src/gui_win32/render.c
        src/gui_win32/studio_app.cpp
        third_party/imgui/imgui.cpp third_party/imgui/imgui_draw.cpp
        third_party/imgui/imgui_tables.cpp third_party/imgui/imgui_widgets.cpp
        third_party/imgui/imgui_impl_win32.cpp third_party/imgui/imgui_impl_opengl3.cpp
        third_party/implot/implot.cpp third_party/implot/implot_items.cpp
    )
    add_executable(em3d_studio WIN32 ${STUDIO_SRCS})
    target_compile_definitions(em3d_studio PRIVATE UNICODE _UNICODE)
    target_include_directories(em3d_studio PRIVATE src/gui_win32 third_party/imgui third_party/implot)
    target_link_libraries(em3d_studio PRIVATE em3d_core opengl32 gdi32 user32 comdlg32 dwmapi)
endif()
