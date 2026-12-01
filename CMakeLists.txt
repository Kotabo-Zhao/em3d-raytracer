cmake_minimum_required(VERSION 3.16)
project(em3d_phy_lab C)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

add_library(em3d_core STATIC
    src/core/platform.c src/core/scene.c src/core/curved.c src/core/rt3.c
    src/core/channel.c src/core/models.c src/core/interf.c src/core/phy_legacy.c
    src/core/rawce.c src/core/ne_engine.c src/core/mimo_rx.c src/core/pdcch_rx.c
    src/core/nrldpc.c src/core/nr_phy.c
)
target_include_directories(em3d_core PUBLIC include PRIVATE src/core)
if(UNIX)
    target_link_libraries(em3d_core PUBLIC m pthread)
endif()

add_executable(em3d_cli src/cli/main.c)
target_link_libraries(em3d_cli PRIVATE em3d_core)

enable_testing()
foreach(t test_rt3_physics test_nr_3gpp test_nr_baseband test_nr_rx_algos)
    add_executable(${t} tests/${t}.c)
    target_link_libraries(${t} PRIVATE em3d_core)
    add_test(NAME ${t} COMMAND ${t})
endforeach()

add_executable(em3d_server src/server/em3d_server.c)
target_link_libraries(em3d_server PRIVATE em3d_core)
if(WIN32)
    target_link_libraries(em3d_server PRIVATE ws2_32)
endif()
