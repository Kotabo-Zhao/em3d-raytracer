cmake_minimum_required(VERSION 3.22.1)
project(em3d_jni C)

set(EM3D_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../../..")

file(GLOB EM3D_CORE_SRCS "${EM3D_ROOT}/src/core/*.c")

add_library(em3d_jni SHARED
    em3d_jni.c
    ${EM3D_CORE_SRCS}
)

target_include_directories(em3d_jni PRIVATE
    "${EM3D_ROOT}/include"
    "${EM3D_ROOT}/src/core"
)

target_compile_options(em3d_jni PRIVATE -O3 -std=c11 -Wno-unused-parameter)
target_compile_definitions(em3d_jni PRIVATE EM3D_GIT_HASH="android")
target_link_libraries(em3d_jni m log dl)
