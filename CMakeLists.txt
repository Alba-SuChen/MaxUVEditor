cmake_minimum_required(VERSION 3.16)
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/VERSION" MUV_VERSION_RAW)
string(STRIP "${MUV_VERSION_RAW}" MUV_VERSION_RAW)
if(NOT MUV_VERSION_RAW MATCHES "^[0-9]+\\.[0-9]+\\.[0-9]+$")
    set(MUV_VERSION_RAW "0.2.1")
endif()
project(MaxUVEditor VERSION ${MUV_VERSION_RAW} LANGUAGES CXX)
add_compile_definitions(MUV_APP_VERSION="v${MUV_VERSION_RAW}")

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_AUTOMOC ON)
if(NOT CMAKE_RUNTIME_OUTPUT_DIRECTORY)
    set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
endif()

option(MUVD_BUILD_VIEWER "Build the standalone Qt/OpenGL viewer (acceptance host outside 3ds Max)" ON)
option(MUVD_BUILD_TESTS  "Build unit tests" ON)

set(MUVD_QT_DIR "" CACHE PATH "Qt5 prefix for the standalone viewer/tests, e.g. C:/Qt/Qt5.11.2/5.11.2/msvc2017_64")
set(MUVD_MAX_SDK_DIR "" CACHE PATH "3ds Max SDK root (contains include/, lib/). Leave empty to skip the .gup target.")
set(MUVD_OUTPUT_DIR_NAME "MaxUVEditorPlugins" CACHE STRING "Reserved: sub-folder name used when deploying user plugins")

# 源码内的中文字面量依赖 UTF-8 源码集 + UTF-8 执行字符集。
# 注意：v141 工具集下 /utf-8 与显式 charset 选项二选一，这里统一用显式形式（实测 /utf-8 未生效）。
if(MSVC)
    add_compile_options(/source-charset:utf-8 /execution-charset:utf-8 /wd4819)
endif()

# ---------------------------------------------------------------------------
# 核心层：纯 C++，不依赖 Qt / 3ds Max SDK
# ---------------------------------------------------------------------------
add_subdirectory(src/uvcore)

# ---------------------------------------------------------------------------
# 独立预览宿主：Qt5 + OpenGL 3.3 Core（本机验收用）
# ---------------------------------------------------------------------------
if(MUVD_BUILD_VIEWER)
    if(MUVD_QT_DIR)
        list(PREPEND CMAKE_PREFIX_PATH "${MUVD_QT_DIR}")
        set(Qt5_DIR "${MUVD_QT_DIR}/lib/cmake/Qt5")
    endif()
    find_package(Qt5 REQUIRED COMPONENTS Core Gui Widgets Concurrent)
    add_subdirectory(src/uvui)
    add_subdirectory(src/viewer)
endif()

if(MUVD_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# ---------------------------------------------------------------------------
# 3ds Max 插件（.gup）：仅在提供 MUVD_MAX_SDK_DIR 时参与构建
# ---------------------------------------------------------------------------
if(MUVD_MAX_SDK_DIR)
    if(NOT TARGET muv_ui)
        message(FATAL_ERROR "MUVD_MAX_SDK_DIR requires MUVD_BUILD_VIEWER=ON so that the shared Qt UI target (muv_ui) is available. "
                            "Configure the build with MUVD_QT_DIR pointing to the Qt shipped with the targeted 3ds Max version.")
    endif()
    add_subdirectory(src/maxplugin)
else()
    message(STATUS "MaxUVEditor: MUVD_MAX_SDK_DIR is empty -> skipping the 3ds Max .gup target (standalone viewer only).")
endif()
