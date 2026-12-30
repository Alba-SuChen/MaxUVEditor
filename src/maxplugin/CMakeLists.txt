add_library(MaxUVDock MODULE
    src/MaxUVDockPlugin.cpp
    src/MaxUVDockWidget.cpp
    src/MaxUVDockWidget.h
    src/CheckerMaterial.cpp
    src/CheckerMaterial.h
    src/EditorActionCatalog.cpp
    src/EditorActionCatalog.h
    src/EditorActions.cpp
    src/EditorActions.h
    src/FocusTrace.cpp
    src/FocusTrace.h
    src/MeshBridge.cpp
    src/MeshBridge.h
    src/UvStateStore.cpp
    src/UvStateStore.h
    src/SceneSync.cpp
    src/SceneSync.h
    src/SubObjectBridge.cpp
    src/SubObjectBridge.h
    src/UVUndo.cpp
    src/UVUndo.h
    src/ViewportOverlay.cpp
    src/ViewportOverlay.h
    src/SeamSplineOverlay.cpp
    src/SeamSplineOverlay.h
)

# 3ds Max 插件是 .gup（Windows 下 MODULE 库生成 .dll，这里改后缀）
set_target_properties(MaxUVDock PROPERTIES
    PREFIX ""
    OUTPUT_NAME "MaxUVEditor"
    SUFFIX ".gup"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin/maxplugin"
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin/maxplugin"
    ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin/maxplugin"
)

set(MUVD_MAX_SDK_INCLUDE "${MUVD_MAX_SDK_DIR}/include")
set(MUVD_MAX_SDK_LIB "${MUVD_MAX_SDK_DIR}/lib/x64/Release")

target_include_directories(MaxUVDock PRIVATE
    "${MUVD_MAX_SDK_INCLUDE}"
    "${MUVD_MAX_SDK_INCLUDE}/Qt"
)

target_compile_definitions(MaxUVDock PRIVATE
    WIN32
    _WINDOWS
    _USRDLL
    UNICODE
    _UNICODE
    MAXSDK_AVAILABLE
    _ADESK_3DSMAX_WINDOWS_
    WINVER=0x0601
    _WIN32_WINNT=0x0601
    _WIN32_WINDOWS=0x0601
    _WIN32_IE=0x0800
    _CRT_SECURE_NO_DEPRECATE
    _CRT_NONSTDC_NO_DEPRECATE
    _CRT_SECURE_NO_WARNINGS
    _SCL_SECURE_NO_DEPRECATE
    _CRT_SECURE_CPP_OVERLOAD_STANDARD_NAMES=1
    _CRT_SECURE_CPP_OVERLOAD_SECURE_NAMES=1
    ISOLATION_AWARE_ENABLED=1
    QT_NO_UNICODE_LITERAL
    NOMINMAX
)

target_link_libraries(MaxUVDock PRIVATE
    muv_ui
    uvcore
    Qt5::Core
    Qt5::Gui
    Qt5::Widgets
    "${MUVD_MAX_SDK_LIB}/core.lib"
    "${MUVD_MAX_SDK_LIB}/Maxscrpt.lib"
    "${MUVD_MAX_SDK_LIB}/paramblk2.lib"
    "${MUVD_MAX_SDK_LIB}/gup.lib"
    "${MUVD_MAX_SDK_LIB}/maxutil.lib"
    "${MUVD_MAX_SDK_LIB}/menus.lib"
    "${MUVD_MAX_SDK_LIB}/MaxQtBridge.lib"
    "${MUVD_MAX_SDK_LIB}/mesh.lib"
    "${MUVD_MAX_SDK_LIB}/MNMath.lib"
    "${MUVD_MAX_SDK_LIB}/Poly.lib"
    "${MUVD_MAX_SDK_LIB}/geom.lib"
)

# 3ds Max SDK 2020 头文件按 VS2017 (v141) 编写，这里降低警告级别并关闭旧式头文件的噪声
if(MSVC)
    target_compile_options(MaxUVDock PRIVATE /W3 /wd4100 /wd4996 /wd4458 /wd4459 /wd4244 /wd4018 /wd4819 /wd4828 /bigobj)
    # 若 SDK 头文件在 C++17 下报错，可改成 CXX_STANDARD 14（uvcore/uvui 头文件已兼容 C++14）
endif()
