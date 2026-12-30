set(MUVD_THIRD_PARTY_DIR ${CMAKE_SOURCE_DIR}/third_party)

# xatlas（UV 孤岛自动打包）：只编译其单文件实现。
add_library(muv_xatlas STATIC
    ${MUVD_THIRD_PARTY_DIR}/xatlas/source/xatlas/xatlas.cpp
)
target_include_directories(muv_xatlas PUBLIC ${MUVD_THIRD_PARTY_DIR}/xatlas/source/xatlas)
set_target_properties(muv_xatlas PROPERTIES AUTOMOC OFF)
if(MSVC)
    target_compile_options(muv_xatlas PRIVATE /W0 /bigobj /wd4996)
endif()

add_library(uvcore STATIC
    src/Mesh.cpp
    src/MeshGuard.cpp
    src/MultiMesh.cpp
    src/ProceduralMesh.cpp
    src/DirtyFlags.cpp
    src/UvEdit.cpp
    src/RenderData.cpp
    src/Distortion.cpp
    src/Texture.cpp
    src/Topology.cpp
    src/Selection.cpp
    src/Picking.cpp
    src/SubObjectMap.cpp
    src/Overlay3D.cpp
    src/Seams.cpp
    src/UvOps.cpp
    src/TexelDensity.cpp
    src/Unwrap.cpp
    src/Packing.cpp
    src/UvTools.cpp
    src/SmartSeam.cpp
    src/UvPersist.cpp
    src/EdgeAlign.cpp
)

target_include_directories(uvcore PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
# libigl / Eigen 仅算法实现（Unwrap.cpp）内部使用，不暴露给上层模块。
target_include_directories(uvcore PRIVATE
    ${MUVD_THIRD_PARTY_DIR}/libigl/include
    ${MUVD_THIRD_PARTY_DIR}/eigen
)
target_link_libraries(uvcore PRIVATE muv_xatlas)
target_compile_features(uvcore PUBLIC cxx_std_17)
set_target_properties(uvcore PROPERTIES AUTOMOC OFF)

if(MSVC)
    target_compile_options(uvcore PRIVATE /W4 /bigobj)
    target_compile_definitions(uvcore PRIVATE _USE_MATH_DEFINES NOMINMAX)
endif()
