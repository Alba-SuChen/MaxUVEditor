#pragma once

#include "muv/Mesh.h"
#include "muv/Selection.h"
#include "muv/Topology.h"

#include <cstdint>
#include <utility>
#include <vector>

namespace muv {

/// 3D 侧子对象选择（与 3ds Max 场景语义一致，不依赖 Max SDK）：
/// - level：0 对象 / 1 顶点 / 2 边 / 3 面（多边形 / 三角形）；
/// - verts：每 3D 顶点（Mesh::positions 顺序）；
/// - faces：每面（Mesh::faces 顺序）；
/// - edgePairs：所选 3D 边的无序端点对（a < b，升序去重）。3D 边跨越 UV 接缝时对应
///   多条 UV 边，因此用顶点对而非 UV 边索引表达。
struct SubObjectSelection {
    int level = 0;
    std::vector<std::uint8_t> verts;
    std::vector<std::uint8_t> faces;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> edgePairs;
};

/// UV 选区 → 3D 子对象选择（按同类型分量映射；Island 以面映射）。
/// - Vertex：所选 UV 顶点所在面角对应的 3D 顶点；
/// - Edge  ：所选 UV 边所在面角的两个 3D 顶点组成端点对（跨接缝的同一条 3D 边去重）；
/// - Face / Island：所选面索引直接对应 3D 面。
SubObjectSelection uvSelectionToSubObject(const Mesh& mesh, const UvTopology& topo,
                                          SelMode mode, const Selection& uvSel);

/// 3D 子对象选择 → UV 选区（输出 mode 与选区，三套掩码同步）。
/// - level 0（对象层级）返回 valid=false，调用方保持 UV 选区不变；
/// - 3D 顶点：所选 3D 顶点关联的全部面角 UV（接缝处多份 UV 一并选中）；
/// - 3D 边：端点对匹配的全部 UV 边（接缝处重复边一并选中）；
/// - 3D 面：同索引 UV 面。
SubSelection subObjectToUvSelection(const Mesh& mesh, const UvTopology& topo,
                                    const SubObjectSelection& sub);

/// 从 3D 子对象选择（仅边级别 level=2 或面级别 level=3）提取可用于切缝切开的内部 UV 拓扑边。
/// - level == 2（3D 边）：匹配 3D 顶点对的全部内部 UV 边（>=2 面共享，升序去重）；
/// - level == 3（3D 面）：选中面集与未选中面之间的内部 UV 外边界边（升序去重）；
/// - 其他层级（0 对象 / 1 顶点）或无选中分量：返回空数组。
/// - matchedAny（可选）：当 3D 选择存在有效边/面分量（即使对应 UV 边均已为边界）时置 true。
std::vector<std::uint32_t> collectSubObjectCutUvEdges(const Mesh& mesh,
                                                      const UvTopology& topo,
                                                      const SubObjectSelection& sub,
                                                      bool* matchedAny = nullptr);

} // namespace muv
