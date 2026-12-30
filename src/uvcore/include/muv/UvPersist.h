#pragma once

#include "muv/Mesh.h"
#include "muv/MultiMesh.h"
#include "muv/Seams.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace muv {

/// 可持久化到场景对象（如 3ds Max 节点用户属性 / 偏好文件）的 UV 辅助标记：
///  - seam：3D 顶点对（a<b），不随 UV 拓扑拆分失效，重新读回时按 3D 边查表；
///  - pinned：钉住的 UV 顶点索引（升序去重）。
struct PersistedUvMarkers {
    std::vector<std::pair<std::uint32_t, std::uint32_t>> seamEdges;
    std::vector<std::uint32_t> pinnedUvs;

    bool empty() const { return seamEdges.empty() && pinnedUvs.empty(); }
    bool operator==(const PersistedUvMarkers& other) const
    {
        return seamEdges == other.seamEdges && pinnedUvs == other.pinnedUvs;
    }
};

/// 编码为纯 ASCII 文本（便于写入 Max 用户属性）：`muvmark1|S<a-b,a-b,...>|P<u,u,...>`。
/// seam 对与 pinned 索引内部排序去重；空列表写成空段（`muvmark1|S|P`）。
std::string encodeUvMarkers(const PersistedUvMarkers& markers);

/// 解析编码串。空串视为“无标记”，返回 true 且 out 为空；格式非法 / 超上限返回 false（不修改 out）。
bool decodeUvMarkers(const std::string& text, PersistedUvMarkers& out);

/// 从当前网格 / seam / pinned 掩码收集标记（seam 映射为 3D 顶点对，排序去重）。
PersistedUvMarkers collectUvMarkers(const Mesh& mesh, const SeamSet& seams,
                                    const std::vector<std::uint8_t>* pinned = nullptr);

/// 把标记应用到给定网格的 seam / pinned：
///  - seams 未建或面数不匹配时先按当前网格重建并标记 UV 断裂；
///  - seam 顶点对通过 MeshTopology::findEdge 映射，几何已变找不到的忽略；
///  - pinned 索引超出 uvs 范围的忽略；pinned 非空时按 uvs.size() 重建掩码。
/// 返回实际生效的 seam 数 + 钉住数。
std::size_t applyUvMarkers(const Mesh& mesh, SeamSet& seams, const PersistedUvMarkers& markers,
                           std::vector<std::uint8_t>* pinned = nullptr);

/// 合并模式：从合并网格坐标系的标记中截取属于某分片的局部标记。
/// seam 顶点对两端均在 [vertexStart, vertexStart+vertexCount) 内才保留并减去 vertexStart；
/// pinned 索引在 [uvStart, uvStart+uvCount) 内才保留并减去 uvStart；越界 / 跨界项忽略。
PersistedUvMarkers sliceMarkersForPart(const PersistedUvMarkers& merged, const MeshPart& part);

/// 合并模式：把各分片局部标记按 parts 顺序换算回合并网格坐标系并合并（排序去重）。
/// partMarkers 与 parts 按下标对齐，多余的项忽略。
PersistedUvMarkers mergeMarkersFromParts(const std::vector<PersistedUvMarkers>& partMarkers,
                                         const std::vector<MeshPart>& parts);

} // namespace muv
