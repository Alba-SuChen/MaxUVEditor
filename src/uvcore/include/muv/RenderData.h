#pragma once

#include "muv/Mesh.h"
#include "muv/Selection.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace muv {

/// 渲染缓冲区的纯 CPU 布局（与 OpenGL 解耦，便于单元测试）：
///  - vertexPositions: 所有 UV 顶点的 (u,v) 交错数组，与 uvs 索引一一对应，由位置 VBO 持有；
///  - fillIndices: 扇形三角化索引，引用 UV 顶点（面填充 EBO）；
///  - edgeIndices: 普通边索引对（GL_LINES EBO）；
///  - seamIndices: 接缝边索引对（GL_LINES EBO）。
/// 面填充与线框共享同一位置 VBO；接缝判定按“同一 3D 位置边对应多个不同 UV 端点对”进行。
struct RenderBuffers {
    std::vector<float> vertexPositions;
    std::vector<std::uint32_t> fillIndices;
    std::vector<std::uint32_t> fillTriangleFaces; ///< 与 fillIndices/3 平行：每个三角形所属的 Mesh::faces 索引
    std::vector<std::uint32_t> edgeIndices;
    std::vector<std::uint32_t> seamIndices;

    std::size_t uvVertexCount() const { return vertexPositions.size() / 2; }
    std::size_t fillTriangleCount() const { return fillIndices.size() / 3; }
    std::size_t edgeCount() const { return edgeIndices.size() / 2; }
    std::size_t seamCount() const { return seamIndices.size() / 2; }
    std::size_t totalEdgeCount() const { return edgeCount() + seamCount(); }
};

/// 从 CPU 网格全量构建渲染索引与顶点坐标（对应首次载入 / 换模型时的 glBufferData 路径）。
RenderBuffers buildRenderBuffers(const Mesh& mesh);

/// 单顶点坐标写入（仅更新 CPU 镜像）。
bool updateVertexPosition(RenderBuffers& out, std::uint32_t uvIndex, const Vec2& uv);

/// 局部同步结果：first..last 为连续脏区间（含端点），可直接喂给 glBufferSubData。
struct VertexUpdate {
    bool changed = false;
    std::uint32_t first = 0;
    std::uint32_t last = 0;
    std::size_t count = 0; ///< 实际发生变化的顶点数

    std::size_t rangeCount() const { return changed ? static_cast<std::size_t>(last - first + 1) : 0; }
};

/// 把 uvs 的当前坐标同步进缓冲区镜像，只改 uvIndices 中实际变化的顶点（越界索引忽略）。
VertexUpdate syncVertexPositions(RenderBuffers& out,
                                 const std::vector<Vec2>& uvs,
                                 const std::vector<std::uint32_t>& uvIndices);

/// 同上，但刷新 [first, last] 连续区间（用于范围刷新）。
VertexUpdate syncVertexPositionsRange(RenderBuffers& out,
                                      const std::vector<Vec2>& uvs,
                                      std::uint32_t first,
                                      std::uint32_t last);

/// 按选区状态拆分后的索引批次（供面填充 / 线框 EBO 分批绘制，避免共享 UV 顶点插值串色）。
/// 每组索引均按 [未选中 | 选中] 连续排列，便于直接上传到单个 EBO 并按 offset + count 分两批绘制。
struct SelectionRenderBatches {
    std::vector<std::uint32_t> fillIndices;
    std::size_t fillUnselectedCount = 0; ///< fillIndices 前段未选中索引数（3 的倍数）
    std::size_t fillSelectedCount = 0;   ///< fillIndices 后段选中索引数（3 的倍数）

    std::vector<std::uint32_t> edgeIndices;
    std::size_t edgeUnselectedCount = 0; ///< edgeIndices 前段未选中索引数（2 的倍数）
    std::size_t edgeSelectedCount = 0;   ///< edgeIndices 后段选中索引数（2 的倍数）

    std::vector<std::uint32_t> seamIndices;
    std::size_t seamUnselectedCount = 0; ///< seamIndices 前段未选中索引数（2 的倍数）
    std::size_t seamSelectedCount = 0;   ///< seamIndices 后段选中索引数（2 的倍数）
};

/// 按当前选区将 RenderBuffers 的面填充 / 普通边 / 接缝边拆分为未选中与选中两段：
/// - Face / Island 模式：面按自身是否选中拆分；边按是否属于至少一个选中面拆分；
/// - Edge 模式：所有面归入未选中段；边按自身是否选中拆分；
/// - Vertex 模式：所有面与边均归入未选中段（顶点模式沿用既有 overlay / stateVbo 路径）。
SelectionRenderBatches partitionRenderBuffersBySelection(const RenderBuffers& buffers,
                                                         const UvTopology& topology,
                                                         const Selection& selection);

} // namespace muv
