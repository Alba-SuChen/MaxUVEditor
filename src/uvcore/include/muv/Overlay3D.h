// 3D 视口覆盖层数据：把 UV 选区与 UV 切线转换为 3ds Max 视口可绘制的线段 / 标记。
// 纯数据层（不依赖 Max SDK），供插件侧 ViewportOverlay 在 RedrawViewsCallback 中绘制，
// 也便于单元测试。坐标为物体空间（Mesh::positions），绘制时由插件套用节点变换矩阵。
#pragma once

#include "muv/Mesh.h"
#include "muv/Selection.h"
#include "muv/Topology.h"

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace muv {

/// 覆盖层选项（对齐参考实现的「3D面亮」「3D切线」两个开关）。
struct Overlay3DOptions {
    bool showSelection = true; ///< 是否绘制 UV 选区高亮（点 / 边 / 面 / 壳）
    bool faceFill = true;      ///< 3D面亮：选中面是否绘制剖面线填充（关闭则仅线框）
    /// 3D面亮强度（0..1）：0 关闭填充；越低剖面线越稀疏（视觉上更淡）。
    float faceFillStrength = 1.0f;
    bool showSeams = true;     ///< 3D切线：是否绘制 UV 切线（接缝 + 开放边界）
    std::size_t maxMarkers = 600;       ///< 选中顶点标记上限
    std::size_t maxSegments = 800;      ///< 选中边 / 选中面边界线段上限
    std::size_t maxFillSegments = 360;  ///< 选中面填充线段上限
    std::size_t maxSeamSegments = 8000; ///< UV 切线线段上限
};

/// 覆盖层几何数据（物体空间）。
struct Overlay3DData {
    std::vector<Vec3> markers;                       ///< 选中 3D 顶点（点模式）
    std::vector<std::pair<Vec3, Vec3>> segments;     ///< 选中边 / 选中面边界
    std::vector<std::pair<Vec3, Vec3>> fillSegments; ///< 选中面剖面线填充
    std::vector<std::pair<Vec3, Vec3>> seamSegments; ///< UV 切线（接缝 / 开放边界）

    void clear();
    bool empty() const;
};

/// 由 UV 选区构建 3D 覆盖层数据。
/// - Vertex：所选 UV 顶点对应的 3D 顶点标记（接缝处多份 UV 只画一个 3D 点）；
/// - Edge  ：所选 UV 边对应的 3D 线段（跨接缝的同一条 3D 边去重）；
/// - Face / Island：所选面的边界线段 + 剖面线填充（faceFill=false 时不生成填充）；
/// - showSeams=true 时额外生成全部 UV 切线（UV 空间只被一个面使用的边）。
/// 超出各上限后提前截断，保证高模下绘制开销可控。
///
/// 批次 32：[faceBegin, faceEnd) 限定只输出该面区间的数据（供多物体合并网格按对象分片生成
/// 各自的覆盖层；mesh / topo / selection 的下标仍为合并网格的全局下标，坐标保持各对象物体空间）。
/// 默认覆盖全部面。
Overlay3DData buildOverlay3D(const Mesh& mesh, const UvTopology& topo, SelMode mode,
                             const Selection& selection,
                             const Overlay3DOptions& options = Overlay3DOptions(),
                             std::size_t faceBegin = 0,
                             std::size_t faceEnd = static_cast<std::size_t>(-1));

/// 把零散线段按共享端点链接成连续折线（用于冻结 SplineShape 切线覆盖层，减少对象/样条数量）。
/// 坐标按 1e-4 量化匹配；优先从端点 / 分叉点（度 != 2）出发追踪最长折线，再追踪闭合环。
/// 重复线段自动去重，输出受 maxChains / maxKnots 双重上限约束。
std::vector<std::vector<Vec3>> chainOverlaySegments(
    const std::vector<std::pair<Vec3, Vec3>>& segments,
    std::size_t maxChains = 6000, std::size_t maxKnots = 24000);

} // namespace muv
