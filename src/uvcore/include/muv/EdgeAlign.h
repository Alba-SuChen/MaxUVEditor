#pragma once

// UV 边线对齐与松弛（对齐参考项目 max_maya_uv/core/uv_ops_edge_align.py）：
//  1. 按边界外法线把任意 UV 壳（Shell / 孤岛）的边界边分为上 / 下 / 左 / 右四组；
//  2. 从参考目标（当前模型的全部壳或选中壳）提取上 / 下 / 左 / 右折线轮廓（含 3D 点对）；
//  3. 把源壳的上 / 下（或左 / 右 / 四边）边线对齐到目标轮廓：
//     - Bounds    ：按目标包围盒范围缩放 / 平移 + 是否把对齐边线严格拉平；
//     - CurveMatch：逐点贴合目标曲线边线（按 U/V 归一化比例、绝对坐标或 3D 最近点匹配）；
//     支持 11 种模式：上下全对齐 / 四边全对齐 / 顶对顶 / 底对底 / 上下首尾衔接 ×2 /
//     左右全对齐 / 左对左 / 右对右 / 左右首尾衔接 ×2；
//  4. 对齐后锁定被对齐边线，按对齐方向上的 3D 真实比例做阻尼 ARAP 松弛（只动 UV 坐标）。

#include "muv/Mesh.h"
#include "muv/Selection.h"
#include "muv/Topology.h"
#include "muv/Types.h"
#include "muv/UvTools.h"

#include <cstdint>
#include <vector>

namespace muv {

enum class EdgeAlignMethod {
    Bounds = 0,     ///< 边界范围对齐（目标包围盒 V/U 范围）
    CurveMatch = 1  ///< 逐点匹配目标曲线边线
};

enum class EdgeAlignMode {
    TopAndBottom = 0,  ///< 上下全对齐（上对上 + 下对下）
    AllFour = 1,       ///< 上下左右四边全对齐（铺满目标四边）
    TopToTop = 2,      ///< 顶对顶
    BottomToBottom = 3,///< 底对底
    TopToBottom = 4,   ///< 源顶接目标底（首尾衔接）
    BottomToTop = 5,   ///< 源底接目标顶（首尾衔接）
    LeftAndRight = 6,  ///< 左右全对齐
    LeftToLeft = 7,    ///< 左对左
    RightToRight = 8,  ///< 右对右
    LeftToRight = 9,   ///< 源左接目标右（首尾衔接）
    RightToLeft = 10   ///< 源右接目标左（首尾衔接）
};

enum class CurveMatchBy {
    Normalized = 0, ///< 按源壳对齐前的 U/V 归一化比例映射到目标折线范围
    Absolute = 1,   ///< 按绝对 U / V 坐标在目标折线上采样
    Nearest3D = 2   ///< 按 3D 空间最近的目标边界点取 UV
};

enum class RelaxAxis {
    UOnly = 0, ///< 仅左右 (U) 松弛：锁定全部顶点的 V，只沿 U 舒展（消除横向拉伸）
    UV = 1     ///< 全向松弛：仅锁定上下边线的 V，其余顶点 U/V 均可动
};

/// 边线对齐选项（默认值与参考实现一致）。
struct EdgeAlignOptions {
    EdgeAlignMethod method = EdgeAlignMethod::Bounds;
    EdgeAlignMode mode = EdgeAlignMode::TopAndBottom;
    CurveMatchBy curveMatchBy = CurveMatchBy::Normalized;
    bool flattenAlignedEdges = true; ///< Bounds 模式下把对齐边线严格拉平到目标 V / U
    bool relaxSides = true;          ///< 对齐后锁定边线做 3D 比例松弛
    RelaxAxis relaxAxis = RelaxAxis::UOnly;
    int relaxIterations = 25;
    float relaxStrength = 0.65f;
    bool lockUvBothAxes = false;     ///< 松弛时同时锁死对齐边线的 U（默认允许沿线滑动）
    bool keepPins = false;           ///< 完成后把对齐边线顶点加入钉住列表
};

/// 折线段（水平边 a.u <= b.u；竖直边 a.v <= b.v）。
struct AlignSegment {
    Vec2 a;
    Vec2 b;
};

/// 目标边界点的 3D 位置与 UV 对（3D 最近点匹配用）。
struct UvPoint3D {
    Vec3 pos;
    Vec2 uv;
};

/// 单个 UV 壳的四向边界分类结果。
struct ShellBoundaryInfo {
    std::vector<AlignSegment> topEdges;    ///< 上边界边（a.u <= b.u）
    std::vector<AlignSegment> bottomEdges; ///< 下边界边（a.u <= b.u）
    std::vector<AlignSegment> leftEdges;   ///< 左边界边（a.v <= b.v）
    std::vector<AlignSegment> rightEdges;  ///< 右边界边（a.v <= b.v）
    std::vector<std::uint32_t> topVerts;    ///< 上边界 UV 顶点（升序去重）
    std::vector<std::uint32_t> bottomVerts;
    std::vector<std::uint32_t> leftVerts;
    std::vector<std::uint32_t> rightVerts;
    std::vector<std::uint32_t> borderVerts; ///< 外轮廓边界 UV 顶点（升序去重；内孔边界不计入）
    std::vector<std::uint32_t> holeVerts;   ///< 内孔边界 UV 顶点（升序去重；不参与四向分类 / 拉平 / 钉住，
                                            ///< 四边锁定松弛时视作边界固定不动）
    Rect2 bbox;                             ///< 壳 UV 包围盒

    bool empty() const { return bbox.empty() || borderVerts.empty(); }
};

/// 对齐参考轮廓（从目标模型的全部或指定壳提取的快照）。
struct TargetUvProfile {
    Rect2 bbox; ///< 目标整体 UV 包围盒
    std::vector<AlignSegment> topSegments;    ///< 按 U 升序
    std::vector<AlignSegment> bottomSegments; ///< 按 U 升序
    std::vector<AlignSegment> leftSegments;   ///< 按 V 升序
    std::vector<AlignSegment> rightSegments;  ///< 按 V 升序
    /// 折线坐标范围：u = 最小值，v = 最大值。
    Vec2 topURange{};
    Vec2 bottomURange{};
    Vec2 leftVRange{};
    Vec2 rightVRange{};
    std::vector<UvPoint3D> topPoints3d;
    std::vector<UvPoint3D> bottomPoints3d;
    std::vector<UvPoint3D> leftPoints3d;
    std::vector<UvPoint3D> rightPoints3d;

    bool empty() const
    {
        return bbox.empty()
               || (topSegments.empty() && bottomSegments.empty() && leftSegments.empty()
                   && rightSegments.empty());
    }
};

/// 分析指定 UV 壳（孤岛）的外轮廓边界：按边界外法线主导方向分为上 / 下 / 左 / 右四组。
/// 含内孔的壳只取面积最大的外轮廓环参与分类，孔边界顶点视为内部顶点（不拉平 / 不钉住）。
/// 闭合壳无边界边时退化为按包围盒极值点识别。
ShellBoundaryInfo classifyShellBoundaries(const Mesh& mesh, const UvTopology& topo, std::uint32_t shellId);

/// 从目标模型提取参考轮廓；shellIds 为空时使用全部壳。
/// 失败（无拓扑 / 无有效壳）时返回 empty() 为 true 的轮廓。
TargetUvProfile extractTargetUvProfile(const Mesh& mesh, const UvTopology& topo,
                                       const std::vector<std::uint32_t>& shellIds = {});

/// 在折线集合中按横坐标 u 采样 V（preferMax=true 取最大 V：上边界；false 取最小 V：下边界）。
/// u 不在任何线段范围内时钳位到水平距离最近端点的 V。
float sampleCurveVAtU(const std::vector<AlignSegment>& segments, float u, bool preferMax = true);

/// 在折线集合中按纵坐标 v 采样 U（preferMin=true 取最小 U：左边界；false 取最大 U：右边界）。
/// v 不在任何线段范围内时钳位到竖直距离最近端点的 U。
float sampleCurveUAtV(const std::vector<AlignSegment>& segments, float v, bool preferMin = true);

/// 执行边线对齐 + 松弛（只修改 mesh.uvs 坐标，不改变拓扑 / UV 顶点数）。
/// - 作用范围：选区涉及的 UV 壳（选区为空时作用于全部壳）；
/// - pinned：可选的钉住掩码（非 0 的 UV 顶点保持不变，不参与对齐与松弛）；
/// - newlyPinned：keepPins=true 时输出本次应对齐边线钉住的 UV 顶点（升序去重）。
/// 返回 ToolResult：changed = 被改动的 UV 顶点数，islands = 处理的壳数。
ToolResult alignUvEdgesToTarget(Mesh& mesh, const UvTopology& topo, const TargetUvProfile& target,
                                const Selection& sel, const EdgeAlignOptions& options = EdgeAlignOptions(),
                                const std::vector<std::uint8_t>* pinned = nullptr,
                                std::vector<std::uint32_t>* newlyPinned = nullptr);

} // namespace muv
