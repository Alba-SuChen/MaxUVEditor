#pragma once

#include "muv/Mesh.h"
#include "muv/Topology.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace muv {

/// UV 选区：三套分量掩码（0/1），随模式切换保持同步。
/// - 活动模式对应的掩码是“选中集”的唯一来源，其余掩码由 syncSelectionMasks 派生；
/// - Island 模式以面掩码为活动掩码（一个孤岛 = 一组连通面）。
struct Selection {
    SelMode mode = SelMode::Vertex;
    std::vector<std::uint8_t> verts; ///< 每 UV 顶点
    std::vector<std::uint8_t> edges; ///< 每拓扑边（UvTopology 顺序）
    std::vector<std::uint8_t> faces; ///< 每面（Mesh::faces 顺序）

    bool empty() const;
    /// 活动模式下的选中分量数（顶点 / 边 / 面）。
    std::size_t count() const;

    bool operator==(const Selection& o) const
    {
        return mode == o.mode && verts == o.verts && edges == o.edges && faces == o.faces;
    }
    bool operator!=(const Selection& o) const { return !(*this == o); }
};

/// 3D 子对象选择 ↔ UV 选区同步载荷（Max 桥接层填充，SceneSync 推送给面板）。
struct SubSelection {
    bool valid = false;         ///< 成功读取到 3D 子对象状态（对象层级时为空选区）
    SelMode mode = SelMode::Vertex;
    Selection selection;
};

/// 按当前网格 / 拓扑尺寸重置并清零选区（不改变 mode）。
void resetSelection(const Mesh& mesh, const UvTopology& topo, Selection& sel);
void clearSelection(Selection& sel);

/// 由活动掩码重算另外两套掩码。
///   Vertex → 边(两端都选) / 面(全部顶点选中)
///   Edge   → 顶点(所选边端点) / 面(全部边选中)
///   Face/Island → 顶点 / 边(所选面的全部角与边)
void syncSelectionMasks(const Mesh& mesh, const UvTopology& topo, Selection& sel);

/// 把当前选区按 old 活动掩码转换到 newMode（标准“全选 / 全含”语义）并同步其余掩码。
void convertSelection(const Mesh& mesh, const UvTopology& topo, Selection& sel, SelMode newMode);

void selectAll(const Mesh& mesh, const UvTopology& topo, Selection& sel);
void invertSelection(const Mesh& mesh, const UvTopology& topo, Selection& sel);

/// 活动模式下涉及的 UV 顶点索引（升序、去重；任何模式下都等价于 verts 掩码为 1 的索引）。
std::vector<std::uint32_t> selectedUvVertices(const Mesh& mesh, const UvTopology& topo, const Selection& sel);

/// 一颗网格步长吸附值：round(v / step) * step（step <= 0 时原样返回）。
float snapScalar(float value, float step);

/// 把“枢轴位置 + 原始位移”的结果对齐到 step 网格后返回对齐后的位移（两轴分别吸附）。
Vec2 snappedDelta(const Vec2& pivot, const Vec2& rawDelta, float step);

/// 拖拽 / 变换吸附目标位掩码（可独立勾选组合，避免与拖拽目标本身自吸附）。
enum SnapTarget : std::uint32_t {
    SnapNone   = 0,
    SnapGrid   = 1u << 0, ///< 吸附到背景网格 / 自定义 UV 步长
    SnapPixel  = 1u << 1, ///< 吸附到贴图像素边界（1 / 贴图分辨率）
    SnapVertex = 1u << 2, ///< 吸附到非拖拽目标的最近 UV 顶点
    SnapEdge   = 1u << 3, ///< 吸附到非拖拽目标的最近 UV 边线段
    SnapFace   = 1u << 4, ///< 吸附到非拖拽目标的最近 UV 面中心
};

/// 拖拽吸附参数。
struct SnapOptions {
    std::uint32_t targets = SnapGrid;
    float gridStep = 1.0f / 64.0f;              ///< 网格间距（UV 单位）
    float pixelStep = 1.0f / 2048.0f;           ///< 像素间距（1 / 贴图分辨率）
    float maxDistance = 0.05f;                  ///< 点 / 边 / 面捕捉半径（UV 世界单位）
    bool lockU = false;                         ///< 仅沿 U 轴移动
    bool lockV = false;                         ///< 仅沿 V 轴移动
    SelMode selMode = SelMode::Vertex;          ///< 当前选择层级（面模式下启用点/边就近比较）
    bool rigidShellSnap = false;                ///< 整壳刚体吸附：按壳内候选点求单一平移增量
    const std::vector<Vec2>* baseUvs = nullptr; ///< 拖拽起始基准 UV（非空时用基准坐标计算 probe）
    bool hasReferencePoint = false;             ///< 是否提供光标/参考点基准位置
    Vec2 referencePoint{};                      ///< 光标/参考点基准位置
};

/// 判断 movingUvs 是否完整覆盖至少一个 UV 孤岛（且所有移动点均属于被完整选中的孤岛）。
bool isWholeShellSelection(const Mesh& mesh,
                           const UvTopology& topo,
                           const std::vector<std::uint32_t>& movingUvs);

/// 拖拽吸附计算结果。
struct SnapResult {
    Vec2 delta{};
    Vec2 snappedPoint{};
    std::uint32_t hitTarget = SnapNone;
    bool snapped = false;
};

/// 计算综合吸附位移：
/// - 优先在 maxDistance 半径内匹配非拖拽目标的 Vertex / Edge / Face（排除 movingUvs 防止自吸附）；
/// - 未命中几何目标时，依次按 SnapPixel / SnapGrid 回退到离散步长吸附；
/// - 严格遵守 lockU / lockV 单轴锁定约束。
SnapResult computeSnapDelta(const Mesh& mesh,
                            const UvTopology& topo,
                            const std::vector<std::uint32_t>& movingUvs,
                            const Vec2& pivot,
                            const Vec2& rawDelta,
                            const SnapOptions& options);

} // namespace muv
