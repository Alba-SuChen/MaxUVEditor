#pragma once

#include "muv/Mesh.h"
#include "muv/Packing.h"
#include "muv/Seams.h"
#include "muv/Topology.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace muv {

/// 展平 / 松弛算法。
enum class UnwrapMethod : std::uint8_t {
    LSCM = 0, ///< Least Squares Conformal Maps（保角初始参数化）
    ARAP = 1, ///< As-Rigid-As-Possible（局部-全局迭代，低拉伸）
    SLIM = 2  ///< Scalable Locally Injective Maps（对称 Dirichlet，低畸变且防翻面）
};

/// RizomUV 风格边约束方向。
enum class EdgeConstraintAxis : std::uint8_t {
    None = 0,
    Horizontal = 1, ///< 水平约束（H）：两端点 V 坐标对齐
    Vertical = 2,   ///< 垂直约束（V）：两端点 U 坐标对齐
};

/// 边约束项：unwrapUv 中 a/b 为 3D 顶点索引；optimizeRelaxUv 中 a/b 为 UV 顶点索引。
struct EdgeConstraint {
    std::uint32_t a = 0;
    std::uint32_t b = 0;
    EdgeConstraintAxis axis = EdgeConstraintAxis::Horizontal;
};

/// 展平选项。
struct UnwrapOptions {
    UnwrapMethod method = UnwrapMethod::LSCM;
    int iterations = 30;          ///< ARAP / SLIM 迭代次数（LSCM 忽略）
    bool normalizeDensity = true; ///< 各 chart 统一 UV/3D 面积比（=1 单位面积比）
    bool packCharts = true;       ///< 展平后自动打包到 [0,1]²（重排全部孤岛）
    bool preservePlacement = false;   ///< packCharts=false 时：按现有纹素密度等比缩放并保持各 chart 原中心位置
    bool autoOrientCharts = false;    ///< 展平后自动将各 chart 的主边界方向摆正到水平/垂直
    bool autoCutClosedShells = false; ///< 遇到未打切缝的闭合壳时自动补切缝再展平
    PackOptions pack;             ///< 打包参数（默认 2048 分辨率 / 4 texel 边距 / 允许旋转）
    std::vector<EdgeConstraint> edgeConstraints; ///< 3D 顶点对边约束（H/V），展平求解时保持方向对齐
};

/// 展平 / 松弛结果。
struct UnwrapResult {
    bool ok = false;
    std::size_t charts = 0;           ///< 成功处理的 chart 数
    std::size_t skippedCharts = 0;    ///< 跳过（闭合 / 退化）的 chart 数
    std::size_t processedFaces = 0;   ///< 重写 UV 的面数
    std::size_t flippedTriangles = 0; ///< 展平后 UV 定向与 3D 相反的三角形数（已做整体镜像校正）
    double meanStretch = 0.0;         ///< 全局面积密度 = UV 总面积 / 3D 总面积（按 normalizeDensity 为 1）
    double maxStretch = 0.0;          ///< 单三角形最大相对面积拉伸（相对全局密度；1 = 无拉伸）
    std::string error;                ///< 失败说明（如存在闭合 chart）
};

/// 一键展平：
///  - chart 划分：若提供了已建好且含 seam 的 SeamSet，则按 3D 边连通（seam 边断开）划分 chart；
///    否则（无 seam）按现有 UV 孤岛划分（等价于沿已有接缝重新展开）。
///  - 每个 chart：扇形三角化 3D 表面 → libigl LSCM（两端点 pin 在边界上）求初始参数化；
///    ARAP / SLIM 以 LSCM 为初始迭代优化；结果做整体镜像校正与统一密度缩放；
///  - selectedFaces 非空时只处理“包含选中面”的 chart（整 chart 展平），其余面保持原 UV；
///  - 写回后压缩 UV 表并重建 topo；packCharts=true 时最后调用 packUvIslands 重排全部孤岛到 [0,1]²。
UnwrapResult unwrapUv(Mesh& mesh,
                      UvTopology& topo,
                      const SeamSet* seams,
                      const std::vector<std::uint32_t>& selectedFaces,
                      const UnwrapOptions& options = UnwrapOptions{});

/// 松弛（Relax）：以现有 UV 为初始，固定每个 UV 孤岛的边界顶点，用 ARAP / SLIM 迭代优化内部顶点。
/// 仅 method=ARAP 或 SLIM 有效（LSCM 返回 error）。selectedFaces 非空时只处理包含选中面的孤岛（空 = 全部）。
/// 不改变 UV 索引与角引用（坐标级修改），返回值 metrics 针对处理的孤岛。
UnwrapResult relaxUv(Mesh& mesh,
                     UvTopology& topo,
                     const std::vector<std::uint32_t>& selectedFaces,
                     UnwrapMethod method = UnwrapMethod::ARAP,
                     int iterations = 20);

/// 优化松弛强度档位（轻 / 中 / 强）。
enum class RelaxStrength : std::uint8_t {
    Light = 0,  ///< 轻：少量柔和迭代，保留更多手调形状
    Medium = 1, ///< 中：适中迭代与阻尼，平衡保形与平滑
    Strong = 2  ///< 强：高上限 + 自适应早停一次到位（默认）
};

struct RelaxStrengthParams {
    int iterations = 150;
    float strength = 0.85f;
};

inline RelaxStrength relaxStrengthFromInt(int level)
{
    if (level <= 0) {
        return RelaxStrength::Light;
    }
    if (level == 1) {
        return RelaxStrength::Medium;
    }
    return RelaxStrength::Strong;
}

inline RelaxStrengthParams relaxParamsForStrength(RelaxStrength level)
{
    switch (level) {
        case RelaxStrength::Light:
            return {8, 0.45f};
        case RelaxStrength::Medium:
            return {35, 0.70f};
        case RelaxStrength::Strong:
        default:
            return {150, 0.85f};
    }
}

/// 优化松弛（Maya Optimize / 3ds Max Relax，加速 Local-Global ARAP）：
///  - 以 3D 三角形等距模板在当前 UV 面积尺度上做局部-全局迭代（默认上限 150 次、强度 0.85，
///    内置 Nesterov 动量加速、防翻转回退与基于位移/能量变化率的自适应早停，单次调用即可接近收敛）；
///  - selectedFaces 非空时只处理选中面涉及的孤岛，且仅选中面的 UV 顶点可动（同岛其余顶点作为固定锚点）；
///    空 = 全部孤岛、全部顶点可动（含边界，与 relaxUv 只松弛内部顶点不同）；
///  - 整岛全选且岛内无钉住顶点时，结束后守恒该岛原始 UV 面积与包围盒中心，避免缩水 / 漂移；
///  - pinned 非空时钉住顶点保持不动；单面 / 无内部顶点的壳同样可以优化。
UnwrapResult optimizeRelaxUv(Mesh& mesh,
                             const UvTopology& topo,
                             const std::vector<std::uint32_t>& selectedFaces,
                             int iterations = 150,
                             float strength = 0.85f,
                             const std::vector<std::uint8_t>* pinned = nullptr,
                             const std::vector<std::uint32_t>* targetUvs = nullptr,
                             const std::vector<EdgeConstraint>* edgeConstraints = nullptr);

} // namespace muv
