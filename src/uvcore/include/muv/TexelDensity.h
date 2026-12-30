#pragma once

#include "muv/Mesh.h"
#include "muv/Topology.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace muv {

/// 纹素密度统计：
/// density = sqrt(UV 面积 / 3D 表面积) * textureSize（即每 3D 单位对应的贴图像素数）。
struct TexelDensityStats {
    double uvArea = 0.0;
    double surfaceArea = 0.0;
    double density = 0.0;
    std::size_t faces = 0; ///< 参与统计的面数（面积有效的面）
    std::size_t islands = 0;
};

/// 单座 UV 孤岛的纹素密度。
struct IslandDensity {
    std::uint32_t island = kInvalidIndex;
    double uvArea = 0.0;
    double surfaceArea = 0.0;
    double density = 0.0;
    std::size_t faces = 0;
    Vec2 center{}; ///< 孤岛 UV 包围盒中心（缩放锚点）
};

/// 面 f 的 UV 面积与 3D 表面积（扇形三角化）。
double faceUvArea(const Mesh& mesh, std::uint32_t face);
double faceSurfaceArea(const Mesh& mesh, std::uint32_t face);

/// 统计给定面集合（空 = 全部面）的纹素密度（按面积加权，全局密度）。
TexelDensityStats measureTexelDensity(const Mesh& mesh,
                                      const std::vector<std::uint32_t>& faces,
                                      float textureSize = 1024.0f);

/// 逐 UV 孤岛统计密度：若 facesFilter 非空，只返回“包含至少一座选中面”的孤岛（整岛统计）。
/// 返回按孤岛编号升序排列。
std::vector<IslandDensity> islandTexelDensities(const Mesh& mesh,
                                                const UvTopology& topo,
                                                const std::vector<std::uint32_t>& facesFilter,
                                                float textureSize = 1024.0f);

/// 纹素密度统一缩放结果。
struct DensityScaleResult {
    bool ok = false;
    double targetDensity = 0.0;
    std::size_t scaledIslands = 0;
    std::size_t scaledUvs = 0;
    double minFactor = 1.0;
    double maxFactor = 1.0;
};

/// 吸取：把选中面（空 = 全部面）的密度作为目标值；无有效面积返回 0。
double sampleTexelDensity(const Mesh& mesh,
                          const std::vector<std::uint32_t>& faces,
                          float textureSize = 1024.0f);

/// 统一缩放：把包含选中面（空 = 全部孤岛）的每个 UV 孤岛绕其 UV 包围盒中心缩放，
/// 使各孤岛密度等于 targetDensity。只修改 UV 坐标（不改变 UV 索引 / 拓扑）。
DensityScaleResult uniformTexelDensity(Mesh& mesh,
                                       const UvTopology& topo,
                                       const std::vector<std::uint32_t>& facesFilter,
                                       double targetDensity,
                                       float textureSize = 1024.0f);

/// TD 偏差热力图数据（按 UV 顶点索引存储，可直接写入 GPU 顶点属性 aHeat.x）。
struct TexelDensityHeat {
    /// 每 UV 顶点：clamp(log2(所在孤岛密度 / 参考密度), -2, 2)；
    /// 0 = 达标（绿），负值 = 偏糊需放大（蓝），正值 = 偏密需缩小（红）。
    /// 与 DistortionField::areaHeat 同尺度，可直接复用蓝-绿-红热力着色器。
    std::vector<float> heat;
    /// 实际使用的参考密度（targetDensity <= 0 或非有限时回退为全局平均密度）。
    double referenceDensity = 0.0;
    /// 是否已回退到全局平均密度。
    bool usedGlobalAverage = false;
    /// 参与统计的孤岛组数（按共享 UV 顶点连通分量归并）。
    std::size_t islands = 0;
    /// 密度退化（3D 面积或 UV 面积为 0）的孤岛组数；其顶点热力恒为 0。
    std::size_t degenerateIslands = 0;

    bool empty() const { return heat.empty(); }
};

/// 按「共享 UV 顶点连通分量」逐孤岛计算纹素密度，并输出相对 targetDensity 的 log2 偏差热力。
/// - targetDensity <= 0 或非有限时回退为全局平均密度（usedGlobalAverage = true）。
/// - 退化孤岛（3D 或 UV 面积为 0）与无法得到有效参考密度时热力恒为 0，保证无 NaN / Inf。
/// - topo 未构建或与 mesh 不匹配时返回空结果。
TexelDensityHeat computeTexelDensityHeat(const Mesh& mesh,
                                         const UvTopology& topo,
                                         double targetDensity,
                                         float textureSize = 1024.0f);

} // namespace muv
