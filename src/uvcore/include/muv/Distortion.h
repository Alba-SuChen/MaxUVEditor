#pragma once

#include "muv/Mesh.h"

#include <cstddef>
#include <vector>

namespace muv {

/// 拉伸热力图数据（按 UV 顶点索引存储，对应 GPU 顶点属性 aHeat）。
struct DistortionField {
    /// 每 UV 顶点：log2(该面 UV/3D 面积比 ÷ 全局面积比)，钳制到 [-2, 2]；0 = 无拉伸。
    std::vector<float> areaHeat;
    /// 每 UV 顶点：角变形 [0, 1]（0 = 保角，1 = 严重变形）。
    std::vector<float> angleHeat;
    /// 全局面积比 = UV 总面积 / 3D 总面积（用于消除整体缩放的影响）。
    float globalScale = 1.0f;
    /// 参与统计的有效三角形数。
    std::size_t triangles = 0;
    /// 3D 面积退化为 0 的三角形数（若其 UV 仍有面积，热力按无穷拉伸计入顶点）。
    std::size_t degenerateTriangles = 0;

    bool empty() const { return areaHeat.empty() && angleHeat.empty(); }
};

/// 逐面扇形三角化统计面积 / 角度变形，并按 UV 顶点取平均。
DistortionField computeDistortion(const Mesh& mesh);

struct Rgb {
    float r = 0.0f;
    float g = 0.0f;
    float b = 0.0f;
};

/// 蓝(-1，压缩) → 绿(0，正常) → 红(+1，拉伸) 的热力色带（与着色器 heatRamp 对应）。
Rgb distortionRamp(float t);

} // namespace muv
