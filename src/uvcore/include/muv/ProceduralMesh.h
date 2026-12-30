#pragma once

#include "muv/Mesh.h"

namespace muv {
namespace procedural {

/// 规则平面网格：cellsU × cellsV 个四边形，UV 铺满 [0,1]²。
Mesh makeGrid(int cellsU, int cellsV);

/// 立方体：6 个四边形，UV 按 4×3 十字展开布局放在 [0,1]² 内。
Mesh makeCube();

/// 共享 3D 顶点的立方体（8 顶点 / 6 四边形，UV 仍按 4×3 十字独立展开）：
/// 同一 3D 边由两个面共享，适合验证接缝（seam）/ 展平 / 打包。
Mesh makeWeldedCube();

/// 拉伸盒（模拟 3ds Max Box 映射）：单位立方体、6 个独立面孤岛，
/// 各面 UV 等面积但长宽比各异（0.34 ~ 1.46，正方体 3D 面全为正方形）。
/// 用于验收打包的“平面孤岛矫正 + 统一纹素密度”：打包后 6 岛应为等大正方形。
Mesh makeStretchedBox();

/// 闭合立方体：共享 8 个 3D 顶点且 UV 连续（每 3D 顶点一份 UV），无边界；
/// 适合演示“标锐边 seam → 展平”，未标 seam 时展平应报闭合 chart 错误。
Mesh makeClosedCube();

/// 经纬球：segments 段 × rings 圈四边形（极点处退化为三角形），UV 铺满 [0,1]²，含一条接缝。
Mesh makeUVSphere(int segments, int rings);

/// 共享 UV 的平滑封闭球（每个 3D 顶点一份 UV、无 UV 边界环，相邻面折角 < 45°）：
/// 用于验收“一键智能切缝”阶段 2 的封闭壳极点隐蔽缝。
Mesh makeSmartClosedSphere(int segments = 16, int rings = 8);

/// 共享 UV 的开口圆管侧面（顶 / 底两圈 UV 边界环、无纵向接缝，相邻面折角 < 45°）：
/// 用于验收“一键智能切缝”阶段 2 的筒状壳最短纵向缝。
Mesh makeSmartOpenTube(int segments = 16, float height = 2.0f);

} // namespace procedural
} // namespace muv
