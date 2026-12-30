#pragma once

#include "muv/Mesh.h"
#include "muv/Topology.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace muv {

/// 自动打包参数（已存在 UV 孤岛 → 紧凑规整排布到 [0,1]²）。
struct PackOptions {
    std::uint32_t resolution = 2048; ///< 参考贴图分辨率（texel 参考尺度）
    std::uint32_t padding = 4;       ///< 孤岛间距（texel）；归一化后约 padding / resolution
    std::uint32_t margin = 2;        ///< 0–1 贴图四周边距（texel，默认 2）；归一化后约 margin / resolution，仅作用于 U=0/1、V=0/1 边界
    bool rotateCharts = true;        ///< 允许保向旋转 90° 排布（关闭时孤岛保持原朝向，仅平移 / 等比缩放）
    /// 打包前统一棋盘格：先把近似平面的孤岛按 3D 平面形状矫正（去除 Box 映射等造成的非均匀拉伸），
    /// 再按 3D 表面积统一各孤岛纹素密度（对应参考项目 layout_shells 的 preserve_3d_ratio）。
    /// 开启后每个孤岛在贴图上的棋盘格为同样大小的正方形；关闭则只重排、保留原始拉伸。
    bool preserve3DRatio = true;
    /// 规整成组排布（默认开启）：
    /// - true：按孤岛尺寸分组，同尺寸孤岛组成自适应长宽比的规则网格块（行列对齐、间距统一、可整组保向旋转 90°），
    ///         再经 Skyline + Guillotine WasteMap 二维紧凑装箱铺满近正方形区域（包围盒互不重叠）；
    /// - false：紧凑嵌填排布——单孤岛独立保向旋转 90° 装箱，并自动提取大凹壳 / 三角板 / 空心框的内部空闲矩形
    ///         将小孤岛无重叠嵌入空腔，追求更高贴图覆盖率。
    bool regularLayout = true;
};

/// 打包结果。
struct PackResult {
    bool ok = false;
    std::size_t charts = 0;        ///< 参与打包的有效 UV 连通分量数
    std::size_t atlases = 0;
    std::size_t triangles = 0;
    std::size_t movedUvs = 0;      ///< 坐标发生变化的 UV 顶点数
    float utilization = 0.0f;      ///< 0..1 贴图实测覆盖率（相对最终 [0,1]² 贴图，含 margin 边框与 padding 间距）
    float texelsPerUnit = 0.0f;
    std::uint32_t width = 0;
    std::uint32_t height = 0;
    std::string error;
};

/// 自动打包：按共享 UV 顶点划分刚体连通分量，保留孤岛形状与面绕向，
/// 按 padding（岛间距）/ margin（四周边距）/ 保向 90° 旋转步进排布并等比靠左下角紧贴边界归一化到 [0,1]²（只修改 UV 坐标，不改变 UV 索引与角引用）。
/// selectedFaces 非空时仅打包包含选中面的共享 UV 顶点连通分量，其余未选中分量的 UV 坐标保持完全不变。
PackResult packUvIslands(Mesh& mesh,
                         const UvTopology& topo,
                         const PackOptions& options = PackOptions{},
                         const std::vector<std::uint32_t>& selectedFaces = {});

} // namespace muv
