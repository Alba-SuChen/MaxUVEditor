#pragma once

#include "muv/Mesh.h"
#include "muv/Types.h"

#include <cstddef>
#include <cstdint>
#include <vector>

namespace muv {

/// 单个 UV 映射通道（如 Map Channel 1）的原子编辑记录：保存编辑前后的完整 UV 顶点数组。
/// - Max 侧作为撤销栈 RestoreObj 的负载（Restore 写 before，Redo 写 after）；
/// - 也用于离线构造 / 模拟编辑，便于脱离 Max 做单元测试。
struct UvChannelEdit {
    std::uint32_t channel = 1; ///< 映射通道号（1 = 默认 UVW 通道）
    std::vector<Vec2> before;
    std::vector<Vec2> after;

    /// 前后数组长度一致（可安全应用）时为 true。
    bool consistent() const { return before.size() == after.size(); }

    /// 实际发生变化的 UV 顶点数量（逐项比较，长度不一致时返回 0）。
    std::size_t changedCount() const;

    /// 没有可应用的变更（结构不一致或前后完全相同时）为 true。
    bool empty() const;

    /// 以 source 为基准生成整体偏移（U/V 平移）的编辑记录。
    static UvChannelEdit offset(const std::vector<Vec2>& source, Vec2 delta, std::uint32_t channel = 1);

    /// 以 source 为基准生成绕 pivot 等比缩放的编辑记录。
    static UvChannelEdit scale(const std::vector<Vec2>& source, Vec2 pivot, float factor, std::uint32_t channel = 1);

    /// 把 before / after 覆盖到 target（长度必须与记录一致），返回是否写入。
    bool applyBefore(std::vector<Vec2>& target) const;
    bool applyAfter(std::vector<Vec2>& target) const;
};

/// UV 拓扑快照：完整 UV 坐标数组 + 每角 UV 索引。
/// 用于会改变 UV 顶点数或角→UV 引用的操作（Split / Weld / Move&Stitch / Unwrap / Pack）的撤销负载；
/// 仅坐标变化的操作（拖拽移动、纹素缩放等）继续使用轻量的 UvChannelEdit。
struct UvState {
    std::vector<Vec2> uvs;
    std::vector<std::uint32_t> cornerUvs; ///< 与 Mesh::corners 等长

    bool empty() const { return uvs.empty() && cornerUvs.empty(); }
    std::size_t uvCount() const { return uvs.size(); }

    static UvState capture(const Mesh& mesh);
    /// 把快照写回网格：cornerUvs 必须与 mesh.corners 等长，否则返回 false 且不修改。
    bool applyTo(Mesh& mesh) const;
    /// cornerUvs 尺寸与网格兼容（可应用）为 true。
    bool matches(const Mesh& mesh) const { return cornerUvs.size() == mesh.corners.size(); }

    bool operator==(const UvState& other) const;
    bool operator!=(const UvState& other) const { return !(*this == other); }
};

/// UV 拓扑编辑记录：编辑前后的完整 UV 快照（含 UV 顶点与角引用）。
/// Max 侧作为 RestoreObj 的负载（Restore → before，Redo → after），写回时同时重建 map verts 与 map faces。
struct UvTopologyEdit {
    std::uint32_t channel = 1;
    UvState before;
    UvState after;
    /// after 状态相对 before **新增的面**（按追加顺序）各自对应的源面索引；为空表示没有新增面。
    /// 3ds Max 侧据此克隆几何面（UDIM 复制），撤销时再删除这些克隆面。
    std::vector<std::uint32_t> appendedFaceSources;

    /// UV 顶点数变化量（after.uvs.size() - before.uvs.size()）。
    long long uvDelta() const;
    /// 角 UV 引用发生变化的角数（长度失配时按失配计 1）。
    std::size_t changedCorners() const;
    /// UV 坐标真的发生变化的顶点数（按同索引比较，超出公共长度的顶点不计入坐标变化）。
    std::size_t changedCoords() const;
    /// 前后状态完全相同时为空（无实际改动）。
    bool empty() const;

    /// 以 before 快照 + 编辑后的网格构造记录。
    static UvTopologyEdit capture(const UvState& beforeState, const Mesh& afterMesh, std::uint32_t channel = 1);
    static UvTopologyEdit capture(const Mesh& beforeMesh, const Mesh& afterMesh, std::uint32_t channel = 1);
    /// 应用到工作网格（撤销写 before / 重做写 after）。
    bool applyBefore(Mesh& mesh) const;
    bool applyAfter(Mesh& mesh) const;
};

} // namespace muv
