#pragma once

// Phase 6 批次 31：多物体同时编辑的合并网格与分片拆分（纯数据 / 无 3ds Max SDK 依赖）。
//
// 思路：把多个选中对象各自的 muv::Mesh 按顺序拼接为一个合并工作网格（顶点 / UV / 角 / 面依次偏移，
// 对象之间不共享任何顶点、UV、边），面板 / 视口 / 工具箱沿用原有的单网格编辑与渲染路径；
// 写回时按分片范围把合并网格上的 UV 数组或拓扑编辑拆回每个对象各自的数据。

#include "muv/Mesh.h"
#include "muv/UvEdit.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace muv {

/// 合并网格中一个对象分片的范围（下标均为合并网格内索引）。
/// nodeKey 由调用方填充（Max 侧为节点动画句柄），核心层不解释。
struct MeshPart {
    std::uint64_t nodeKey = 0;
    std::uint32_t faceStart = 0;
    std::uint32_t faceCount = 0;
    std::uint32_t cornerStart = 0;
    std::uint32_t cornerCount = 0;
    std::uint32_t uvStart = 0;
    std::uint32_t uvCount = 0;
    std::uint32_t vertexStart = 0;
    std::uint32_t vertexCount = 0;
};

/// 多个对象的合并网格与分片表（parts 与输入顺序一一对应）。
struct MergedMesh {
    Mesh mesh;
    std::vector<MeshPart> parts;

    bool empty() const { return parts.empty(); }
};

/// 把多个独立网格按顺序拼接为合并网格；对象之间不共享顶点 / UV / 边。
/// 空指针按空分片处理（保持 parts 与输入一一对应）；越界索引改写为 kInvalidIndex，
/// 角区间损坏的面改成 cornerCount = 0，不抛异常。
/// 返回值：至少拼入一个带面的网格时为 true。
bool mergeMeshes(const std::vector<const Mesh*>& meshes, MergedMesh& out);

/// 按分片切出每个对象的 UV 数组切片（坐标编辑回写用）。
/// 要求 parts 的 uv 区间从 0 起连续覆盖 uvsTotal，且 uvs.size() == uvsTotal。
bool splitUvSlices(const std::vector<MeshPart>& parts, std::size_t uvTotal, const std::vector<Vec2>& uvs,
                   std::vector<std::vector<Vec2>>& out, std::string* error = nullptr);

/// 单个对象的 UV 拓扑编辑（UV 顶点与角索引均为该对象局部编号）。
struct PartTopologyEdit {
    UvState before;
    UvState after;
    /// UDIM 复制拆片时：该对象新增面（按追加顺序）在该对象局部坐标系下的源面索引；其余编辑为空。
    std::vector<std::uint32_t> appendedFaceSources;
};

/// 把合并网格上的 UvTopologyEdit 按分片拆成每对象局部编辑：
/// 扫描分片角区间引用到的 UV 索引，按首次引用顺序压缩映射（未被该对象引用的 UV 丢弃）。
/// - out.size() == parts.size()，空分片对应空编辑；
/// - edit.before / edit.after 的 cornerUvs 长度必须等于 cornerTotal；
/// - 角引用的 UV 索引越界视为结构错误，返回 false 并填 error。
bool splitTopologyEdit(const std::vector<MeshPart>& parts, std::size_t cornerTotal, const UvTopologyEdit& edit,
                       std::vector<PartTopologyEdit>& out, std::string* error = nullptr);

/// 把合并网格上的“新增面拓扑编辑”（UDIM 复制）拆为每对象局部编辑：
/// - 合并编辑 after 的角列表 = 各对象原角（parts 区间）+ 追加面角（按 appendedFaceSources 顺序追加在末尾）；
/// - 按追加面源面所属分片归类，局部源面索引 = 源面全局索引 - part.faceStart；
/// - 各对象 after.cornerUvs 长度 = part.cornerCount + 本对象追加面角数之和，after.uvs 为该对象局部 UV；
///   before 只含原角（与 splitTopologyEdit 规则一致）；无新增面的对象 appendedFaceSources 为空。
/// - appendedFaceSources 为空、源面越界 / 不属于任何分片、角数量失配时返回 false 并填 error。
bool splitFaceCopyEdit(const std::vector<MeshPart>& parts, const Mesh& mergedBase, const UvTopologyEdit& edit,
                       std::vector<PartTopologyEdit>& out, std::string* error = nullptr);

/// 合并结果一致性检查（测试 / 诊断用）：分片连续覆盖、面角区间合法、角只引用本分片内的顶点与 UV。
struct MergeCheck {
    bool ok = false;
    std::string error;
};
MergeCheck checkMergedMesh(const MergedMesh& merged);

} // namespace muv
