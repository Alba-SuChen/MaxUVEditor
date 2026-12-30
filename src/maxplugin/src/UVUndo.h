#pragma once

#include <max.h>
#include <hold.h>

#include <functional>
#include <string>
#include <vector>

#include "muv/Selection.h"
#include "muv/UvEdit.h"

namespace muvmax {

/// 撤销 / 重做写回对象后触发的刷新回调（让 UV 面板重新读取场景状态）。
using RefreshCallback = void (*)();

/// 自定义 UV 撤销对象：保存一个映射通道编辑前后的完整 UV 数组。
/// Restore() 写回编辑前数据，Redo() 写回编辑后数据，并同步通知 3D 视口。
class UVRestoreObj : public RestoreObj {
public:
    UVRestoreObj(AnimHandle nodeHandle, int mapChannel, std::vector<muv::Vec2> before,
                 std::vector<muv::Vec2> after, RefreshCallback onApplied = nullptr);

    void Restore(int isUndo) override;
    void Redo() override;
    int Size() override;

private:
    void apply(const std::vector<muv::Vec2>& uvs);

    AnimHandle nodeHandle_ = 0;
    int mapChannel_ = 1;
    std::vector<muv::Vec2> before_;
    std::vector<muv::Vec2> after_;
    RefreshCallback onApplied_ = nullptr;
};

/// 将 after 写入节点并接入 3ds Max 原生撤销栈（theHold.Begin / Put / Accept）。
/// 仅支持无修改器的 Editable Poly / Editable Mesh；失败时返回 false 并给出原因。
/// 若 explicitBefore 非空（例如拖拽期间已实时写回预览），则以 *explicitBefore 作为撤销前的真实基线。
bool commitUvEdit(INode* node, int mapChannel, const std::vector<muv::Vec2>& after,
                  const MCHAR* undoTitle, RefreshCallback onApplied,
                  std::wstring* reason = nullptr,
                  const std::vector<muv::Vec2>* explicitBefore = nullptr);

/// Phase 5：UV 拓扑级撤销对象：恢复完整 UvState（UV 顶点数组 + 每角索引），
/// 用于 Split / Weld / Stitch / Flatten 等 UV 顶点数可在撤销重做间变化的操作。
class UVTopologyRestoreObj : public RestoreObj {
public:
    UVTopologyRestoreObj(AnimHandle nodeHandle, int mapChannel, muv::UvTopologyEdit edit,
                         RefreshCallback onApplied = nullptr);

    void Restore(int isUndo) override;
    void Redo() override;
    int Size() override;

private:
    void apply(const muv::UvState& state);

    AnimHandle nodeHandle_ = 0;
    int mapChannel_ = 1;
    muv::UvTopologyEdit edit_;
    RefreshCallback onApplied_ = nullptr;
};

/// Phase 5：写入 UV 拓扑级编辑并接入原生撤销栈（恢复时先还原 UV 顶点数再写角索引）。
/// 仅支持无修改器的 Editable Poly / Editable Mesh。
bool commitUvTopologyEdit(INode* node, int mapChannel, const muv::UvTopologyEdit& edit,
                          const MCHAR* undoTitle, RefreshCallback onApplied,
                          std::wstring* reason = nullptr);

/// UV 通道级撤销对象：保存某映射通道编辑前后的存在性与完整 UV 状态。
/// Undo：通道原本不存在 → 移除通道支持；原本存在 → 恢复旧状态。
/// Redo：重新创建（如需）并写入编辑后状态。
class UVChannelRestoreObj : public RestoreObj {
public:
    UVChannelRestoreObj(AnimHandle nodeHandle, int mapChannel, bool beforeExists, muv::UvState before,
                        bool afterExists, muv::UvState after, RefreshCallback onApplied = nullptr);

    void Restore(int isUndo) override;
    void Redo() override;
    int Size() override;

private:
    void apply(bool exists, const muv::UvState& state);

    AnimHandle nodeHandle_ = 0;
    int mapChannel_ = 1;
    bool beforeExists_ = false;
    bool afterExists_ = false;
    muv::UvState before_;
    muv::UvState after_;
    RefreshCallback onApplied_ = nullptr;
};

/// 写入一个 UV 映射通道的完整状态（可新建通道或覆盖已有通道）并接入原生撤销栈。
/// 仅支持无修改器的 Editable Poly / Editable Mesh。
bool commitUvChannelState(INode* node, int mapChannel, const muv::UvState& after, bool afterExists,
                          const MCHAR* undoTitle, RefreshCallback onApplied, std::wstring* reason = nullptr);

/// UDIM 复制撤销对象：Redo 重新克隆几何面并写入 after UV 状态；
/// Restore 删除克隆面（面索引 >= baseFaceCount）并还原 before UV 状态。
class UVFaceCopyRestoreObj : public RestoreObj {
public:
    UVFaceCopyRestoreObj(AnimHandle nodeHandle, int mapChannel, muv::UvTopologyEdit edit, int baseFaceCount,
                         RefreshCallback onApplied = nullptr);

    void Restore(int isUndo) override;
    void Redo() override;
    int Size() override;

private:
    AnimHandle nodeHandle_ = 0;
    int mapChannel_ = 1;
    muv::UvTopologyEdit edit_;
    int baseFaceCount_ = 0; ///< 复制前对象的几何面数
    RefreshCallback onApplied_ = nullptr;
};

/// 写入“UDIM 复制”（克隆几何面 + 完整 UV 状态）并接入原生撤销栈。
/// 仅支持无修改器的 Editable Poly；edit.appendedFaceSources 必须非空。
bool commitUvFaceCopy(INode* node, int mapChannel, const muv::UvTopologyEdit& edit,
                      const MCHAR* undoTitle, RefreshCallback onApplied, std::wstring* reason = nullptr);

// ---------------------------------------------------------------------------
// Phase 6 批次 31：多物体同时编辑（多节点合并为单条原生撤销记录）
// ---------------------------------------------------------------------------

/// 多物体坐标级 UV 写回：afters 与 nodes 一一对应（每项长度必须等于该节点当前通道 UV 数）。
/// 预先校验全部节点（可写 / 可读 / 长度一致 / 句柄有效），其中至少一个节点的 UV 有变化。
/// 写回时先把所有节点写入后统一通知；任一节点失败会回滚已写节点并取消本次 hold。
/// 成功后所有节点共用一条撤销记录（Restore 恢复各自 before，Redo 恢复各自 after）。
bool commitMultiUvEdits(const std::vector<INode*>& nodes, int mapChannel,
                        const std::vector<std::vector<muv::Vec2>>& afters,
                        const MCHAR* undoTitle, RefreshCallback onApplied, std::wstring* reason = nullptr,
                        const std::vector<std::vector<muv::Vec2>>* explicitBefores = nullptr);

/// 多物体 UV 拓扑级写回：edits 与 nodes 一一对应（空编辑跳过，至少一个非空）。
/// 写入各节点完整 UvState（UV 顶点数可变化）并共用一条原生撤销记录；
/// 任一节点失败会回滚已写节点并取消本次 hold。
bool commitMultiUvTopologyEdits(const std::vector<INode*>& nodes, int mapChannel,
                                const std::vector<muv::UvTopologyEdit>& edits,
                                const MCHAR* undoTitle, RefreshCallback onApplied, std::wstring* reason = nullptr);

/// 多物体 UDIM 复制（克隆几何面 + UV 状态）：edits 与 nodes 一一对应，每个非空编辑必须带 appendedFaceSources。
/// 逐节点复用单对象克隆面 + 完整 UV 写回，并在同一条原生撤销记录中为每个节点放置 UVFaceCopyRestoreObj；
/// 任一节点失败会回滚已克隆面与 UV 并取消 hold。空编辑对象跳过（不影响其余对象）。
bool commitMultiUvFaceCopy(const std::vector<INode*>& nodes, int mapChannel,
                           const std::vector<muv::UvTopologyEdit>& edits,
                           const MCHAR* undoTitle, RefreshCallback onApplied, std::wstring* reason = nullptr);

/// 批次 46：多物体 UV 通道级写回（新建 / 复制 / 覆盖）：afters 与 nodes 一一对应，afterExists 通常为 true。
/// 逐节点校验可直接编辑、目标通道号合法、after 完整；与当前通道内容一致的对象跳过，至少一个需变更。
/// 共用一条原生撤销记录（每节点 UVChannelRestoreObj）；任一节点失败回滚已写节点并取消本次 hold。
/// changedCount（可选）返回实际写入的对象数。
bool commitMultiUvChannelStates(const std::vector<INode*>& nodes, int mapChannel,
                                const std::vector<muv::UvState>& afters, bool afterExists,
                                const MCHAR* undoTitle, RefreshCallback onApplied,
                                std::wstring* reason = nullptr, int* changedCount = nullptr);

/// 批次 91：UV 选区撤销对象（点 / 边 / 面 / 孤岛选区变更纳入 3ds Max 原生撤销栈）。
/// Restore() 恢复变更前选区，Redo() 恢复变更后选区，与 UV 变换撤销互不冲突。
using SelectionApplyCallback = std::function<void(const muv::Selection&)>;

class UVSelectionRestoreObj : public RestoreObj {
public:
    UVSelectionRestoreObj(muv::Selection before, muv::Selection after, SelectionApplyCallback onApply);

    void Restore(int isUndo) override;
    void Redo() override;
    int Size() override;

private:
    muv::Selection before_;
    muv::Selection after_;
    SelectionApplyCallback onApply_;
};

/// 将一次完整 UV 选区变更压入 3ds Max 原生撤销栈（仅当 before != after 且当前无外层 hold 事务时生效）。
bool commitUvSelectionChange(const muv::Selection& before, const muv::Selection& after,
                             SelectionApplyCallback onApply, const MCHAR* undoTitle = nullptr);

} // namespace muvmax
