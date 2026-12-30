#pragma once

#include <algorithm>
#include <cstdint>
#include <vector>

namespace muvmax {

/// 交互期间收到 SceneSync 全量同步时的延迟决策。
enum class DeferredSyncAction {
    None,            ///< 无待处理同步
    Apply,           ///< 应用延迟的同步结果
    SkipStaleCommit, ///< 交互期间自身已提交同一对象的写回，延迟快照已过期，跳过
    SkipIdentical,   ///< 当前面板网格与延迟快照内容哈希一致，无需打断/重建
};

inline DeferredSyncAction decideDeferredSyncAction(
    bool hasPending,
    bool sameNode,
    bool committedDuringInteraction,
    bool hasCurrentMesh,
    std::uint64_t currentMeshHash,
    bool hasPendingMesh,
    std::uint64_t pendingMeshHash)
{
    if (!hasPending) {
        return DeferredSyncAction::None;
    }
    if (sameNode && committedDuringInteraction) {
        return DeferredSyncAction::SkipStaleCommit;
    }
    if (sameNode && hasCurrentMesh && hasPendingMesh && currentMeshHash == pendingMeshHash) {
        return DeferredSyncAction::SkipIdentical;
    }
    return DeferredSyncAction::Apply;
}

/// 锁定模型 UV（Lock UV）期间收到 SceneSync 同步事件时的状态机决策。
enum class LockSyncDecision {
    PassThrough,     ///< 未锁定：正常跟随 Max 当前选择同步
    IgnoreSelection, ///< 已锁定且 Max 选中为空或切换到其他对象：保留已锁定对象 UV 显示与编辑快照
    RefreshLocked,   ///< 已锁定且同步事件对应的仍是已锁定对象：允许刷新快照（如撤销/通道切换/几何更新）
    UnlockAndSync,   ///< 已锁定但目标节点已失效（删除/重置）：自动解除锁定并恢复跟随
};

/// 锁定模型 UV 状态机（纯数据，不依赖 3ds Max SDK，仅保存 AnimHandle，跨事件前由调用方判活）。
struct LockUvState {
    bool locked = false;
    bool merged = false;
    std::uint64_t primaryHandle = 0;
    std::vector<std::uint64_t> mergedHandles;

    bool hasTarget() const
    {
        return merged ? !mergedHandles.empty() : (primaryHandle != 0);
    }

    bool lockSingle(std::uint64_t nodeHandle)
    {
        if (nodeHandle == 0) {
            return false;
        }
        locked = true;
        merged = false;
        primaryHandle = nodeHandle;
        mergedHandles.clear();
        return true;
    }

    bool lockMerged(const std::vector<std::uint64_t>& handles)
    {
        std::vector<std::uint64_t> valid;
        valid.reserve(handles.size());
        for (const std::uint64_t h : handles) {
            if (h != 0) {
                valid.push_back(h);
            }
        }
        if (valid.empty()) {
            return false;
        }
        locked = true;
        merged = true;
        primaryHandle = valid.front();
        mergedHandles = std::move(valid);
        return true;
    }

    void unlock()
    {
        locked = false;
        merged = false;
        primaryHandle = 0;
        mergedHandles.clear();
    }

    bool matchesIncoming(bool incomingHasSelection,
                         bool incomingMerged,
                         std::uint64_t incomingHandle,
                         const std::vector<std::uint64_t>& incomingHandles) const
    {
        if (!incomingHasSelection || !hasTarget()) {
            return false;
        }
        if (merged != incomingMerged) {
            return false;
        }
        if (!merged) {
            return incomingHandle != 0 && incomingHandle == primaryHandle;
        }
        if (incomingHandles.size() != mergedHandles.size()) {
            return false;
        }
        std::vector<std::uint64_t> a = mergedHandles;
        std::vector<std::uint64_t> b = incomingHandles;
        std::sort(a.begin(), a.end());
        std::sort(b.begin(), b.end());
        return a == b;
    }

    LockSyncDecision decideSync(bool incomingHasSelection,
                                bool incomingMerged,
                                std::uint64_t incomingHandle,
                                const std::vector<std::uint64_t>& incomingHandles,
                                bool lockedAlive) const
    {
        if (!locked) {
            return LockSyncDecision::PassThrough;
        }
        if (!hasTarget() || !lockedAlive) {
            return LockSyncDecision::UnlockAndSync;
        }
        if (matchesIncoming(incomingHasSelection, incomingMerged, incomingHandle, incomingHandles)) {
            return LockSyncDecision::RefreshLocked;
        }
        return LockSyncDecision::IgnoreSelection;
    }
};

} // namespace muvmax
