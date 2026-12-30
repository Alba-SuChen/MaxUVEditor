#include "UVUndo.h"

#include "MeshBridge.h"

namespace muvmax {

namespace {

void setReason(std::wstring* reason, const wchar_t* text)
{
    if (reason) {
        *reason = text;
    }
}

INode* nodeFromHandle(AnimHandle handle)
{
    if (handle == 0 || handle == Animatable::kInvalidAnimHandle) {
        return nullptr;
    }
    Animatable* anim = Animatable::GetAnimByHandle(handle);
    if (!anim || anim->SuperClassID() != BASENODE_CLASS_ID) {
        return nullptr;
    }
    INode* node = static_cast<INode*>(anim);
    if (node->TestAFlag(A_IS_DELETED) || (!node->IsRootNode() && node->GetParentNode() == nullptr)) {
        return nullptr;
    }
    return node;
}

} // namespace

UVRestoreObj::UVRestoreObj(AnimHandle nodeHandle, int mapChannel, std::vector<muv::Vec2> before,
                           std::vector<muv::Vec2> after, RefreshCallback onApplied)
    : nodeHandle_(nodeHandle)
    , mapChannel_(mapChannel)
    , before_(std::move(before))
    , after_(std::move(after))
    , onApplied_(onApplied)
{
}

void UVRestoreObj::Restore(int isUndo)
{
    (void)isUndo;
    apply(before_);
}

void UVRestoreObj::Redo()
{
    apply(after_);
}

int UVRestoreObj::Size()
{
    const std::size_t bytes = sizeof(*this) + (before_.size() + after_.size()) * sizeof(muv::Vec2);
    return bytes > 0x7fffffffu ? 0x7fffffff : static_cast<int>(bytes);
}

void UVRestoreObj::apply(const std::vector<muv::Vec2>& uvs)
{
    INode* node = nodeFromHandle(nodeHandle_);
    if (!node) {
        return; // 节点已被删除，撤销对象自然失效
    }
    std::wstring reason;
    if (!writeNodeUvArray(node, mapChannel_, uvs, &reason)) {
        return;
    }
    notifyUvChanged(node);
    if (onApplied_) {
        onApplied_();
    }
}

bool commitUvEdit(INode* node, int mapChannel, const std::vector<muv::Vec2>& after,
                  const MCHAR* undoTitle, RefreshCallback onApplied, std::wstring* reason,
                  const std::vector<muv::Vec2>* explicitBefore)
{
    if (!node) {
        setReason(reason, L"未选择对象");
        return false;
    }

    std::vector<muv::Vec2> current;
    std::wstring readReason;
    if (!readNodeUvArray(node, mapChannel, current, &readReason)) {
        if (reason) {
            *reason = readReason;
        }
        return false;
    }
    if (current.size() != after.size()) {
        setReason(reason, L"UV 顶点数量不一致，无法写回");
        return false;
    }
    std::vector<muv::Vec2> before;
    if (explicitBefore && explicitBefore->size() == after.size()) {
        before = *explicitBefore;
    } else {
        before = std::move(current);
    }

    muv::UvChannelEdit edit;
    edit.channel = static_cast<std::uint32_t>(mapChannel);
    edit.before = before;
    edit.after = after;
    if (edit.empty()) {
        setReason(reason, L"UV 没有发生变化");
        return false;
    }

    const AnimHandle handle = Animatable::GetHandleByAnim(node);
    if (handle == Animatable::kInvalidAnimHandle) {
        setReason(reason, L"无法获取对象句柄");
        return false;
    }

    theHold.Begin();
    std::wstring writeReason;
    if (!writeNodeUvArray(node, mapChannel, after, &writeReason)) {
        theHold.Cancel();
        if (reason) {
            *reason = writeReason;
        }
        return false;
    }
    theHold.Put(new UVRestoreObj(handle, mapChannel, before, after, onApplied));
    notifyUvChanged(node);
    theHold.Accept((undoTitle && undoTitle[0]) ? undoTitle : _T("MaxUVEditor UV 编辑"));
    return true;
}

UVTopologyRestoreObj::UVTopologyRestoreObj(AnimHandle nodeHandle, int mapChannel, muv::UvTopologyEdit edit,
                                           RefreshCallback onApplied)
    : nodeHandle_(nodeHandle)
    , mapChannel_(mapChannel)
    , edit_(std::move(edit))
    , onApplied_(onApplied)
{
}

void UVTopologyRestoreObj::Restore(int isUndo)
{
    (void)isUndo;
    apply(edit_.before);
}

void UVTopologyRestoreObj::Redo()
{
    apply(edit_.after);
}

int UVTopologyRestoreObj::Size()
{
    const std::size_t uvBytes = (edit_.before.uvs.size() + edit_.after.uvs.size()) * sizeof(muv::Vec2);
    const std::size_t cornerBytes =
        (edit_.before.cornerUvs.size() + edit_.after.cornerUvs.size()) * sizeof(std::uint32_t);
    const std::size_t bytes = sizeof(*this) + uvBytes + cornerBytes;
    return bytes > 0x7fffffffu ? 0x7fffffff : static_cast<int>(bytes);
}

void UVTopologyRestoreObj::apply(const muv::UvState& state)
{
    INode* node = nodeFromHandle(nodeHandle_);
    if (!node) {
        return; // 节点已被删除，撤销对象自然失效
    }
    std::wstring reason;
    if (!writeNodeUvState(node, mapChannel_, state, &reason)) {
        return;
    }
    notifyUvChanged(node);
    if (onApplied_) {
        onApplied_();
    }
}

bool commitUvTopologyEdit(INode* node, int mapChannel, const muv::UvTopologyEdit& edit,
                          const MCHAR* undoTitle, RefreshCallback onApplied, std::wstring* reason)
{
    if (!node) {
        setReason(reason, L"未选择对象");
        return false;
    }
    if (edit.empty()) {
        setReason(reason, L"UV 拓扑没有发生变化");
        return false;
    }
    if (edit.before.uvs.empty() || edit.after.uvs.empty() || edit.after.cornerUvs.empty()) {
        setReason(reason, L"UV 拓扑状态不完整");
        return false;
    }

    const AnimHandle handle = Animatable::GetHandleByAnim(node);
    if (handle == Animatable::kInvalidAnimHandle) {
        setReason(reason, L"无法获取对象句柄");
        return false;
    }

    theHold.Begin();
    std::wstring writeReason;
    if (!writeNodeUvState(node, mapChannel, edit.after, &writeReason)) {
        theHold.Cancel();
        if (reason) {
            *reason = writeReason;
        }
        return false;
    }
    theHold.Put(new UVTopologyRestoreObj(handle, mapChannel, edit, onApplied));
    notifyUvChanged(node);
    theHold.Accept((undoTitle && undoTitle[0]) ? undoTitle : _T("MaxUVEditor UV 拓扑编辑"));
    return true;
}

// ---------------------------------------------------------------------------
// UV 通道级（新建 / 复制 / 移除）撤销
// ---------------------------------------------------------------------------

UVChannelRestoreObj::UVChannelRestoreObj(AnimHandle nodeHandle, int mapChannel, bool beforeExists,
                                         muv::UvState before, bool afterExists, muv::UvState after,
                                         RefreshCallback onApplied)
    : nodeHandle_(nodeHandle)
    , mapChannel_(mapChannel)
    , beforeExists_(beforeExists)
    , afterExists_(afterExists)
    , before_(std::move(before))
    , after_(std::move(after))
    , onApplied_(onApplied)
{
}

void UVChannelRestoreObj::Restore(int isUndo)
{
    (void)isUndo;
    apply(beforeExists_, before_);
}

void UVChannelRestoreObj::Redo()
{
    apply(afterExists_, after_);
}

int UVChannelRestoreObj::Size()
{
    const std::size_t uvBytes = (before_.uvs.size() + after_.uvs.size()) * sizeof(muv::Vec2);
    const std::size_t cornerBytes =
        (before_.cornerUvs.size() + after_.cornerUvs.size()) * sizeof(std::uint32_t);
    const std::size_t bytes = sizeof(*this) + uvBytes + cornerBytes;
    return bytes > 0x7fffffffu ? 0x7fffffff : static_cast<int>(bytes);
}

void UVChannelRestoreObj::apply(bool exists, const muv::UvState& state)
{
    INode* node = nodeFromHandle(nodeHandle_);
    if (!node) {
        return; // 节点已被删除，撤销对象自然失效
    }
    std::wstring reason;
    if (exists) {
        bool created = false;
        if (!ensureNodeUvChannel(node, mapChannel_, &created, &reason)) {
            return;
        }
        if (state.empty() || !writeNodeUvState(node, mapChannel_, state, &reason)) {
            return;
        }
    } else {
        std::wstring removeReason;
        if (!disableNodeUvChannel(node, mapChannel_, &removeReason)) {
            return;
        }
    }
    notifyUvChanged(node);
    if (onApplied_) {
        onApplied_();
    }
}

bool commitUvChannelState(INode* node, int mapChannel, const muv::UvState& after, bool afterExists,
                          const MCHAR* undoTitle, RefreshCallback onApplied, std::wstring* reason)
{
    if (!node) {
        setReason(reason, L"未选择对象");
        return false;
    }
    if (mapChannel < 1 || mapChannel >= MAX_MESHMAPS) {
        setReason(reason, L"映射通道号超出范围（1-99）");
        return false;
    }
    if (!isNodeDirectlyEditable(node)) {
        setReason(reason, L"仅支持无修改器的 Editable Poly / Editable Mesh 直接写回 UV 通道");
        return false;
    }
    if (afterExists && (after.uvs.empty() || after.cornerUvs.empty())) {
        setReason(reason, L"UV 通道状态为空");
        return false;
    }

    bool beforeExists = false;
    muv::UvState before;
    {
        std::wstring readReason;
        beforeExists = readNodeUvState(node, mapChannel, before, &readReason);
    }
    if (afterExists && beforeExists && before == after) {
        setReason(reason, L"UV 通道内容没有发生变化");
        return false;
    }
    if (!afterExists && !beforeExists) {
        setReason(reason, L"该 UV 通道原本不存在");
        return false;
    }

    const AnimHandle handle = Animatable::GetHandleByAnim(node);
    if (handle == Animatable::kInvalidAnimHandle) {
        setReason(reason, L"无法获取对象句柄");
        return false;
    }

    theHold.Begin();
    std::wstring writeReason;
    bool ok = false;
    if (afterExists) {
        bool created = false;
        ok = ensureNodeUvChannel(node, mapChannel, &created, &writeReason)
             && writeNodeUvState(node, mapChannel, after, &writeReason);
    } else {
        ok = disableNodeUvChannel(node, mapChannel, &writeReason);
    }
    if (!ok) {
        theHold.Cancel();
        if (reason) {
            *reason = writeReason;
        }
        return false;
    }
    theHold.Put(new UVChannelRestoreObj(handle, mapChannel, beforeExists, before, afterExists, after, onApplied));
    notifyUvChanged(node);
    theHold.Accept((undoTitle && undoTitle[0]) ? undoTitle : _T("MaxUVEditor UV 通道编辑"));
    return true;
}

// ---------------------------------------------------------------------------
// UDIM 复制（克隆几何面 + UV 状态）撤销
// ---------------------------------------------------------------------------

UVFaceCopyRestoreObj::UVFaceCopyRestoreObj(AnimHandle nodeHandle, int mapChannel, muv::UvTopologyEdit edit,
                                           int baseFaceCount, RefreshCallback onApplied)
    : nodeHandle_(nodeHandle)
    , mapChannel_(mapChannel)
    , edit_(std::move(edit))
    , baseFaceCount_(baseFaceCount)
    , onApplied_(onApplied)
{
}

void UVFaceCopyRestoreObj::Restore(int isUndo)
{
    (void)isUndo;
    INode* node = nodeFromHandle(nodeHandle_);
    if (!node) {
        return; // 节点已被删除，撤销对象自然失效
    }
    std::wstring reason;
    if (!deleteNodeFacesFrom(node, baseFaceCount_, &reason)) {
        return;
    }
    if (!writeNodeUvState(node, mapChannel_, edit_.before, &reason)) {
        return;
    }
    notifyTopologyChanged(node);
    notifyUvChanged(node);
    if (onApplied_) {
        onApplied_();
    }
}

void UVFaceCopyRestoreObj::Redo()
{
    INode* node = nodeFromHandle(nodeHandle_);
    if (!node) {
        return;
    }
    const std::vector<int> sources(edit_.appendedFaceSources.begin(), edit_.appendedFaceSources.end());
    std::vector<int> newFaces;
    std::wstring reason;
    if (!duplicateNodeFaces(node, sources, &newFaces, &reason)) {
        return;
    }
    if (!writeNodeUvState(node, mapChannel_, edit_.after, &reason)) {
        deleteNodeFacesFrom(node, baseFaceCount_, nullptr); // 写回失败：回滚克隆面
        return;
    }
    notifyTopologyChanged(node);
    notifyUvChanged(node);
    if (onApplied_) {
        onApplied_();
    }
}

int UVFaceCopyRestoreObj::Size()
{
    const std::size_t uvBytes = (edit_.before.uvs.size() + edit_.after.uvs.size()) * sizeof(muv::Vec2);
    const std::size_t cornerBytes =
        (edit_.before.cornerUvs.size() + edit_.after.cornerUvs.size()) * sizeof(std::uint32_t);
    const std::size_t faceBytes = edit_.appendedFaceSources.size() * sizeof(std::uint32_t);
    const std::size_t bytes = sizeof(*this) + uvBytes + cornerBytes + faceBytes;
    return bytes > 0x7fffffffu ? 0x7fffffff : static_cast<int>(bytes);
}

bool commitUvFaceCopy(INode* node, int mapChannel, const muv::UvTopologyEdit& edit,
                      const MCHAR* undoTitle, RefreshCallback onApplied, std::wstring* reason)
{
    if (!node) {
        setReason(reason, L"未选择对象");
        return false;
    }
    if (edit.appendedFaceSources.empty()) {
        setReason(reason, L"编辑记录中没有新增面信息");
        return false;
    }
    if (edit.before.uvs.empty() || edit.after.uvs.empty() || edit.after.cornerUvs.empty()) {
        setReason(reason, L"UV 拓扑状态不完整");
        return false;
    }

    int baseFaceCount = 0;
    std::wstring countReason;
    if (!nodeFaceCount(node, &baseFaceCount, &countReason)) {
        if (reason) {
            *reason = countReason;
        }
        return false;
    }

    const AnimHandle handle = Animatable::GetHandleByAnim(node);
    if (handle == Animatable::kInvalidAnimHandle) {
        setReason(reason, L"无法获取对象句柄");
        return false;
    }

    theHold.Begin();
    const std::vector<int> sources(edit.appendedFaceSources.begin(), edit.appendedFaceSources.end());
    std::vector<int> newFaces;
    std::wstring writeReason;
    if (!duplicateNodeFaces(node, sources, &newFaces, &writeReason)) {
        theHold.Cancel();
        if (reason) {
            *reason = writeReason;
        }
        return false;
    }
    if (!writeNodeUvState(node, mapChannel, edit.after, &writeReason)) {
        deleteNodeFacesFrom(node, baseFaceCount, nullptr); // 写回失败：回滚克隆面
        theHold.Cancel();
        if (reason) {
            *reason = writeReason;
        }
        return false;
    }
    theHold.Put(new UVFaceCopyRestoreObj(handle, mapChannel, edit, baseFaceCount, onApplied));
    notifyTopologyChanged(node);
    notifyUvChanged(node);
    theHold.Accept((undoTitle && undoTitle[0]) ? undoTitle : _T("MaxUVEditor UV 复制到下一 UDIM"));
    return true;
}

// ---------------------------------------------------------------------------
// Phase 6 批次 31：多物体同时编辑（多节点写回，共用一条原生撤销记录）
// ---------------------------------------------------------------------------

bool commitMultiUvEdits(const std::vector<INode*>& nodes, int mapChannel,
                        const std::vector<std::vector<muv::Vec2>>& afters,
                        const MCHAR* undoTitle, RefreshCallback onApplied, std::wstring* reason,
                        const std::vector<std::vector<muv::Vec2>>* explicitBefores)
{
    if (nodes.empty() || nodes.size() != afters.size()) {
        setReason(reason, L"多物体写回参数不一致");
        return false;
    }

    struct Entry {
        INode* node = nullptr;
        AnimHandle handle = 0;
        std::vector<muv::Vec2> before;
        const std::vector<muv::Vec2>* after = nullptr;
        bool changed = false;
        bool written = false;
    };
    std::vector<Entry> entries(nodes.size());
    int changedCount = 0;
    const bool useExplicitBefores = explicitBefores && explicitBefores->size() == nodes.size();
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        INode* node = nodes[i];
        if (!node) {
            setReason(reason, L"未选择对象");
            return false;
        }
        if (!isNodeDirectlyEditable(node)) {
            setReason(reason, L"仅支持无修改器的 Editable Poly / Editable Mesh 写回");
            return false;
        }
        const AnimHandle handle = Animatable::GetHandleByAnim(node);
        if (handle == Animatable::kInvalidAnimHandle) {
            setReason(reason, L"无法获取对象句柄");
            return false;
        }
        Entry& e = entries[i];
        e.node = node;
        e.handle = handle;
        e.after = &afters[i];
        std::vector<muv::Vec2> current;
        std::wstring readReason;
        if (!readNodeUvArray(node, mapChannel, current, &readReason)) {
            if (reason) {
                *reason = readReason;
            }
            return false;
        }
        if (current.size() != afters[i].size()) {
            setReason(reason, L"UV 顶点数量不一致，无法写回");
            return false;
        }
        if (useExplicitBefores && (*explicitBefores)[i].size() == afters[i].size()) {
            e.before = (*explicitBefores)[i];
        } else {
            e.before = std::move(current);
        }
        e.changed = e.before != afters[i];
        if (e.changed) {
            ++changedCount;
        }
    }
    if (changedCount == 0) {
        setReason(reason, L"UV 没有发生变化");
        return false;
    }

    theHold.Begin();
    for (std::size_t i = 0; i < entries.size(); ++i) {
        Entry& e = entries[i];
        if (!e.changed) {
            continue;
        }
        std::wstring writeReason;
        if (!writeNodeUvArray(e.node, mapChannel, *e.after, &writeReason)) {
            // 回滚已写节点后再取消本次事务，保证多物体写回要么全成要么全不变。
            for (std::size_t j = 0; j < i; ++j) {
                if (entries[j].written) {
                    writeNodeUvArray(entries[j].node, mapChannel, entries[j].before, nullptr);
                }
            }
            theHold.Cancel();
            if (reason) {
                *reason = writeReason;
            }
            return false;
        }
        e.written = true;
        theHold.Put(new UVRestoreObj(e.handle, mapChannel, e.before, *e.after, onApplied));
        notifyUvChanged(e.node);
    }
    theHold.Accept((undoTitle && undoTitle[0]) ? undoTitle : _T("MaxUVEditor UV 编辑"));
    return true;
}

bool commitMultiUvTopologyEdits(const std::vector<INode*>& nodes, int mapChannel,
                                const std::vector<muv::UvTopologyEdit>& edits,
                                const MCHAR* undoTitle, RefreshCallback onApplied, std::wstring* reason)
{
    if (nodes.empty() || nodes.size() != edits.size()) {
        setReason(reason, L"多物体拓扑写回参数不一致");
        return false;
    }

    struct Entry {
        INode* node = nullptr;
        AnimHandle handle = 0;
        const muv::UvTopologyEdit* edit = nullptr;
        bool written = false;
    };
    std::vector<Entry> entries(nodes.size());
    int activeCount = 0;
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        INode* node = nodes[i];
        if (!node) {
            setReason(reason, L"未选择对象");
            return false;
        }
        if (!isNodeDirectlyEditable(node)) {
            setReason(reason, L"仅支持无修改器的 Editable Poly / Editable Mesh 写回");
            return false;
        }
        const muv::UvTopologyEdit& edit = edits[i];
        if (edit.empty()) {
            continue; // 该对象本次无改动（如空分片）
        }
        if (edit.before.uvs.empty() || edit.after.uvs.empty() || edit.after.cornerUvs.empty()) {
            setReason(reason, L"UV 拓扑状态不完整");
            return false;
        }
        const AnimHandle handle = Animatable::GetHandleByAnim(node);
        if (handle == Animatable::kInvalidAnimHandle) {
            setReason(reason, L"无法获取对象句柄");
            return false;
        }
        Entry& e = entries[i];
        e.node = node;
        e.handle = handle;
        e.edit = &edit;
        ++activeCount;
    }
    if (activeCount == 0) {
        setReason(reason, L"UV 拓扑没有发生变化");
        return false;
    }

    theHold.Begin();
    for (std::size_t i = 0; i < entries.size(); ++i) {
        Entry& e = entries[i];
        if (!e.edit) {
            continue;
        }
        std::wstring writeReason;
        if (!writeNodeUvState(e.node, mapChannel, e.edit->after, &writeReason)) {
            for (std::size_t j = 0; j < i; ++j) {
                if (entries[j].written) {
                    writeNodeUvState(entries[j].node, mapChannel, entries[j].edit->before, nullptr);
                }
            }
            theHold.Cancel();
            if (reason) {
                *reason = writeReason;
            }
            return false;
        }
        e.written = true;
        theHold.Put(new UVTopologyRestoreObj(e.handle, mapChannel, *e.edit, onApplied));
        notifyUvChanged(e.node);
    }
    theHold.Accept((undoTitle && undoTitle[0]) ? undoTitle : _T("MaxUVEditor UV 拓扑编辑"));
    return true;
}

bool commitMultiUvFaceCopy(const std::vector<INode*>& nodes, int mapChannel,
                           const std::vector<muv::UvTopologyEdit>& edits,
                           const MCHAR* undoTitle, RefreshCallback onApplied, std::wstring* reason)
{
    if (nodes.empty() || nodes.size() != edits.size()) {
        setReason(reason, L"多物体写回参数不一致");
        return false;
    }

    struct Entry {
        INode* node = nullptr;
        AnimHandle handle = 0;
        const muv::UvTopologyEdit* edit = nullptr;
        int baseFaceCount = 0;
        bool cloned = false;
    };
    std::vector<Entry> entries(nodes.size());
    int activeCount = 0;
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        INode* node = nodes[i];
        if (!node) {
            setReason(reason, L"未选择对象");
            return false;
        }
        if (!isNodeDirectlyEditable(node)) {
            setReason(reason, L"仅支持无修改器的 Editable Poly / Editable Mesh 写回");
            return false;
        }
        const muv::UvTopologyEdit& edit = edits[i];
        if (edit.empty()) {
            continue; // 该对象本次无改动（如未选中其面）
        }
        if (edit.appendedFaceSources.empty()) {
            setReason(reason, L"新增面编辑记录缺少源面信息");
            return false;
        }
        if (edit.before.uvs.empty() || edit.after.uvs.empty() || edit.after.cornerUvs.empty()) {
            setReason(reason, L"UV 拓扑状态不完整");
            return false;
        }
        const AnimHandle handle = Animatable::GetHandleByAnim(node);
        if (handle == Animatable::kInvalidAnimHandle) {
            setReason(reason, L"无法获取对象句柄");
            return false;
        }
        int baseFaceCount = 0;
        std::wstring countReason;
        if (!nodeFaceCount(node, &baseFaceCount, &countReason)) {
            if (reason) {
                *reason = countReason;
            }
            return false;
        }
        Entry& e = entries[i];
        e.node = node;
        e.handle = handle;
        e.edit = &edit;
        e.baseFaceCount = baseFaceCount;
        ++activeCount;
    }
    if (activeCount == 0) {
        setReason(reason, L"UV 拓扑没有发生变化");
        return false;
    }

    auto rollback = [&entries, mapChannel](std::size_t upto) {
        for (std::size_t j = 0; j < upto; ++j) {
            Entry& p = entries[j];
            if (!p.edit || !p.cloned) {
                continue;
            }
            deleteNodeFacesFrom(p.node, p.baseFaceCount, nullptr);
            writeNodeUvState(p.node, mapChannel, p.edit->before, nullptr);
            p.cloned = false;
        }
    };

    theHold.Begin();
    for (std::size_t i = 0; i < entries.size(); ++i) {
        Entry& e = entries[i];
        if (!e.edit) {
            continue;
        }
        std::vector<int> sources(e.edit->appendedFaceSources.begin(), e.edit->appendedFaceSources.end());
        std::vector<int> newFaces;
        std::wstring writeReason;
        if (!duplicateNodeFaces(e.node, sources, &newFaces, &writeReason)) {
            rollback(i);
            theHold.Cancel();
            if (reason) {
                *reason = writeReason;
            }
            return false;
        }
        e.cloned = true;
        if (!writeNodeUvState(e.node, mapChannel, e.edit->after, &writeReason)) {
            deleteNodeFacesFrom(e.node, e.baseFaceCount, nullptr);
            writeNodeUvState(e.node, mapChannel, e.edit->before, nullptr);
            e.cloned = false;
            rollback(i);
            theHold.Cancel();
            if (reason) {
                *reason = writeReason;
            }
            return false;
        }
        theHold.Put(new UVFaceCopyRestoreObj(e.handle, mapChannel, *e.edit, e.baseFaceCount, onApplied));
    }
    for (Entry& e : entries) {
        if (!e.edit) {
            continue;
        }
        notifyTopologyChanged(e.node);
        notifyUvChanged(e.node);
    }
    theHold.Accept((undoTitle && undoTitle[0]) ? undoTitle : _T("MaxUVEditor UV 复制到下一 UDIM（多物体）"));
    return true;
}

bool commitMultiUvChannelStates(const std::vector<INode*>& nodes, int mapChannel,
                                const std::vector<muv::UvState>& afters, bool afterExists,
                                const MCHAR* undoTitle, RefreshCallback onApplied, std::wstring* reason,
                                int* changedCount)
{
    if (changedCount) {
        *changedCount = 0;
    }
    if (nodes.empty() || nodes.size() != afters.size()) {
        setReason(reason, L"多物体通道写回参数不一致");
        return false;
    }
    if (mapChannel < 1 || mapChannel >= MAX_MESHMAPS) {
        setReason(reason, L"映射通道号超出范围（1-99）");
        return false;
    }

    struct Entry {
        INode* node = nullptr;
        AnimHandle handle = 0;
        bool beforeExists = false;
        muv::UvState before;
        const muv::UvState* after = nullptr;
        bool changed = false;
        bool touched = false; ///< 已开始写入该节点（失败回滚时需恢复）
    };
    std::vector<Entry> entries(nodes.size());
    int activeCount = 0;
    for (std::size_t i = 0; i < nodes.size(); ++i) {
        INode* node = nodes[i];
        if (!node) {
            setReason(reason, L"未选择对象");
            return false;
        }
        if (!isNodeDirectlyEditable(node)) {
            setReason(reason, L"仅支持无修改器的 Editable Poly / Editable Mesh 写回 UV 通道");
            return false;
        }
        if (afterExists && (afters[i].uvs.empty() || afters[i].cornerUvs.empty())) {
            setReason(reason, L"UV 通道状态为空");
            return false;
        }
        const AnimHandle handle = Animatable::GetHandleByAnim(node);
        if (handle == Animatable::kInvalidAnimHandle) {
            setReason(reason, L"无法获取对象句柄");
            return false;
        }
        Entry& e = entries[i];
        e.node = node;
        e.handle = handle;
        e.after = &afters[i];
        {
            std::wstring readReason;
            e.beforeExists = readNodeUvState(node, mapChannel, e.before, &readReason);
        }
        if (afterExists && e.beforeExists && e.before == afters[i]) {
            continue; // 目标通道已存在且内容一致：跳过该对象
        }
        if (!afterExists && !e.beforeExists) {
            continue; // 目标通道原本不存在、也无内容可移除
        }
        e.changed = true;
        ++activeCount;
    }
    if (activeCount == 0) {
        setReason(reason, L"UV 通道内容没有发生变化");
        return false;
    }

    // 恢复单个节点到写回前状态（用于事务失败回滚；静默处理失败，不覆盖原始错误原因）。
    auto restoreEntry = [mapChannel](Entry& p) {
        if (!p.touched) {
            return;
        }
        if (p.beforeExists) {
            bool created = false;
            ensureNodeUvChannel(p.node, mapChannel, &created, nullptr);
            writeNodeUvState(p.node, mapChannel, p.before, nullptr);
        } else {
            disableNodeUvChannel(p.node, mapChannel, nullptr);
        }
        p.touched = false;
    };

    theHold.Begin();
    for (std::size_t i = 0; i < entries.size(); ++i) {
        Entry& e = entries[i];
        if (!e.changed) {
            continue;
        }
        std::wstring writeReason;
        bool ok = false;
        e.touched = true;
        if (afterExists) {
            bool created = false;
            ok = ensureNodeUvChannel(e.node, mapChannel, &created, &writeReason)
                 && writeNodeUvState(e.node, mapChannel, *e.after, &writeReason);
        } else {
            ok = disableNodeUvChannel(e.node, mapChannel, &writeReason);
        }
        if (!ok) {
            // 回滚本次及此前已触动的节点后取消事务，保证多物体通道写回要么全成要么全不变。
            for (std::size_t j = 0; j <= i; ++j) {
                restoreEntry(entries[j]);
            }
            theHold.Cancel();
            if (reason) {
                *reason = writeReason;
            }
            return false;
        }
        theHold.Put(new UVChannelRestoreObj(e.handle, mapChannel, e.beforeExists, e.before,
                                            afterExists, *e.after, onApplied));
    }
    for (Entry& e : entries) {
        if (e.changed) {
            notifyUvChanged(e.node);
        }
    }
    theHold.Accept((undoTitle && undoTitle[0]) ? undoTitle : _T("MaxUVEditor UV 通道编辑（多物体）"));
    if (changedCount) {
        *changedCount = activeCount;
    }
    return true;
}

UVSelectionRestoreObj::UVSelectionRestoreObj(muv::Selection before, muv::Selection after,
                                             SelectionApplyCallback onApply)
    : before_(std::move(before))
    , after_(std::move(after))
    , onApply_(std::move(onApply))
{
}

void UVSelectionRestoreObj::Restore(int isUndo)
{
    (void)isUndo;
    if (onApply_) {
        onApply_(before_);
    }
}

void UVSelectionRestoreObj::Redo()
{
    if (onApply_) {
        onApply_(after_);
    }
}

int UVSelectionRestoreObj::Size()
{
    const std::size_t bytes = sizeof(*this)
                              + before_.verts.size() + before_.edges.size() + before_.faces.size()
                              + after_.verts.size() + after_.edges.size() + after_.faces.size();
    return bytes > 0x7fffffffu ? 0x7fffffff : static_cast<int>(bytes);
}

bool commitUvSelectionChange(const muv::Selection& before, const muv::Selection& after,
                             SelectionApplyCallback onApply, const MCHAR* undoTitle)
{
    if (before == after || !onApply) {
        return false;
    }
    if (theHold.Holding()) {
        return false;
    }
    theHold.Begin();
    theHold.Put(new UVSelectionRestoreObj(before, after, std::move(onApply)));
    theHold.Accept((undoTitle && undoTitle[0]) ? undoTitle : _T("MaxUVEditor 选择变更"));
    return true;
}

} // namespace muvmax
