#include "SceneSync.h"
#include "UvStateStore.h"
#include "muv/UvPersist.h"

#include <QStringList>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <string>
#include <utility>

#include <inode.h>
#include <maxapi.h>

#include "MeshBridge.h"
#include "SubObjectBridge.h"
#include "muv/MeshGuard.h"

namespace {

SceneSync* g_activeSync = nullptr;

constexpr int kPollIntervalMs = 20;
constexpr std::uint64_t kQuietMs = 120;
/// 连续事件（拖拽顶点 / 移动旋转缩放节点）不断重置静默窗口时的强制刷新上限。
/// 批次 27 由 160ms 收紧到 90ms：拖拽期间约每 0.1 秒刷新一次，更跟手。
constexpr std::uint64_t kMaxGateDelayMs = 90;

bool sameSubSelection(const muv::SubSelection& a, const muv::SubSelection& b)
{
    return a.valid && b.valid && a.mode == b.mode && a.selection.verts == b.selection.verts
           && a.selection.edges == b.selection.edges && a.selection.faces == b.selection.faces;
}

} // namespace

SceneSync::SceneSync(QObject* parent)
    : QObject(parent)
    , gate_(kQuietMs)
{
    // 拖拽期间事件持续到来：静默 120ms 仍会放行，但最多 90ms 也强制刷新一次，避免拖到松开才更新。
    gate_.setMaxDelayMs(kMaxGateDelayMs);
    pollTimer_.setInterval(kPollIntervalMs);
    connect(&pollTimer_, &QTimer::timeout, this, &SceneSync::onPoll);
}

SceneSync::~SceneSync()
{
    stop();
}

bool SceneSync::start()
{
    if (registered_) {
        return true;
    }
    ISceneEventManager* mgr = GetISceneEventManager();
    if (!mgr) {
        return false;
    }
    // Max 侧立即派发事件；高频拖拽由 DebounceGate 合并（quiet 120ms）。
    callbackKey_ = mgr->RegisterCallback(this, FALSE, 0, FALSE);
    if (callbackKey_ == 0) {
        return false;
    }
    registered_ = true;
    g_activeSync = this;
    gate_.reset();
    exclusiveState_.reset();
    // 轮询定时器延迟到首次事件 / 刷新时启动：此时 Max 的 Qt 事件循环必然已就绪。
    return true;
}

void SceneSync::stop()
{
    if (registered_) {
        if (ISceneEventManager* mgr = GetISceneEventManager()) {
            mgr->UnRegisterCallback(callbackKey_);
        }
        registered_ = false;
        callbackKey_ = 0;
    }
    pollTimer_.stop();
    if (g_activeSync == this) {
        g_activeSync = nullptr;
    }
    gate_.reset();
    exclusiveState_.reset();
    hasCachedNode_ = false;
    cachedNodeHandle_ = 0;
    cachedMesh_.reset();
    cachedTopo_.clear();
    cachedMerged_ = false;
    cachedPartKeys_.clear();
    hasPushedSub_ = false;
    pushedUvSub_ = muv::SubSelection{};
}

void SceneSync::markDirty(muv::DirtyFlag flag)
{
    if (exclusiveState_.markDirty(flag, gate_, nowMs())) {
        ensurePolling();
    }
}

void SceneSync::flushNow()
{
    if (exclusiveState_.isExclusive()) {
        exclusiveState_.markDirty(muv::DirtyFlag::Manual, gate_, nowMs());
        return;
    }
    muv::DirtyFlag flags = gate_.pendingFlags();
    gate_.reset();
    if (!muv::anyFlag(flags)) {
        flags = muv::DirtyFlag::Manual;
    }
    doFlush(flags);
}

void SceneSync::beginExclusive()
{
    exclusiveState_.begin();
}

void SceneSync::endExclusive(bool discardPending)
{
    if (exclusiveState_.end(discardPending, gate_, nowMs())) {
        ensurePolling();
    }
}

void SceneSync::notePushedSubSelection(const muv::Mesh& mesh, const muv::UvTopology& topo,
                                      const muv::SubObjectSelection& sub3d)
{
    pushedUvSub_ = muv::subObjectToUvSelection(mesh, topo, sub3d);
    hasPushedSub_ = pushedUvSub_.valid;
}

void SceneSync::clearPushedSubSelection()
{
    hasPushedSub_ = false;
    pushedUvSub_ = muv::SubSelection{};
}

void SceneSync::ensurePolling()
{
    if (registered_ && !pollTimer_.isActive()) {
        pollTimer_.start();
    }
}

void SceneSync::requestGlobalRefresh()
{
    if (g_activeSync) {
        g_activeSync->markDirty(muv::DirtyFlag::Manual);
    }
}

void SceneSync::SelectionChanged(NodeKeyTab& nodes)
{
    (void)nodes;
    markDirty(muv::DirtyFlag::Selection);
}

void SceneSync::TopologyChanged(NodeKeyTab& nodes)
{
    (void)nodes;
    markDirty(muv::DirtyFlag::Topology);
}

void SceneSync::SubobjectSelectionChanged(NodeKeyTab& nodes)
{
    (void)nodes;
    markDirty(muv::DirtyFlag::Subobject);
}

void SceneSync::Deleted(NodeKeyTab& nodes)
{
    (void)nodes;
    markDirty(muv::DirtyFlag::Deleted | muv::DirtyFlag::Selection);
}

void SceneSync::ModelStructured(NodeKeyTab& nodes)
{
    (void)nodes;
    markDirty(muv::DirtyFlag::Topology);
}

void SceneSync::GeometryChanged(NodeKeyTab& nodes)
{
    (void)nodes;
    markDirty(muv::DirtyFlag::Topology);
}

void SceneSync::MappingChanged(NodeKeyTab& nodes)
{
    (void)nodes;
    markDirty(muv::DirtyFlag::Topology);
}

void SceneSync::ModelOtherEvent(NodeKeyTab& nodes)
{
    (void)nodes;
    markDirty(muv::DirtyFlag::Topology);
}

void SceneSync::ControllerOtherEvent(NodeKeyTab& nodes)
{
    (void)nodes;
    markDirty(muv::DirtyFlag::Topology);
}

void SceneSync::onPoll()
{
    static const bool debugLog = []() {
        char buf[8] = {};
        const DWORD n = ::GetEnvironmentVariableA("MUV_DEBUG", buf, static_cast<DWORD>(sizeof(buf)));
        return n > 0 && buf[0] == '1';
    }();
    static int s_pollLogCount = 0;
    if (debugLog && s_pollLogCount < 2) {
        ++s_pollLogCount;
        wchar_t dir[MAX_PATH];
        if (::GetTempPathW(MAX_PATH, dir) > 0) {
            std::wstring path(dir);
            path += L"muv_scene_poll.log";
            if (FILE* fp = nullptr; _wfopen_s(&fp, path.c_str(), L"a") == 0 && fp) {
                std::fprintf(fp, "POLL_FIRED count=%d exclusive=%d\n", s_pollLogCount, exclusiveState_.depth());
                std::fclose(fp);
            }
        }
    }
    if (!registered_ || exclusiveState_.isExclusive()) {
        return;
    }
    if (tick_) {
        tick_();
    }
    muv::DirtyFlag due = muv::DirtyFlag::None;
    if (gate_.takeDue(nowMs(), due)) {
        doFlush(due);
    }
}

void SceneSync::doFlush(muv::DirtyFlag flags)
{
    // 仅 3D 子对象选择变化：走轻量路径，不重读网格（避免打断 UV 视口交互）
    if (flags == muv::DirtyFlag::Subobject && trySubObjectOnly(flags)) {
        return;
    }
    const SyncResult result = readSelection(flags);
    if (sink_) {
        sink_(result);
    }
}

bool SceneSync::trySubObjectOnly(muv::DirtyFlag flags)
{
    Interface* ip = GetCOREInterface();
    if (!ip || ip->GetSelNodeCount() <= 0) {
        return false;
    }
    INode* node = ip->GetSelNode(0);
    if (!node || !hasCachedNode_ || !cachedMesh_ || !cachedTopo_.built()) {
        return false;
    }
    if (cachedMerged_) {
        return false; // 多物体合并模式：不把单个节点的 3D 子对象选择映射回合并网格
    }
    if (static_cast<std::uintptr_t>(Animatable::GetHandleByAnim(node)) != cachedNodeHandle_) {
        return false;
    }

    muv::SubSelection sub;
    std::wstring reason;
    if (!muvmax::readSubObjectAsUv(node, *cachedMesh_, cachedTopo_, sub, &reason)) {
        return false; // 只读 / 已加修改器 / 拓扑变化：退回全量刷新
    }
    SyncResult result;
    result.dirty = flags;
    result.subOnly = true;
    result.hasSelection = true;
    if (sub.valid) {
        if (hasPushedSub_ && sameSubSelection(sub, pushedUvSub_)) {
            // 回写回声：3D 选择与面板刚写回的一致，面板选区已是精确的 UV 子集，不再反向覆盖。
            return true;
        }
        hasPushedSub_ = false;
        result.hasSubSelection = true;
        result.subSelection = std::move(sub);
    }
    if (sink_) {
        sink_(result);
    }
    return true;
}

SyncResult SceneSync::readSelection(muv::DirtyFlag flags)
{
    SyncResult result;
    result.dirty = flags;
    result.activeChannel = mapChannel_;

    Interface* ip = GetCOREInterface();
    if (!ip) {
        result.label = QString::fromUtf8("3ds Max 未就绪");
        return result;
    }

    const int selCount = ip->GetSelNodeCount();
    result.selectedCount = selCount;
    if (selCount <= 0) {
        hasCachedNode_ = false;
        cachedMesh_.reset();
        cachedTopo_.clear();
        cachedMerged_ = false;
        cachedPartKeys_.clear();
        hasPushedSub_ = false;
        pushedUvSub_ = muv::SubSelection{};
        result.label = QString::fromUtf8("未选中对象");
        result.notice = QString::fromUtf8("在 3ds Max 中选择一个 Editable Poly / Editable Mesh 对象以显示其 UV");
        return result;
    }

    INode* node = ip->GetSelNode(0);
    if (!node) {
        result.label = QString::fromUtf8("未选中对象");
        return result;
    }

    // ---- 批次 31：多物体同时编辑（全部选中对象均可直接写回且启用目标 UV 通道时合并） ----
    if (selCount > 1) {
        bool canMerge = true;
        std::vector<INode*> nodes;
        nodes.reserve(static_cast<std::size_t>(selCount));
        std::vector<std::vector<int>> channelsPerNode;
        for (int i = 0; i < selCount && canMerge; ++i) {
            INode* n = ip->GetSelNode(i);
            if (!n || !muvmax::isNodeDirectlyEditable(n)) {
                canMerge = false;
                break;
            }
            nodes.push_back(n);
            std::vector<int> chans;
            if (!muvmax::listNodeUvChannels(n, chans, nullptr)
                || std::find(chans.begin(), chans.end(), mapChannel_) == chans.end()) {
                canMerge = false;
                break;
            }
            channelsPerNode.push_back(std::move(chans));
        }

        std::vector<muv::Mesh> meshes;
        std::vector<std::uint64_t> keys;
        std::vector<muv::PersistedUvMarkers> nodeMarkers;
        QStringList names;
        if (canMerge) {
            meshes.resize(nodes.size());
            nodeMarkers.resize(nodes.size());
            keys.reserve(nodes.size());
            for (std::size_t i = 0; i < nodes.size(); ++i) {
                muvmax::ReadMeshResult read;
                std::wstring reason;
                if (!muvmax::readNodeMesh(nodes[i], ip->GetTime(), mapChannel_, read, &reason) || !read.writable
                    || !read.hasUvChannel) {
                    canMerge = false;
                    break;
                }
                meshes[i] = std::move(read.mesh);
                keys.push_back(static_cast<std::uint64_t>(Animatable::GetHandleByAnim(nodes[i])));
                // P2-12/P2-10：各节点持久化的 seam / 钉住标记（局部坐标），稍后按分片偏移合并。
                muv::PersistedUvMarkers localMarkers;
                if (muv::decodeUvMarkers(muvmax::readNodeUvMarkers(nodes[i]), localMarkers)) {
                    nodeMarkers[i] = std::move(localMarkers);
                }
                names << QString::fromWCharArray(nodes[i]->GetName());
            }
        }

        if (canMerge) {
            std::vector<const muv::Mesh*> ptrs;
            ptrs.reserve(meshes.size());
            for (const muv::Mesh& m : meshes) {
                ptrs.push_back(&m);
            }
            muv::MergedMesh merged;
            if (muv::mergeMeshes(ptrs, merged)) {
                for (std::size_t i = 0; i < merged.parts.size() && i < keys.size(); ++i) {
                    merged.parts[i].nodeKey = keys[i];
                }
                // 通道列表取各对象共同启用的通道交集（切换通道后仍可合并的范围）。
                std::vector<int> common = channelsPerNode.empty() ? std::vector<int>{} : channelsPerNode[0];
                for (std::size_t i = 1; i < channelsPerNode.size(); ++i) {
                    std::vector<int> next;
                    for (const int c : common) {
                        if (std::find(channelsPerNode[i].begin(), channelsPerNode[i].end(), c)
                            != channelsPerNode[i].end()) {
                            next.push_back(c);
                        }
                    }
                    common = std::move(next);
                }

                result.hasSelection = true;
                result.writable = true;
                result.hasUvChannel = true;
                result.hasModifiers = false;
                result.merged = true;
                result.parts = merged.parts;
                result.channels = common;
                result.nodeHandle = keys.empty() ? 0 : keys[0];
                result.mesh = std::make_shared<muv::Mesh>(std::move(merged.mesh));
                // P2-10：把各对象局部标记按分片偏移合并为合并网格坐标系的单一标记串。
                const muv::PersistedUvMarkers mergedMarkers = muv::mergeMarkersFromParts(nodeMarkers, merged.parts);
                if (!mergedMarkers.empty()) {
                    result.uvMarkers = muv::encodeUvMarkers(mergedMarkers);
                }

                // 同一批对象（顺序一致）重新同步时保留面板相机与选区；对象增删则视作换模型。
                const bool sameParts = hasCachedNode_ && cachedMerged_ && cachedPartKeys_ == keys;
                result.nodeUnchanged = sameParts;
                cachedMerged_ = true;
                cachedPartKeys_ = keys;
                hasCachedNode_ = true;
                cachedNodeHandle_ = static_cast<std::uintptr_t>(result.nodeHandle);
                cachedMesh_ = result.mesh;
                cachedTopo_.clear();
                cachedTopo_.build(*cachedMesh_);
                hasPushedSub_ = false;
                pushedUvSub_ = muv::SubSelection{};

                QStringList shown = names;
                if (shown.size() > 4) {
                    shown = shown.mid(0, 4);
                    shown << QString::fromUtf8("…");
                }
                result.label = QString::fromUtf8("多物体合并 · %1 个对象（%2）")
                                   .arg(selCount)
                                   .arg(shown.join(QString::fromUtf8("、")));

                const muv::MeshSanity sanity = muv::inspectMesh(*result.mesh);
                result.nonManifold = sanity.hasNonManifold();
                result.nonManifoldEdges = sanity.nonManifoldEdges;
                result.nonManifoldUvEdges = sanity.nonManifoldUvEdges;

                QStringList notices;
                notices << QString::fromUtf8("多物体合并编辑：%1 个对象同时编辑与撤销（3D 高亮 / 切线按对象分别显示；3D 子对象选择同步仅单选对象时提供）")
                               .arg(selCount);
                if (sanity.hasNonManifold()) {
                    notices << QString::fromUtf8("非流形几何（>2 面共享边：3D %1 条 / UV %2 条）：已启用保护，展平仅按独立面分 chart")
                                   .arg(static_cast<qulonglong>(sanity.nonManifoldEdges))
                                   .arg(static_cast<qulonglong>(sanity.nonManifoldUvEdges));
                }
                if (sanity.hasInvalid()) {
                    notices << QString::fromUtf8("几何含异常数据（越界角 %1 / 非有限角 %2）：异常面已跳过")
                                   .arg(static_cast<qulonglong>(sanity.invalidCorners + sanity.invalidFaces))
                                   .arg(static_cast<qulonglong>(sanity.nonFiniteCorners));
                }
                result.notice = notices.join(QString::fromUtf8("；"));
                return result;
            }
        }
        // 条件不满足：回退为单对象（第一个）显示；cachedMerged_ 保留到单对象路径判断 nodeUnchanged 后再清除，
        // 避免“上轮合并、本轮回退单对象”被误判为同一模型而沿用合并选区。
    }

    const QString nodeName = QString::fromWCharArray(node->GetName());
    result.label = nodeName;

    // UV 通道列表（仅基对象为 Editable Poly / Editable Mesh 时可用；带修改器 / 参数化对象只有当前通道）。
    {
        std::vector<int> channels;
        std::wstring chReason;
        if (muvmax::listNodeUvChannels(node, channels, &chReason)) {
            result.channels = std::move(channels);
        }
    }

    muvmax::ReadMeshResult read;
    std::wstring reason;
    if (!muvmax::readNodeMesh(node, ip->GetTime(), mapChannel_, read, &reason)) {
        hasCachedNode_ = false;
        cachedMesh_.reset();
        cachedTopo_.clear();
        cachedMerged_ = false;
        cachedPartKeys_.clear();
        hasPushedSub_ = false;
        pushedUvSub_ = muv::SubSelection{};
        result.notice = reason.empty() ? QString::fromUtf8("无法读取该对象的 UV") : QString::fromStdWString(reason);
        return result;
    }

    result.hasSelection = true;
    result.writable = read.writable;
    result.hasUvChannel = read.hasUvChannel;
    result.hasModifiers = read.hasModifiers;
    result.mesh = std::make_shared<muv::Mesh>(std::move(read.mesh));
    result.nodeHandle = static_cast<std::uint64_t>(Animatable::GetHandleByAnim(node));
    // P2-12：读取节点上持久化的 seam / 钉住标记（仅单对象模式；多物体合并模式不读写）。
    result.uvMarkers = muvmax::readNodeUvMarkers(node);

    // Phase 6：非流形 / 异常几何体保护提示（只统计不改网格；面板可继续查看并按保护规则编辑）。
    const muv::MeshSanity sanity = muv::inspectMesh(*result.mesh);
    result.nonManifold = sanity.hasNonManifold();
    result.nonManifoldEdges = sanity.nonManifoldEdges;
    result.nonManifoldUvEdges = sanity.nonManifoldUvEdges;

    // Phase 4：缓存节点 / 网格 / 拓扑，供仅子对象选择变化时轻量同步；并读取当前 3D 子对象选择。
    const std::uintptr_t nodeHandle = static_cast<std::uintptr_t>(Animatable::GetHandleByAnim(node));
    result.nodeUnchanged = hasCachedNode_ && !cachedMerged_ && cachedNodeHandle_ == nodeHandle;
    if (!result.nodeUnchanged) {
        hasPushedSub_ = false;
        pushedUvSub_ = muv::SubSelection{};
    }
    cachedNodeHandle_ = nodeHandle;
    hasCachedNode_ = true;
    cachedMerged_ = false;
    cachedPartKeys_.clear();
    cachedMesh_ = result.mesh;
    cachedTopo_.clear();
    cachedTopo_.build(*cachedMesh_);
    {
        muv::SubSelection sub;
        std::wstring subReason;
        if (muvmax::readSubObjectAsUv(node, *cachedMesh_, cachedTopo_, sub, &subReason) && sub.valid) {
            if (!(hasPushedSub_ && sameSubSelection(sub, pushedUvSub_))) {
                // 3D 选区与面板写回不同：视为用户侧改动，清除回声标记并映射回面板
                hasPushedSub_ = false;
                result.hasSubSelection = true;
                result.subSelection = std::move(sub);
            }
        }
    }

    QString typeName;
    if (read.fromPoly) {
        typeName = QString::fromUtf8("Editable Poly");
    } else if (read.fromTri) {
        typeName = read.converted ? QString::fromUtf8("三角化预览") : QString::fromUtf8("Editable Mesh");
    } else {
        typeName = QString::fromUtf8("网格");
    }
    result.label = QString::fromUtf8("%1 · %2%3")
                       .arg(nodeName)
                       .arg(typeName)
                       .arg(read.writable ? QString() : QString::fromUtf8(" · 只读"));

    QStringList notices;
    if (selCount > 1) {
        notices << QString::fromUtf8("多选（%1 个）：仅显示并编辑第一个对象（%2），其他对象保持不变")
                       .arg(selCount)
                       .arg(nodeName);
    }
    if (sanity.hasNonManifold()) {
        notices << QString::fromUtf8("非流形几何（>2 面共享边：3D %1 条 / UV %2 条）：已启用保护，展平仅按独立面分 chart")
                       .arg(static_cast<qulonglong>(sanity.nonManifoldEdges))
                       .arg(static_cast<qulonglong>(sanity.nonManifoldUvEdges));
    }
    if (sanity.hasInvalid()) {
        notices << QString::fromUtf8("几何含异常数据（越界角 %1 / 非有限角 %2）：异常面已跳过")
                       .arg(static_cast<qulonglong>(sanity.invalidCorners + sanity.invalidFaces))
                       .arg(static_cast<qulonglong>(sanity.nonFiniteCorners));
    }
    if (!read.writable) {
        if (read.hasModifiers) {
            notices << QString::fromUtf8("带修改器：只读求值预览（写回前需塌陷或移除修改器）");
        } else if (read.converted) {
            notices << QString::fromUtf8("参数化几何体：只读三角化预览（转换为 Editable Poly / Editable Mesh 后可写回）");
        } else {
            notices << QString::fromUtf8("只读预览");
        }
    }
    if (!read.hasUvChannel) {
        notices << QString::fromUtf8("未找到 Map Channel %1，UV 以 (0,0) 占位").arg(mapChannel_);
    }
    result.notice = notices.join(QString::fromUtf8("；"));
    return result;
}

std::uint64_t SceneSync::nowMs()
{
    using namespace std::chrono;
    return static_cast<std::uint64_t>(
        duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count());
}
