#pragma once

#include <Windows.h>
#include <max.h>
#include <ISceneEventManager.h>

#include <QObject>
#include <QString>
#include <QTimer>

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "muv/DirtyFlags.h"
#include "muv/Mesh.h"
#include "muv/MultiMesh.h"
#include "muv/Selection.h"
#include "muv/SubObjectMap.h"
#include "muv/Topology.h"

/// 一次场景同步的结果：选中的对象、只读/可写状态、UV 网格与状态提示。
struct SyncResult {
    bool hasSelection = false;
    bool writable = false;
    bool hasUvChannel = false;
    bool hasModifiers = false;
    std::shared_ptr<muv::Mesh> mesh;
    QString label;
    QString notice;
    std::vector<int> channels; ///< 当前对象启用且有数据的 UV 通道列表（1 起）
    int activeChannel = 1;     ///< 本次读取使用的映射通道
    muv::DirtyFlag dirty = muv::DirtyFlag::None;

    std::uint64_t nodeHandle = 0; ///< 本次读取 / 当前面板显示对应的节点动画句柄（写回目标校验）
    /// P2-12：节点用户属性中持久化的 seam / 钉住标记串（空 = 无）；换对象时由面板恢复到视口。
    std::string uvMarkers;
    int selectedCount = 0;        ///< 当前选中节点数（多选保护提示）
    bool nonManifold = false;     ///< 非流形几何体保护提示（3D / UV 边被 >2 面共享）
    std::size_t nonManifoldEdges = 0;
    std::size_t nonManifoldUvEdges = 0;

    // ---- Phase 4：3D 子对象选择 ↔ UV 选区双向同步 ----
    bool subOnly = false;         ///< 本次仅 3D 子对象选择变化（mesh 为空，面板只更新选区）
    bool nodeUnchanged = false;   ///< 全量读取时节点与上次相同（面板保留相机与选区）
    bool hasSubSelection = false; ///< subSelection 有效（Editable Poly / Editable Mesh 子对象层级）
    muv::SubSelection subSelection;

    // ---- Phase 6 批次 31：多物体同时编辑 ----
    bool merged = false;              ///< 多选中且全部可直接编辑：mesh 为所选对象按顺序合并的网格
    std::vector<muv::MeshPart> parts; ///< merged 时的对象分片（nodeKey = 节点动画句柄；与选中对象顺序一致）
};

/// 场景同步器：监听 3ds Max 节点事件，用 DebounceGate 做防抖合并后，
/// 重新读取当前选中对象的 UV 并通过 sink 推送给 UV 面板。
class SceneSync : public QObject, public INodeEventCallback {
    Q_OBJECT

public:
    using Sink = std::function<void(const SyncResult&)>;
    using TickHandler = std::function<void()>;

    explicit SceneSync(QObject* parent = nullptr);
    ~SceneSync() override;

    /// 向 ISceneEventManager 注册节点事件回调并启动防抖轮询。
    bool start();
    void stop();
    bool isActive() const { return registered_; }

    void setSink(Sink sink) { sink_ = std::move(sink); }
    /// 20ms 轮询心跳回调（供 3D 切线覆盖层驱动防抖重建，避免自建 QTimer 在 Max Qt 初始化前失效）。
    void setTickHandler(TickHandler handler) { tick_ = std::move(handler); }
    void setMapChannel(int channel) { mapChannel_ = channel; }
    int mapChannel() const { return mapChannel_; }

    /// 确保 20ms 轮询定时器已启动（Qt 事件循环就绪后调用）。
    void ensurePolling();

    /// 标记脏并重置防抖计时；写操作屏蔽期间会暂存到写操作结束再计时。
    void markDirty(muv::DirtyFlag flag);
    /// 立即同步当前选中节点（忽略防抖），用于菜单动作 / 窗口首次显示。
    void flushNow();

    /// 写回对象期间屏蔽事件引起的重复同步（可嵌套，与 endExclusive 成对调用）。
    /// discardPending=true 时，在最外层退出期间丢弃本次屏蔽期间由自身写回触发的回声脏标记。
    void beginExclusive();
    void endExclusive(bool discardPending = false);

    /// 记录面板刚写回 3D 的子对象选择（规范化 3D 选区）；之后读到的 3D 选区与之一致时
    /// 视为写回回声，不再反向映射回面板（否则同一 3D 顶点 / 边的全部 UV 副本都会被选中）。
    void notePushedSubSelection(const muv::Mesh& mesh, const muv::UvTopology& topo,
                                const muv::SubObjectSelection& sub3d);
    void clearPushedSubSelection();

    /// 供撤销对象在 Restore / Redo 后请求当前活动同步器刷新。
    static void requestGlobalRefresh();

    // ---- INodeEventCallback ----
    void SelectionChanged(NodeKeyTab& nodes) override;
    void TopologyChanged(NodeKeyTab& nodes) override;
    void SubobjectSelectionChanged(NodeKeyTab& nodes) override;
    void Deleted(NodeKeyTab& nodes) override;
    // 模型 / 变换编辑跟随：节点几何、拓扑、映射通道、修改器结构与移动旋转缩放
    // 都会改变 3D 覆盖层数据或切线节点变换，需标记 Topology 触发全量刷新。
    void ModelStructured(NodeKeyTab& nodes) override;
    void GeometryChanged(NodeKeyTab& nodes) override;
    void MappingChanged(NodeKeyTab& nodes) override;
    void ModelOtherEvent(NodeKeyTab& nodes) override;
    void ControllerOtherEvent(NodeKeyTab& nodes) override;

private slots:
    void onPoll();

private:
    void doFlush(muv::DirtyFlag flags);
    SyncResult readSelection(muv::DirtyFlag flags);
    /// 仅子对象选择变化时走轻量路径：不重读网格，用缓存的网格 / 拓扑映射 3D 选区。
    bool trySubObjectOnly(muv::DirtyFlag flags);
    static std::uint64_t nowMs();

    SceneEventNamespace::CallbackKey callbackKey_ = 0;
    bool registered_ = false;
    int mapChannel_ = 1;
    muv::DebounceGate gate_{120};
    QTimer pollTimer_;
    Sink sink_;
    TickHandler tick_;
    muv::ExclusiveSyncState exclusiveState_;

    // Phase 4：最近一次全量同步的节点与网格快照（子对象选择轻量同步 / 保持视图用）
    bool hasCachedNode_ = false;
    std::uintptr_t cachedNodeHandle_ = 0;
    std::shared_ptr<muv::Mesh> cachedMesh_;
    muv::UvTopology cachedTopo_;
    // 批次 31：最近一次全量同步是否为多物体合并，以及分片节点键顺序（判断同一批对象以便保留视图）
    bool cachedMerged_ = false;
    std::vector<std::uint64_t> cachedPartKeys_;
    // 面板最近一次写回 3D 的子对象选择（回声抑制）；3D 选区被用户改变后自动失效
    bool hasPushedSub_ = false;
    muv::SubSelection pushedUvSub_; ///< 刚写回的 3D 选区反向展开后的 UV 选区（回声判定基准）
};
