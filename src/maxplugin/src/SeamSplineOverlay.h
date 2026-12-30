// 3D 模型表面 UV 切线覆盖层：冻结的 SplineShape 节点，走 3ds Max 硬件深度缓冲，
// 因此背面的切线会被模型正确遮挡（不像 GraphicsWindow 覆盖层那样穿透显示）。
//
// 设计要点（对齐参考实现 gw_highlight.ms 的 MaxMayaUV_BuildSeamSplineFile）：
// - 节点名固定前缀、冻结、不可拾取、不渲染、不参与 Zoom Extents、不进撤销栈（theHold.Suspend）；
// - 文件保存 / 打开 / 场景重置 / 新建前自动清理，避免临时样条线被写入用户的 .max 文件；
// - 重建做 120ms 防抖，由 SceneSync 的 20ms 轮询心跳（tick）驱动，避开自建 QTimer
//   在 3ds Max Qt 事件循环初始化前失效的问题；
// - 尚无节点时避开 theHold.Holding() / IsCreatingObject() 事务期新建；拖拽（hold 活动）
//   期间若已有节点，则在 HoldSuspend 下原地重建样条，使切线跟随拖拽实时更新；
// - 内容签名去重：UV 选区变化但切线未变时不重建，避免 SceneSync 回环。
// - 批次 32：支持多目标（多物体合并模式下每个对象各自 1 个冻结样条节点，按各自对象变换矩阵绘制）。
#pragma once

#include <max.h>

#include <chrono>
#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

#include <QTimer>

#include "muv/Overlay3D.h"

namespace muvmax {

/// 单个切线覆盖层目标的输入（多物体合并模式每对象一个）。
struct SeamOverlayPart {
    std::uint64_t key = 0; ///< 目标标识（Max 侧为节点动画句柄；0 保留给单对象重载）
    std::vector<std::pair<muv::Vec3, muv::Vec3>> seamSegments;
    Matrix3 tm = Matrix3(1); ///< 对象变换矩阵（样条节点 TM，物体空间切线随对象移动自动跟随）
};

class SeamSplineOverlay {
public:
    SeamSplineOverlay() = default;
    ~SeamSplineOverlay();

    SeamSplineOverlay(const SeamSplineOverlay&) = delete;
    SeamSplineOverlay& operator=(const SeamSplineOverlay&) = delete;

    /// 注册通知回调（文件保存/打开/系统重置/新建时清理）。
    bool install();
    void uninstall();
    bool installed() const { return installed_; }

    /// 场景变更静默窗口（由插件注入 SceneSync::beginExclusive / endExclusive）。
    void setSceneGuard(std::function<void()> before, std::function<void()> after);

    /// 设置切线样条线颜色（现有节点立即改色；后续重建沿用新颜色）。
    void setColor(COLORREF color);

    /// 请求按当前切线数据重建冻结样条线（防抖，内容不变则跳过）。
    /// 多目标：每个目标按 key 维护各自的节点句柄；已移除目标的旧节点在重建时删除。
    /// 返回 true 表示已排程或保持不变；false 表示无切线且已清理。
    bool requestRebuild(const std::vector<SeamOverlayPart>& parts);

    /// 单对象便捷重载。
    bool requestRebuild(const muv::Overlay3DData& seamData, const Matrix3& objectTm);

    /// 由 SceneSync 轮询 / ViewportOverlay 重绘回调调用：到时且 Max 空闲时重建或延迟重试。
    void tick();

    /// 立即清空切线样条线（不进撤销栈）。
    void clear();

    bool hasOverlay() const;

private:
    struct Target {
        std::uint64_t key = 0;
        std::vector<std::vector<muv::Vec3>> chains;
        Matrix3 tm = Matrix3(1);
        std::uint64_t signature = 0;
        ULONG nodeHandle = 0;
    };

    static std::int64_t nowMs();
    void ensureTimer();
    void onTimer();
    void rebuildNow();
    void clearAllNamed(bool forceForSave = false);
    void armTimer(int delayMs);
    static void notifyProc(void* param, NotifyInfo* info);

    std::function<void()> beforeSceneEdit_;
    std::function<void()> afterSceneEdit_;
    std::vector<Target> targets_;      ///< 期望的切线目标（含已建节点句柄；清理后保留 chains 供保存后恢复）
    std::vector<ULONG> pendingDelete_; ///< 已移除目标待删除的旧节点句柄
    COLORREF color_ = RGB(40, 245, 95); ///< 切线颜色（偏好 seam_color，默认参考绿色）
    std::int64_t dueMs_ = 0;
    QTimer* timer_ = nullptr; ///< 首次 requestRebuild 时惰性创建（此时 Qt 事件循环已就绪）
    bool installed_ = false;
    bool pending_ = false;
    bool cleanupPending_ = false; ///< 仅需清理临时节点（事务期延后删除）
};

} // namespace muvmax
