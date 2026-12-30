// 3ds Max 3D 视口覆盖层：注册 RedrawViewsCallback，在视口重绘完成后用 GraphicsWindow
// 绘制 UV 选中高亮（点 / 边 / 面）；UV 切线由 SeamSplineOverlay 走硬件深度缓冲绘制。
//
// 设计要点（对齐参考实现 gw_highlight.ms）：
// - 只做绘制，不改场景、不碰子对象层级、不写撤销栈，因此不会抢焦点、不会污染场景；
// - 严禁在回调内调用 gw->updateScreen()（Nitrous DX11 SwapChain 重入会崩溃），
//   只标记更新区域交由主管线合成；
// - 数据在物体空间，绘制时套用节点当前的对象变换矩阵，节点移动 / 旋转后覆盖层自动跟随。
#pragma once

#include <max.h>
#include <GraphicsWindow.h>

#include <cstdint>
#include <functional>
#include <utility>
#include <vector>

#include "muv/Overlay3D.h"

namespace muvmax {

class ViewportOverlay : public RedrawViewsCallback {
public:
    ViewportOverlay() = default;
    ~ViewportOverlay() override { uninstall(); }

    ViewportOverlay(const ViewportOverlay&) = delete;
    ViewportOverlay& operator=(const ViewportOverlay&) = delete;

    /// 向 Interface 注册 / 注销视口重绘回调。
    bool install();
    void uninstall();
    bool installed() const { return installed_; }

    /// RedrawViewsCallback：视口重绘完成后被调用（主线程）。
    void proc(Interface* ip) override;

    /// 一条覆盖层绘制项：目标节点 + 该对象物体空间的覆盖层几何数据。
    /// 单对象时只有 1 项；批次 32 起多物体合并模式为每个对象各建 1 项（坐标各自位于对象空间）。
    struct Entry {
        ULONG nodeHandle = 0;
        muv::Overlay3DData data;
    };

    /// 覆盖层几何数据（物体空间）；节点被删除后绘制自动跳过。
    void setEntries(std::vector<Entry> entries) { entries_ = std::move(entries); }
    const std::vector<Entry>& entries() const { return entries_; }

    /// 覆盖层所属节点（首项句柄；无数据时为 0）。
    ULONG node() const { return entries_.empty() ? 0 : entries_.front().nodeHandle; }

    void clear();

    /// 请求 3ds Max 重绘视口（让覆盖层反映最新数据）。
    void requestRedraw();

    /// 重绘兜底：视口重绘时每 ~200ms 调用一次（供插件比对节点几何签名，
    /// 捕获事件监听未覆盖的编辑并触发防抖刷新）。
    void setFollowCheck(std::function<void()> fn) { followCheck_ = std::move(fn); }

private:
    void drawTo(ViewExp& view, const muv::Overlay3DData& data, const Matrix3& objectTm);

    bool installed_ = false;
    std::vector<Entry> entries_;
    std::function<void()> followCheck_;
    std::int64_t lastFollowMs_ = 0;
};

} // namespace muvmax
