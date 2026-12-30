#include "ViewportOverlay.h"

#include <GetCOREInterface.h>
#include <IViewPanel.h>
#include <IViewPanelManager.h>

#include <algorithm>
#include <chrono>
#include <utility>
#include <vector>

namespace muvmax {

namespace {

/// 重绘兜底的模型签名比对间隔；批次 27 由 200ms 收紧到 120ms，事件遗漏时更快补齐。
constexpr std::int64_t kFollowCheckIntervalMs = 120;

std::int64_t steadyMs()
{
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}

// 颜色（对齐参考实现）：线 255,110,30 / 填充 255,65,25 / 面边框 255,215,70。
// UV 切线改由冻结 SplineShape 走硬件深度缓冲（SeamSplineOverlay），不在这里穿透绘制。
constexpr float kLineR = 1.0f, kLineG = 0.431f, kLineB = 0.118f;
constexpr float kFillR = 1.0f, kFillG = 0.255f, kFillB = 0.098f;
constexpr float kBorderR = 1.0f, kBorderG = 0.843f, kBorderB = 0.275f;

using SegmentList = std::vector<std::pair<muv::Vec3, muv::Vec3>>;

/// 遍历当前视图面板的全部视口；按 ViewID 去重（越界索引会回退到首个视口）。
template <typename Fn>
void forEachViewport(Interface* ip, Fn&& fn)
{
    std::vector<int> seen;
    auto visit = [&seen, &fn](ViewExp& view) {
        if (!view.IsAlive()) {
            return;
        }
        const int id = view.GetViewID();
        if (std::find(seen.begin(), seen.end(), id) != seen.end()) {
            return;
        }
        seen.push_back(id);
        fn(view);
    };

    if (IViewPanelManager* manager = GetViewPanelManager()) {
        if (IViewPanel* panel = manager->GetActiveViewPanel()) {
            for (int i = 0; i < 4; ++i) {
                visit(panel->GetViewExpByIndex(i));
            }
        }
    }
    if (seen.empty() && ip) {
        visit(ip->GetActiveViewExp());
    }
}

void drawSegments(GraphicsWindow* gw, const SegmentList& segments)
{
    if (segments.empty()) {
        return;
    }
    gw->startSegments();
    for (const auto& seg : segments) {
        Point3 pts[3];
        pts[0] = Point3(seg.first.x, seg.first.y, seg.first.z);
        pts[1] = Point3(seg.second.x, seg.second.y, seg.second.z);
        pts[2] = pts[1]; // 裁剪器要求数组比点数多一个元素
        gw->segment(pts, 1);
    }
    gw->endSegments();
}

} // namespace

bool ViewportOverlay::install()
{
    if (installed_) {
        return true;
    }
    Interface* ip = GetCOREInterface();
    if (!ip) {
        return false;
    }
    ip->RegisterRedrawViewsCallback(this);
    installed_ = true;
    return true;
}

void ViewportOverlay::uninstall()
{
    if (!installed_) {
        return;
    }
    if (Interface* ip = GetCOREInterface()) {
        ip->UnRegisterRedrawViewsCallback(this);
    }
    installed_ = false;
}

void ViewportOverlay::clear()
{
    bool had = false;
    for (const Entry& e : entries_) {
        if (!e.data.empty()) {
            had = true;
            break;
        }
    }
    entries_.clear();
    if (had) {
        requestRedraw();
    }
}

void ViewportOverlay::requestRedraw()
{
    Interface* ip = GetCOREInterface();
    if (ip) {
        ip->RedrawViews(ip->GetTime());
    }
}

void ViewportOverlay::proc(Interface* ip)
{
    if (!installed_ || !ip) {
        return;
    }
    // 重绘兜底：即使覆盖层数据为空（未选中 / 读取失败）也做签名比对。
    if (followCheck_) {
        const std::int64_t now = steadyMs();
        if (now - lastFollowMs_ >= kFollowCheckIntervalMs) {
            lastFollowMs_ = now;
            followCheck_();
        }
    }
    if (entries_.empty()) {
        return;
    }
    // 批次 32：逐个覆盖层目标绘制（单对象 1 项；多物体合并每对象 1 项，各自套用对象变换矩阵）。
    for (const Entry& entry : entries_) {
        if (entry.data.empty()) {
            continue;
        }
        INode* node = ip->GetINodeByHandle(entry.nodeHandle);
        if (!node) {
            continue; // 节点已删除 / 句柄失效：不再绘制
        }
        const Matrix3 objectTm = node->GetObjectTM(ip->GetTime());
        forEachViewport(ip, [this, &entry, &objectTm](ViewExp& view) { drawTo(view, entry.data, objectTm); });
    }
}

void ViewportOverlay::drawTo(ViewExp& view, const muv::Overlay3DData& data, const Matrix3& objectTm)
{
    GraphicsWindow* gw = view.getGW();
    if (!gw) {
        return;
    }
    gw->setTransform(objectTm);

    // UV 切线（3D切线）由 SeamSplineOverlay 的冻结样条线绘制，受模型深度遮挡。

    // 选中面剖面线填充（3D面亮）
    const bool filled = !data.fillSegments.empty();
    if (filled) {
        gw->setColor(LINE_COLOR, kFillR, kFillG, kFillB);
        drawSegments(gw, data.fillSegments);
    }

    // 选中边 / 选中面边界
    if (!data.segments.empty()) {
        if (filled) {
            gw->setColor(LINE_COLOR, kBorderR, kBorderG, kBorderB);
        } else {
            gw->setColor(LINE_COLOR, kLineR, kLineG, kLineB);
        }
        drawSegments(gw, data.segments);
    }

    // 选中顶点标记
    if (!data.markers.empty()) {
        gw->setColor(LINE_COLOR, kLineR, kLineG, kLineB);
        gw->startMarkers();
        for (const muv::Vec3& m : data.markers) {
            Point3 p(m.x, m.y, m.z);
            gw->marker(&p, BIG_BOX_MRKR);
        }
        gw->endMarkers();
    }

    gw->setTransform(Matrix3(1));
    // 只标记更新区域交由 Nitrous 主管线合成；严禁在此调用 updateScreen()（DX11 重入会崩溃）。
    gw->enlargeUpdateRect(nullptr);
}

} // namespace muvmax
