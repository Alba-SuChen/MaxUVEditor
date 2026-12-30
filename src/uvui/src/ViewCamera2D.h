#pragma once

#include "muv/Types.h"

namespace muv {

/// UV 视口 2D 相机：以 UV 空间某点为中心，按“逻辑像素 / UV 单位”的缩放显示。
/// 不依赖 Qt，可脱离 GUI 做单元测试；Y 轴方向为 UV 的 V 向上、屏幕 Y 向下。
class ViewCamera2D {
public:
    static constexpr float kMinScale = 1e-4f;
    static constexpr float kMaxScale = 1e8f;

    Vec2 worldToScreen(const Vec2& world, float vpW, float vpH) const;
    Vec2 screenToWorld(const Vec2& screen, float vpW, float vpH) const;

    /// 按鼠标拖拽的像素位移平移视图（内容跟随鼠标方向移动）。
    void panByPixels(const Vec2& deltaPx);

    /// 以屏幕某点为锚点缩放（滚轮缩放时保持光标下的 UV 点不动）。
    void zoomAtScreen(const Vec2& screenPos, float factor, float vpW, float vpH);

    /// 让 worldRect 居中并完整显示在视口内（四周保留 marginPx 像素边距）。
    void frameRect(const Rect2& worldRect, float vpW, float vpH, float marginPx = 32.0f);

    void reset();

    float pixelsPerUnit() const { return scale_; }
    void setPixelsPerUnit(float s);
    Vec2 center() const { return center_; }
    void setCenter(const Vec2& c) { center_ = c; }

private:
    Vec2 center_{0.5f, 0.5f};
    float scale_ = 480.0f; ///< 逻辑像素 / UV 单位
};

} // namespace muv
