#include "ViewCamera2D.h"

#include <algorithm>

namespace muv {

namespace {
float clampScale(float s)
{
    return std::max(ViewCamera2D::kMinScale, std::min(ViewCamera2D::kMaxScale, s));
}
} // namespace

Vec2 ViewCamera2D::worldToScreen(const Vec2& world, float vpW, float vpH) const
{
    const float sx = vpW * 0.5f + (world.u - center_.u) * scale_;
    const float sy = vpH * 0.5f - (world.v - center_.v) * scale_;
    return Vec2{sx, sy};
}

Vec2 ViewCamera2D::screenToWorld(const Vec2& screen, float vpW, float vpH) const
{
    const float u = center_.u + (screen.u - vpW * 0.5f) / scale_;
    const float v = center_.v - (screen.v - vpH * 0.5f) / scale_;
    return Vec2{u, v};
}

void ViewCamera2D::panByPixels(const Vec2& deltaPx)
{
    center_.u -= deltaPx.u / scale_;
    center_.v += deltaPx.v / scale_;
}

void ViewCamera2D::zoomAtScreen(const Vec2& screenPos, float factor, float vpW, float vpH)
{
    if (!(factor > 0.0f)) {
        return;
    }
    const Vec2 anchorWorld = screenToWorld(screenPos, vpW, vpH);
    scale_ = clampScale(scale_ * factor);
    center_.u = anchorWorld.u - (screenPos.u - vpW * 0.5f) / scale_;
    center_.v = anchorWorld.v + (screenPos.v - vpH * 0.5f) / scale_;
}

void ViewCamera2D::frameRect(const Rect2& worldRect, float vpW, float vpH, float marginPx)
{
    if (worldRect.empty() || vpW <= 4.0f || vpH <= 4.0f) {
        reset();
        return;
    }
    const float availW = std::max(vpW - 2.0f * marginPx, 16.0f);
    const float availH = std::max(vpH - 2.0f * marginPx, 16.0f);
    const float w = std::max(worldRect.width(), 1e-4f);
    const float h = std::max(worldRect.height(), 1e-4f);
    scale_ = clampScale(std::min(availW / w, availH / h));
    center_ = worldRect.center();
}

void ViewCamera2D::reset()
{
    center_ = Vec2{0.5f, 0.5f};
    scale_ = 480.0f;
}

void ViewCamera2D::setPixelsPerUnit(float s)
{
    scale_ = clampScale(s);
}

} // namespace muv
