#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "muv/Mesh.h"
#include "muv/Selection.h"

namespace muv {

/// 统一变换框与变换操纵器手柄枚举（纯 C++，无 Qt 依赖，与 UVViewport::GizmoHandle 一一对应）。
enum class TransformBoxHandle : int {
    None = 0,
    Center = 1,
    AxisU = 2,
    AxisV = 3,
    ScaleUniform = 4,
    ScaleU = 5,
    ScaleV = 6,
    Rotate = 7,
    ScaleCornerTL = 8,
    ScaleCornerTR = 9,
    ScaleCornerBR = 10,
    ScaleCornerBL = 11,
    ScaleLeft = 12,
    ScaleRight = 13,
    ScaleTop = 14,
    ScaleBottom = 15,
};

inline bool isTransformBoxScaleHandle(TransformBoxHandle h)
{
    return h == TransformBoxHandle::ScaleCornerTL
           || h == TransformBoxHandle::ScaleCornerTR
           || h == TransformBoxHandle::ScaleCornerBR
           || h == TransformBoxHandle::ScaleCornerBL
           || h == TransformBoxHandle::ScaleLeft
           || h == TransformBoxHandle::ScaleRight
           || h == TransformBoxHandle::ScaleTop
           || h == TransformBoxHandle::ScaleBottom;
}

inline bool isAnyScaleHandle(TransformBoxHandle h)
{
    return h == TransformBoxHandle::ScaleUniform
           || h == TransformBoxHandle::ScaleU
           || h == TransformBoxHandle::ScaleV
           || isTransformBoxScaleHandle(h);
}

struct TransformBoxScreenRect {
    float left = 0.0f;
    float right = 0.0f;
    float top = 0.0f;
    float bottom = 0.0f;
    float cx = 0.0f;
    float cy = 0.0f;
};

struct TransformBoxScaleResult {
    Vec2 anchor{0.0f, 0.0f};
    float fu = 1.0f;
    float fv = 1.0f;
};

inline float segmentDistance2DPolicy(float px, float py, float ax, float ay, float bx, float by)
{
    const float dx = bx - ax;
    const float dy = by - ay;
    const float len2 = dx * dx + dy * dy;
    float t = 0.0f;
    if (len2 > 1e-12f) {
        t = ((px - ax) * dx + (py - ay) * dy) / len2;
        t = std::clamp(t, 0.0f, 1.0f);
    }
    const float qx = ax + dx * t;
    const float qy = ay + dy * t;
    return std::sqrt((px - qx) * (px - qx) + (py - qy) * (py - qy));
}

/// 统一变换框屏幕空间手柄命中测试（优先级：角点/边中点缩放 > 外侧旋转角柄 > 中心/轴箭头 > 中心旋转环）。
inline TransformBoxHandle hitTestUnifiedGizmoScreen(float sx,
                                                    float sy,
                                                    float pivX,
                                                    float pivY,
                                                    const TransformBoxScreenRect* box,
                                                    float gizmoScale,
                                                    float axisLenPx,
                                                    float rotRadiusPx,
                                                    bool showAxes = true)
{
    if (!std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(pivX) || !std::isfinite(pivY)) {
        return TransformBoxHandle::None;
    }
    const float scale = (std::isfinite(gizmoScale) && gizmoScale > 0.0f) ? gizmoScale : 1.0f;
    if (box) {
        auto nearPt = [&](float hx, float hy, float r = 8.5f) {
            const float ox = sx - hx;
            const float oy = sy - hy;
            return (ox * ox + oy * oy) <= r * r;
        };
        if (nearPt(box->left, box->top)) return TransformBoxHandle::ScaleCornerTL;
        if (nearPt(box->right, box->top)) return TransformBoxHandle::ScaleCornerTR;
        if (nearPt(box->right, box->bottom)) return TransformBoxHandle::ScaleCornerBR;
        if (nearPt(box->left, box->bottom)) return TransformBoxHandle::ScaleCornerBL;
        if (nearPt(box->left, 0.5f * (box->top + box->bottom))) return TransformBoxHandle::ScaleLeft;
        if (nearPt(box->right, 0.5f * (box->top + box->bottom))) return TransformBoxHandle::ScaleRight;
        if (nearPt(0.5f * (box->left + box->right), box->top)) return TransformBoxHandle::ScaleTop;
        if (nearPt(0.5f * (box->left + box->right), box->bottom)) return TransformBoxHandle::ScaleBottom;
        const float ear = 12.0f * scale;
        if (nearPt(box->left - ear, box->top - ear)
            || nearPt(box->right + ear, box->top - ear)
            || nearPt(box->right + ear, box->bottom + ear)
            || nearPt(box->left - ear, box->bottom + ear)) {
            return TransformBoxHandle::Rotate;
        }
    }
    if (!showAxes) {
        return TransformBoxHandle::None;
    }
    const float dx = sx - pivX;
    const float dy = sy - pivY;
    if (std::fabs(dx) <= 10.0f && std::fabs(dy) <= 10.0f) {
        return TransformBoxHandle::Center;
    }
    if (segmentDistance2DPolicy(sx, sy, pivX + 8.0f, pivY, pivX + axisLenPx + 14.0f, pivY) <= 6.5f) {
        return TransformBoxHandle::AxisU;
    }
    if (segmentDistance2DPolicy(sx, sy, pivX, pivY - 8.0f, pivX, pivY - axisLenPx - 14.0f) <= 6.5f) {
        return TransformBoxHandle::AxisV;
    }
    const float r = std::sqrt(dx * dx + dy * dy);
    if (std::fabs(r - rotRadiusPx) <= 8.5f) {
        return TransformBoxHandle::Rotate;
    }
    return TransformBoxHandle::None;
}

inline bool isPointInsideTransformBoxScreen(float sx, float sy, const TransformBoxScreenRect& box)
{
    if (!std::isfinite(sx) || !std::isfinite(sy)) {
        return false;
    }
    return sx >= box.left && sx <= box.right && sy >= box.top && sy <= box.bottom;
}

/// 统一变换框综合命中判定（优先缩放/旋转/轴手柄，其次已选 UV 元素或面/孤岛模式变换框内部直拖移动，其余交由框选）。
inline TransformBoxHandle resolveUnifiedDragHandle(TransformBoxHandle explicitGizmoHit,
                                                   bool canDirectUvElement,
                                                   bool insideTransformBox,
                                                   SelMode selMode,
                                                   bool hasMovableSelection)
{
    if (explicitGizmoHit != TransformBoxHandle::None) {
        return explicitGizmoHit;
    }
    if (!hasMovableSelection) {
        return TransformBoxHandle::None;
    }
    if (canDirectUvElement) {
        return TransformBoxHandle::Center;
    }
    if ((selMode == SelMode::Face || selMode == SelMode::Island) && insideTransformBox) {
        return TransformBoxHandle::Center;
    }
    return TransformBoxHandle::None;
}

/// 返回指定缩放手柄对应的固定锚点：
/// - 边中点：对侧边中点（对侧边固定不动）
/// - 角点：对角点（对角固定不动）
/// - 独立缩放操纵器（ScaleUniform / ScaleU / ScaleV）：包围盒中心
inline Vec2 transformBoxScaleAnchor(TransformBoxHandle handle, const Vec2& boxMin, const Vec2& boxMax)
{
    const float cx = 0.5f * (boxMin.u + boxMax.u);
    const float cy = 0.5f * (boxMin.v + boxMax.v);
    switch (handle) {
    case TransformBoxHandle::ScaleLeft: return Vec2{boxMax.u, cy};
    case TransformBoxHandle::ScaleRight: return Vec2{boxMin.u, cy};
    case TransformBoxHandle::ScaleTop: return Vec2{cx, boxMin.v};
    case TransformBoxHandle::ScaleBottom: return Vec2{cx, boxMax.v};
    case TransformBoxHandle::ScaleCornerTL: return Vec2{boxMax.u, boxMin.v};
    case TransformBoxHandle::ScaleCornerTR: return Vec2{boxMin.u, boxMin.v};
    case TransformBoxHandle::ScaleCornerBR: return Vec2{boxMin.u, boxMax.v};
    case TransformBoxHandle::ScaleCornerBL: return Vec2{boxMax.u, boxMax.v};
    default: return Vec2{cx, cy};
    }
}

/// 计算统一变换框 / 缩放操纵器的单向锚定与 Ctrl 等比缩放参数（带零跨度与 NaN 保护）。
inline TransformBoxScaleResult computeTransformBoxScale(TransformBoxHandle handle,
                                                        const Vec2& boxMin,
                                                        const Vec2& boxMax,
                                                        const Vec2& dragStartWorld,
                                                        const Vec2& curWorld,
                                                        float armWorld,
                                                        bool uniformScale,
                                                        bool snap,
                                                        float snapStep = 0.05f,
                                                        float minScale = 0.01f)
{
    TransformBoxScaleResult out;
    if (!std::isfinite(boxMin.u) || !std::isfinite(boxMin.v)
        || !std::isfinite(boxMax.u) || !std::isfinite(boxMax.v)) {
        return out;
    }
    out.anchor = transformBoxScaleAnchor(handle, boxMin, boxMax);
    if (!std::isfinite(dragStartWorld.u) || !std::isfinite(dragStartWorld.v)
        || !std::isfinite(curWorld.u) || !std::isfinite(curWorld.v)) {
        return out;
    }
    const float safeArm = (std::isfinite(armWorld) && armWorld > 1e-6f) ? armWorld : 1e-6f;
    const float safeMin = (std::isfinite(minScale) && minScale > 1e-5f) ? minScale : 0.01f;
    const float safeSnap = (std::isfinite(snapStep) && snapStep > 1e-6f) ? snapStep : 0.05f;
    auto sanitizeFactor = [&](float f) {
        if (!std::isfinite(f)) {
            return 1.0f;
        }
        f = std::max(safeMin, f);
        if (snap) {
            const float floorSnap = std::max(safeMin, safeSnap);
            f = std::max(floorSnap, std::round(f / safeSnap) * safeSnap);
        }
        return f;
    };

    if (handle == TransformBoxHandle::ScaleUniform) {
        const float du = curWorld.u - dragStartWorld.u;
        const float dv = curWorld.v - dragStartWorld.v;
        if (uniformScale) {
            // 独立缩放模式中心手柄按住 Shift：锁定单轴缩放（保持既有行为）
            const bool alongU = std::fabs(du) >= std::fabs(dv);
            const float f = sanitizeFactor(1.0f + (alongU ? du : dv) / safeArm);
            out.fu = alongU ? f : 1.0f;
            out.fv = alongU ? 1.0f : f;
        } else {
            const float f = sanitizeFactor(1.0f + (du + dv) / (2.0f * safeArm));
            out.fu = f;
            out.fv = f;
        }
        return out;
    }

    if (handle == TransformBoxHandle::ScaleCornerTL || handle == TransformBoxHandle::ScaleCornerTR
        || handle == TransformBoxHandle::ScaleCornerBR || handle == TransformBoxHandle::ScaleCornerBL) {
        const float startU = dragStartWorld.u - out.anchor.u;
        const float startV = dragStartWorld.v - out.anchor.v;
        const float curU = curWorld.u - out.anchor.u;
        const float curV = curWorld.v - out.anchor.v;
        float fu = (std::fabs(startU) > 1e-6f)
                       ? (curU / startU)
                       : (1.0f + (curWorld.u - dragStartWorld.u) / safeArm);
        float fv = (std::fabs(startV) > 1e-6f)
                       ? (curV / startV)
                       : (1.0f + (curWorld.v - dragStartWorld.v) / safeArm);
        if (!std::isfinite(fu)) fu = 1.0f;
        if (!std::isfinite(fv)) fv = 1.0f;
        fu = std::max(safeMin, fu);
        fv = std::max(safeMin, fv);
        if (uniformScale) {
            // Ctrl + 左键：以对角点固定不动为前提，按拖动幅度更大的主方向驱动等比缩放
            const float f = (std::fabs(fu - 1.0f) >= std::fabs(fv - 1.0f)) ? fu : fv;
            fu = f;
            fv = f;
        }
        out.fu = sanitizeFactor(fu);
        out.fv = sanitizeFactor(fv);
        return out;
    }

    if (handle == TransformBoxHandle::ScaleLeft || handle == TransformBoxHandle::ScaleRight
        || handle == TransformBoxHandle::ScaleTop || handle == TransformBoxHandle::ScaleBottom
        || handle == TransformBoxHandle::ScaleU || handle == TransformBoxHandle::ScaleV) {
        const bool alongU = (handle == TransformBoxHandle::ScaleU
                             || handle == TransformBoxHandle::ScaleLeft
                             || handle == TransformBoxHandle::ScaleRight);
        const float startArm = alongU ? (dragStartWorld.u - out.anchor.u) : (dragStartWorld.v - out.anchor.v);
        const float curArm = alongU ? (curWorld.u - out.anchor.u) : (curWorld.v - out.anchor.v);
        float f = 1.0f;
        if (std::fabs(startArm) > 1e-6f) {
            f = curArm / startArm;
        } else {
            const float delta = alongU ? (curWorld.u - dragStartWorld.u) : (curWorld.v - dragStartWorld.v);
            f = 1.0f + delta / safeArm;
        }
        f = sanitizeFactor(f);
        if (uniformScale) {
            // Ctrl + 左键：以对侧边固定不动为前提，按当前边方向为主驱动做等比缩放
            out.fu = f;
            out.fv = f;
        } else if (alongU) {
            out.fu = f;
            out.fv = 1.0f;
        } else {
            out.fu = 1.0f;
            out.fv = f;
        }
        return out;
    }

    return out;
}

/// 将缩放结果应用到单个 UV 基准点（非缩放轴或恰好位于锚点上的坐标保持逐位不变，防浮点误差与 NaN）。
inline Vec2 applyTransformBoxScalePoint(const Vec2& basePt,
                                        const TransformBoxScaleResult& s,
                                        float weight = 1.0f)
{
    if (!std::isfinite(basePt.u) || !std::isfinite(basePt.v)) {
        return basePt;
    }
    const float w = std::isfinite(weight) ? weight : 1.0f;
    float nu = basePt.u;
    if (s.fu != 1.0f && basePt.u != s.anchor.u) {
        const float su = 1.0f + (s.fu - 1.0f) * w;
        const float cand = s.anchor.u + (basePt.u - s.anchor.u) * su;
        if (std::isfinite(cand)) {
            nu = cand;
        }
    }
    float nv = basePt.v;
    if (s.fv != 1.0f && basePt.v != s.anchor.v) {
        const float sv = 1.0f + (s.fv - 1.0f) * w;
        const float cand = s.anchor.v + (basePt.v - s.anchor.v) * sv;
        if (std::isfinite(cand)) {
            nv = cand;
        }
    }
    return Vec2{nu, nv};
}

} // namespace muv
