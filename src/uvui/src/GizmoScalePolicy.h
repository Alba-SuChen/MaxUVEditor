#pragma once

#include <algorithm>
#include <cmath>

namespace muvui {

constexpr float kMinGizmoScale = 0.5f;
constexpr float kMaxGizmoScale = 2.5f;
constexpr float kDefaultGizmoScale = 1.0f;
constexpr float kGizmoScaleStep = 0.25f;

inline float clampGizmoScale(float scale)
{
    if (!std::isfinite(scale)) {
        return kDefaultGizmoScale;
    }
    return std::clamp(scale, kMinGizmoScale, kMaxGizmoScale);
}

inline float stepGizmoScale(float current, int direction)
{
    const float clamped = clampGizmoScale(current);
    if (direction == 0) {
        return clamped;
    }
    const float step = direction > 0 ? kGizmoScaleStep : -kGizmoScaleStep;
    return clampGizmoScale(std::round((clamped + step) * 100.0f) / 100.0f);
}

/// 匹配 +/- 调轴长快捷键：
/// - 焦点在 QLineEdit / QAbstractSpinBox（textEditing=true）时不抢占；
/// - 忽略 Ctrl / Alt / Meta 组合键；
/// - 兼容主键盘 '=' / '+' (Shift+=) / '-' 与小键盘 KeypadModifier 的 '+' / '-'。
/// 返回 +1（放大）、-1（缩小）或 0（不处理）。
inline int matchGizmoScaleKey(int qtKey, unsigned int qtModifiers, bool textEditing)
{
    if (textEditing) {
        return 0;
    }
    // Qt::ControlModifier = 0x04000000, Qt::AltModifier = 0x08000000, Qt::MetaModifier = 0x10000000
    constexpr unsigned int kForbiddenMods = 0x04000000u | 0x08000000u | 0x10000000u;
    if ((qtModifiers & kForbiddenMods) != 0) {
        return 0;
    }
    // Qt::Key_Plus = 0x2b, Qt::Key_Equal = 0x3d, Qt::Key_Minus = 0x2d, Qt::Key_Underscore = 0x5f
    if (qtKey == 0x2b || qtKey == 0x3d) {
        return 1;
    }
    if (qtKey == 0x2d || qtKey == 0x5f) {
        return -1;
    }
    return 0;
}

} // namespace muvui
