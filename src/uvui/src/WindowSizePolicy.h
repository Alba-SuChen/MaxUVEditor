#pragma once

#include <algorithm>
#include <cmath>

namespace muvui {

constexpr int kDefaultWindowHeight = 780;
constexpr int kDefaultWindowWidth = 1104; // 1.415:1 (1104x780)
constexpr int kMinWindowWidth = 420;
constexpr int kMinWindowHeight = 420;
constexpr int kWindowSizeVersion = 2;

struct WindowSizeResult {
    int width = kDefaultWindowWidth;
    int height = kDefaultWindowHeight;
    bool usedSavedSize = false;
    bool clampedToScreen = false;
};

/// 计算浮窗初始尺寸：
/// - 若存在版本匹配且 >= 420x420 的已保存尺寸，优先恢复并在必要时按屏幕可用区域钳制；
/// - 否则使用 1.415:1 默认尺寸（保持原默认高度 780 不变，宽度 = 1104），
///   若超出可用工作区（减去 margin）则等比钳制并严格维持 1104:780 宽高比。
inline WindowSizeResult resolveWindowSize(int savedVersion,
                                          int savedWidth,
                                          int savedHeight,
                                          int availWidth,
                                          int availHeight,
                                          int margin = 40)
{
    WindowSizeResult res;
    const int maxW = (availWidth > 0) ? std::max(kMinWindowWidth, availWidth - margin) : kDefaultWindowWidth;
    const int maxH = (availHeight > 0) ? std::max(kMinWindowHeight, availHeight - margin) : kDefaultWindowHeight;

    if (savedVersion >= kWindowSizeVersion && savedWidth >= kMinWindowWidth && savedHeight >= kMinWindowHeight) {
        res.usedSavedSize = true;
        res.width = std::min(savedWidth, maxW);
        res.height = std::min(savedHeight, maxH);
        res.clampedToScreen = (res.width != savedWidth || res.height != savedHeight);
        return res;
    }

    constexpr double kAspect = static_cast<double>(kDefaultWindowWidth) / static_cast<double>(kDefaultWindowHeight);
    int h = kDefaultWindowHeight;
    int w = kDefaultWindowWidth;
    if (availWidth > 0 && availHeight > 0 && (w > maxW || h > maxH)) {
        res.clampedToScreen = true;
        h = std::min(maxH, static_cast<int>(std::lround(static_cast<double>(maxW) / kAspect)));
        h = std::max(kMinWindowHeight, h);
        w = static_cast<int>(std::lround(static_cast<double>(h) * kAspect));
        if (w > maxW) {
            w = maxW;
            h = std::max(kMinWindowHeight, static_cast<int>(std::lround(static_cast<double>(w) / kAspect)));
        }
    }
    res.width = w;
    res.height = h;
    return res;
}

} // namespace muvui
