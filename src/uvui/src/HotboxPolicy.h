#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace muv {

/// 右键径向热盒分组（优先级：Alt > Shift > Ctrl > Default）。
enum class HotboxGroup {
    Default = 0,
    Ctrl = 1,
    Shift = 2,
    Alt = 3,
};

struct HotboxItemSpec {
    float angleDeg = 0.0f;
    const char* labelUtf8 = "";
    const char* actionId = "";
    const struct RadialLeafSpec* subItems = nullptr;
    std::size_t subItemCount = 0;

    bool hasSubmenu() const { return subItems != nullptr && subItemCount > 0; }
};

/// 二级径向菜单叶子项（actionId 为空或 enabled == false 时灰显不可误触）。
struct RadialLeafSpec {
    float angleDeg = 0.0f;
    const char* labelUtf8 = "";
    const char* actionId = nullptr;
    bool enabled = true;
    const char* hintUtf8 = nullptr;
};

struct HotboxGroupSpec {
    HotboxGroup group = HotboxGroup::Default;
    const char* titleUtf8 = "";
    std::array<HotboxItemSpec, 8> items{};
};

constexpr double kHotboxCancelRadiusPx = 22.0;
constexpr double kHotboxMaxAngleDiffDeg = 26.0;

inline HotboxGroup resolveHotboxGroup(bool alt, bool shift, bool ctrl)
{
    if (alt) {
        return HotboxGroup::Alt;
    }
    if (shift) {
        return HotboxGroup::Shift;
    }
    if (ctrl) {
        return HotboxGroup::Ctrl;
    }
    return HotboxGroup::Default;
}

namespace detail {

inline const std::array<RadialLeafSpec, 2>& originalSubAlignCenter()
{
    static const std::array<RadialLeafSpec, 2> kItems = {{
        {180.0f, u8"水平对齐", "align_center_u", true, nullptr},
        {90.0f,  u8"垂直对齐", "align_center_v", true, nullptr},
    }};
    return kItems;
}

} // namespace detail

inline const std::array<HotboxGroupSpec, 4>& allHotboxGroups()
{
    static const std::array<HotboxGroupSpec, 4> kGroups = {{
        {
            HotboxGroup::Default,
            u8"右键 · 对齐与摆正",
            {{
                {-90.0f,  u8"上对齐",         "align_max_v",     nullptr, 0},
                {-45.0f,  u8"拉直 UV 边",     "straighten_uvs",  nullptr, 0},
                {0.0f,    u8"右对齐",         "align_max_u",     nullptr, 0},
                {45.0f,   u8"按边摆正 UV 壳", "orient_to_edge",  nullptr, 0},
                {90.0f,   u8"下对齐",         "align_min_v",     nullptr, 0},
                {135.0f,  u8"水平中间对齐",   "align_center_u",  detail::originalSubAlignCenter().data(), detail::originalSubAlignCenter().size()},
                {180.0f,  u8"左对齐",         "align_min_u",     nullptr, 0},
                {-135.0f, u8"拉直 UV 壳",     "straighten_shell", nullptr, 0},
            }},
        },
        {
            HotboxGroup::Ctrl,
            u8"Ctrl+右键 · 选择转换",
            {{
                {-90.0f, u8"转到顶点 [1]", "mode_vertex"},
                {-45.0f, u8"扩大选择 (Grow)", "grow"},
                {0.0f, u8"转到边 [2]", "mode_edge"},
                {45.0f, u8"缩小选择 (Shrink)", "shrink"},
                {90.0f, u8"转到多边形 [3]", "mode_face"},
                {135.0f, u8"选中翻转面", "select_flipped"},
                {180.0f, u8"转到 UV 壳 [4]", "mode_island"},
                {-135.0f, u8"选中边界边", "select_boundary"},
            }},
        },
        {
            HotboxGroup::Shift,
            u8"Shift+右键 · UV 编辑",
            {{
                {-90.0f, u8"自动展开 (Unfold)", "unfold"},
                {-45.0f, u8"优化松弛 (Relax)", "optimize"},
                {0.0f, u8"切开 (Cut)", "cut"},
                {45.0f, u8"移动并缝合", "move_sew"},
                {90.0f, u8"自动打包 (Layout)", "pack"},
                {135.0f, u8"原地缝合 (Sew)", "sew"},
                {180.0f, u8"拉直 UV 壳", "straighten_shell"},
                {-135.0f, u8"一键摆正 (面/壳/线)", "orient_auto"},
            }},
        },
        {
            HotboxGroup::Alt,
            u8"Alt+右键 · 摆正与朝向",
            {{
                {-90.0f, u8"一键摆正 (面/壳/线)", "orient_auto"},
                {-45.0f, u8"水平翻转 (Flip U)", "flip_u"},
                {0.0f, u8"摆正水平 U", "orient_u"},
                {45.0f, u8"顺时针 +90°", "rot90"},
                {90.0f, u8"拉直 UV 壳", "straighten_shell"},
                {135.0f, u8"逆时针 -90°", "rot90_ccw"},
                {180.0f, u8"摆正垂直 V", "orient_v"},
                {-135.0f, u8"拉直 UV 边", "straighten_uvs"},
            }},
        },
    }};
    return kGroups;
}

inline const HotboxGroupSpec& hotboxGroupSpec(HotboxGroup group)
{
    const auto& groups = allHotboxGroups();
    const std::size_t idx = static_cast<std::size_t>(group);
    return groups[idx < groups.size() ? idx : 0];
}

/// 根据光标相对热盒圆心的偏移计算命中的扇区索引；中心取消区或超出角度容差返回 -1。
inline int findHotboxHoveredIndex(double dx, double dy, const HotboxItemSpec* items, std::size_t count)
{
    if (!items || count == 0) {
        return -1;
    }
    const double dist = std::sqrt(dx * dx + dy * dy);
    if (dist < kHotboxCancelRadiusPx) {
        return -1;
    }
    constexpr double kPi = 3.14159265358979323846;
    const double ang = std::atan2(dy, dx) * 180.0 / kPi;
    int best = -1;
    double bestDiff = 1e9;
    for (std::size_t i = 0; i < count; ++i) {
        double d = std::fmod(ang - static_cast<double>(items[i].angleDeg) + 180.0, 360.0);
        if (d < 0.0) {
            d += 360.0;
        }
        const double diff = std::fabs(d - 180.0);
        if (diff < bestDiff) {
            bestDiff = diff;
            best = static_cast<int>(i);
        }
    }
    return (best >= 0 && bestDiff <= kHotboxMaxAngleDiffDeg) ? best : -1;
}

/// 松开右键时判定应触发的动作 ID；未激活或位于中心取消区时返回 nullptr。
inline const char* resolveHotboxReleaseAction(bool active, double dx, double dy,
                                              const HotboxItemSpec* items, std::size_t count)
{
    if (!active) {
        return nullptr;
    }
    const int idx = findHotboxHoveredIndex(dx, dy, items, count);
    if (idx < 0 || static_cast<std::size_t>(idx) >= count) {
        return nullptr;
    }
    return items[idx].actionId;
}

/// Alt 释放等场景触发 MenuBar 抢焦点时不应取消正在拖拽的热盒；仅真正失焦才取消。
inline bool shouldCancelHotboxOnFocusOut(bool isMenuBarFocusReason)
{
    return !isMenuBarFocusReason;
}

// ===========================================================================
// 双套热盒方案切换 + 方案 2（Maya 2020 版：支持按模式动态切换与二级径向子菜单）
// ===========================================================================

/// 右键热盒方案：方案 1（原版 4 组单层）与方案 2（Maya 2020 复现版）。
enum class HotboxScheme {
    Original = 0,  ///< 方案 1（原版）：Default / Ctrl / Shift / Alt 四组单层 8 方向
    Maya2020 = 1,  ///< 方案 2（Maya 2020 版）：纯右键模式切换 / Shift+右键按模式动态菜单 / Ctrl+右键选择转换 + 二级径向子菜单
};

inline HotboxScheme nextHotboxScheme(HotboxScheme current)
{
    return current == HotboxScheme::Original ? HotboxScheme::Maya2020 : HotboxScheme::Original;
}

/// Maya 2020 Shift+右键热盒对应的 5 种组件模式。
enum class MayaHotboxMode {
    Uv = 0,       ///< 二、UV 点模式（polymeshUV）
    UvShell = 1,  ///< 三、UV 壳模式（meshUVShell）
    Edge = 2,     ///< 四、Edge 边模式（edge）
    Face = 3,     ///< 五、Face 面模式（facet）
    Vertex = 4,   ///< 六、Vertex 顶点模式（vertex）
};

/// Maya 2020 热盒修饰键分组（纯右键 / Shift+右键 / Ctrl+右键）。
enum class MayaHotboxTrigger {
    Common = 0,  ///< 纯右键：公共组件模式切换
    Shift = 1,   ///< Shift+右键：按当前组件模式动态切换
    Ctrl = 2,    ///< Ctrl+右键：选择转换
};

inline MayaHotboxTrigger resolveMayaHotboxTrigger(bool shift, bool ctrl)
{
    if (shift) {
        return MayaHotboxTrigger::Shift;
    }
    if (ctrl) {
        return MayaHotboxTrigger::Ctrl;
    }
    return MayaHotboxTrigger::Common;
}

/// 一级径向菜单项（可为叶子项或包含二级径向子菜单）。
struct RadialItemSpec {
    float angleDeg = 0.0f;
    const char* labelUtf8 = "";
    const char* actionId = nullptr;
    bool enabled = true;
    const RadialLeafSpec* subItems = nullptr;
    std::size_t subItemCount = 0;
    const char* hintUtf8 = nullptr;

    bool hasSubmenu() const { return subItems != nullptr && subItemCount > 0; }
};

struct RadialMenuSpec {
    const char* titleUtf8 = "";
    const RadialItemSpec* items = nullptr;
    std::size_t itemCount = 0;
};

constexpr double kHotboxSubmenuExpandDistPx = 112.0;
constexpr double kHotboxSubmenuOffsetPx = 92.0;
constexpr double kHotboxSubmenuInteractiveRadiusPx = 132.0;
constexpr int kHotboxSubmenuHoverMs = 150;
/// Maya 风格快速折线/拐弯手势参数（无需干等悬停定时器即可立即展开二级子菜单）。
constexpr double kHotboxTurnArmDistPx = 42.0;      ///< 沿一级子菜单方向划出超过此距离后进入拐弯就绪态
constexpr double kHotboxTurnTriggerDistPx = 18.0;  ///< 从拐点折向新方向超过此距离立即展开二级子菜单
constexpr double kHotboxTurnMinAngleDeg = 32.0;    ///< 与一级方向的最小拐弯夹角（度）
constexpr double kHotboxTurnMaxBackDot = 0.85;     ///< 若几乎正反向回退圆心（cos > 0.85），视为取消而非拐弯
constexpr double kHotboxFlickMinDistPx = 64.0;     ///< 快速直线划动触发二级展开的最小离圆心距离
constexpr double kHotboxFlickMinSpeedPxPerMs = 0.65; ///< 快速直线划动速度阈值（px/ms）

namespace detail {

inline const std::array<RadialLeafSpec, 4>& mayaSubSnap()
{
    static const std::array<RadialLeafSpec, 4> kItems = {{
        {-135.0f, u8"捕捉和堆叠", "snap_and_stack_shells", true, nullptr},
        {-45.0f,  u8"捕捉到一起", "snap_together",         true, nullptr},
        {135.0f,  u8"匹配栅格",   "snap_grid",             true, nullptr},
        {45.0f,   u8"匹配 UV",    "match_uvs",             true, nullptr},
    }};
    return kItems;
}

inline const std::array<RadialLeafSpec, 3>& mayaSubStraighten()
{
    static const std::array<RadialLeafSpec, 3> kItems = {{
        {-90.0f,  u8"拉直 UV",  "straighten_uvs",   true, nullptr},
        {-135.0f, u8"拉直壳",   "straighten_shell", true, nullptr},
        {-45.0f,  u8"拉直边界", "straighten_border", true, nullptr},
    }};
    return kItems;
}

inline const std::array<RadialLeafSpec, 7>& mayaSubAlign()
{
    static const std::array<RadialLeafSpec, 7> kItems = {{
        {90.0f,   u8"线性对齐", "linear_align",    true, nullptr},
        {180.0f,  u8"中心 U",   "align_center_u",  true, nullptr},
        {0.0f,    u8"中心 V",   "align_center_v",  true, nullptr},
        {-135.0f, u8"最大 U",   "align_max_u",     true, nullptr},
        {-45.0f,  u8"最大 V",   "align_max_v",     true, nullptr},
        {135.0f,  u8"最小 U",   "align_min_u",     true, nullptr},
        {45.0f,   u8"最小 V",   "align_min_v",     true, nullptr},
    }};
    return kItems;
}

inline const std::array<RadialLeafSpec, 2>& mayaSubRotate()
{
    static const std::array<RadialLeafSpec, 2> kItems = {{
        {180.0f, u8"逆时针旋转", "rot90_ccw", true, nullptr},
        {0.0f,   u8"顺时针旋转", "rot90",     true, nullptr},
    }};
    return kItems;
}

inline const std::array<RadialLeafSpec, 3>& mayaSubLayout()
{
    static const std::array<RadialLeafSpec, 3> kItems = {{
        {135.0f,  u8"排布 UV",      "pack",     true, nullptr},
        {180.0f,  u8"沿 U 方向排布", "layout_u", true, nullptr},
        {-135.0f, u8"沿 V 方向排布", "layout_v", true, nullptr},
    }};
    return kItems;
}

inline const std::array<RadialLeafSpec, 3>& mayaSubUnfold()
{
    static const std::array<RadialLeafSpec, 3> kItems = {{
        {180.0f,  u8"展开",         "unfold",   true, nullptr},
        {-135.0f, u8"沿 U 方向展开", "unfold_u", true, nullptr},
        {135.0f,  u8"沿 V 方向展开", "unfold_v", true, nullptr},
    }};
    return kItems;
}

inline const std::array<RadialLeafSpec, 3>& mayaSubMapping()
{
    static const std::array<RadialLeafSpec, 3> kItems = {{
        {-90.0f,  u8"平面映射",       "proj_planar_auto", true, nullptr},
        {-135.0f, u8"自动映射",       "proj_box",         true, nullptr},
        {-45.0f,  u8"基于法线的映射", "proj_normal",      true, nullptr},
    }};
    return kItems;
}

inline const std::array<RadialLeafSpec, 5>& mayaSubToEdges()
{
    static const std::array<RadialLeafSpec, 5> kItems = {{
        {-90.0f,  u8"到边",       "mode_edge",              true, nullptr},
        {0.0f,    u8"到包含的边", "select_contained_edges", true, nullptr},
        {180.0f,  u8"到环形边",   "select_edge_ring",       true, nullptr},
        {-135.0f, u8"到循环边",   "select_edge_loop",       true, nullptr},
        {-45.0f,  u8"到边周长",   "select_edge_perimeter",  true, nullptr},
    }};
    return kItems;
}

inline const std::array<RadialLeafSpec, 2>& mayaSubGrow()
{
    static const std::array<RadialLeafSpec, 2> kItems = {{
        {-45.0f, u8"增长",           "grow",      true, nullptr},
        {-90.0f, u8"沿循环方向扩大", "grow_loop", true, nullptr},
    }};
    return kItems;
}

inline const std::array<RadialLeafSpec, 3>& mayaSubToUvs()
{
    static const std::array<RadialLeafSpec, 3> kItems = {{
        {0.0f,   u8"到 UV",       "mode_vertex",         true, u8"与顶点共用点层级"},
        {-45.0f, u8"到 UV 周长",  "select_uv_perimeter", true, nullptr},
        {45.0f,  u8"到 UV 循环边", "select_uv_edge_loop", true, nullptr},
    }};
    return kItems;
}

inline const std::array<RadialLeafSpec, 5>& mayaSubToFaces()
{
    static const std::array<RadialLeafSpec, 5> kItems = {{
        {-90.0f, u8"到面路径",   "select_face_path",       true, nullptr},
        {90.0f,  u8"到面",       "mode_face",              true, nullptr},
        {180.0f, u8"到包含的面", "select_contained_faces", true, nullptr},
        {0.0f,   u8"到连接面",   "select_connected_faces", true, nullptr},
        {45.0f,  u8"到面周长",   "select_face_perimeter",  true, nullptr},
    }};
    return kItems;
}

inline const std::array<RadialLeafSpec, 2>& mayaSubToVertices()
{
    static const std::array<RadialLeafSpec, 2> kItems = {{
        {180.0f,  u8"到顶点",     "mode_vertex",             true, u8"与 UV 共用点层级"},
        {-135.0f, u8"到顶点周长", "select_vertex_perimeter", true, nullptr},
    }};
    return kItems;
}

inline const std::array<RadialLeafSpec, 2>& mayaSubShrink()
{
    static const std::array<RadialLeafSpec, 2> kItems = {{
        {-135.0f, u8"收缩",           "shrink",      true, nullptr},
        {-90.0f,  u8"沿循环方向收缩", "shrink_loop", true, nullptr},
    }};
    return kItems;
}

} // namespace detail

/// Maya 2020 纯右键：公共组件模式切换（跳过仅 NURBS 才有的「编辑 NURBS UV 模式」）。
inline RadialMenuSpec mayaCommonHotboxMenu()
{
    static const std::array<RadialItemSpec, 5> kItems = {{
        {-90.0f,  u8"边",    "mode_edge",   true, nullptr, 0, nullptr},
        {90.0f,   u8"面",    "mode_face",   true, nullptr, 0, nullptr},
        {180.0f,  u8"顶点",  "mode_vertex", true, nullptr, 0, u8"与 UV 合并为点层级；Shift+右键切换顶点菜单"},
        {0.0f,    u8"UV",    "mode_vertex", true, nullptr, 0, u8"与顶点合并为点层级；Shift+右键切换 UV 点菜单"},
        {-135.0f, u8"UV 壳", "mode_island", true, nullptr, 0, nullptr},
    }};
    return {u8"Maya 右键 · 组件模式（顶点/UV 共用点层级）", kItems.data(), kItems.size()};
}

/// Maya 2020 Shift+右键：按当前组件模式动态切换菜单。
inline RadialMenuSpec mayaShiftHotboxMenu(MayaHotboxMode mode)
{
    switch (mode) {
    case MayaHotboxMode::Uv: {
        static const std::array<RadialItemSpec, 8> kItems = {{
            {-90.0f,  u8"捕捉",   nullptr,     true, detail::mayaSubSnap().data(),       detail::mayaSubSnap().size(),       nullptr},
            {-45.0f,  u8"拉直",   nullptr,     true, detail::mayaSubStraighten().data(), detail::mayaSubStraighten().size(), nullptr},
            {0.0f,    u8"优化",   "optimize",  true, nullptr, 0, nullptr},
            {45.0f,   u8"对齐 UV", nullptr,    true, detail::mayaSubAlign().data(),      detail::mayaSubAlign().size(),      nullptr},
            {90.0f,   u8"旋转 UV", nullptr,    true, detail::mayaSubRotate().data(),     detail::mayaSubRotate().size(),     nullptr},
            {135.0f,  u8"排布",   nullptr,     true, detail::mayaSubLayout().data(),     detail::mayaSubLayout().size(),     nullptr},
            {180.0f,  u8"展开",   nullptr,     true, detail::mayaSubUnfold().data(),     detail::mayaSubUnfold().size(),     nullptr},
            {-135.0f, u8"规一化", "normalize", true, nullptr, 0, nullptr},
        }};
        return {u8"Maya Shift+右键 · UV 点", kItems.data(), kItems.size()};
    }
    case MayaHotboxMode::UvShell: {
        static const std::array<RadialItemSpec, 8> kItems = {{
            {-90.0f,  u8"映射",         nullptr,    true, detail::mayaSubMapping().data(), detail::mayaSubMapping().size(), nullptr},
            {-45.0f,  u8"沿 V 方向翻转", "flip_v",  true, nullptr, 0, nullptr},
            {0.0f,    u8"优化",         "optimize", true, nullptr, 0, nullptr},
            {45.0f,   u8"对齐壳",       nullptr,    true, detail::mayaSubAlign().data(),   detail::mayaSubAlign().size(),   nullptr},
            {90.0f,   u8"旋转壳",       nullptr,    true, detail::mayaSubRotate().data(),  detail::mayaSubRotate().size(),  nullptr},
            {135.0f,  u8"排布",         nullptr,    true, detail::mayaSubLayout().data(),  detail::mayaSubLayout().size(),  nullptr},
            {180.0f,  u8"展开",         nullptr,    true, detail::mayaSubUnfold().data(),  detail::mayaSubUnfold().size(),  nullptr},
            {-135.0f, u8"沿 U 方向翻转", "flip_u",  true, nullptr, 0, nullptr},
        }};
        return {u8"Maya Shift+右键 · UV 壳", kItems.data(), kItems.size()};
    }
    case MayaHotboxMode::Edge: {
        static const std::array<RadialItemSpec, 8> kItems = {{
            {-90.0f,  u8"移动并缝合边", "move_sew",         true, nullptr, 0, nullptr},
            {-45.0f,  u8"拉直壳",       "straighten_shell", true, nullptr, 0, nullptr},
            {0.0f,    u8"优化",         "optimize",         true, nullptr, 0, nullptr},
            {45.0f,   u8"缝合",         "sew",              true, nullptr, 0, nullptr},
            {90.0f,   u8"缝合到一起",   "multi_stitch",     true, nullptr, 0, nullptr},
            {135.0f,  u8"剪切",         "cut",              true, nullptr, 0, nullptr},
            {180.0f,  u8"展开",         nullptr,            true, detail::mayaSubUnfold().data(), detail::mayaSubUnfold().size(), nullptr},
            {-135.0f, u8"将壳定向到边", "orient_to_edge",   true, nullptr, 0, nullptr},
        }};
        return {u8"Maya Shift+右键 · 边 (Edge)", kItems.data(), kItems.size()};
    }
    case MayaHotboxMode::Face: {
        static const std::array<RadialItemSpec, 8> kItems = {{
            {-90.0f,  u8"映射",       nullptr,          true, detail::mayaSubMapping().data(), detail::mayaSubMapping().size(), nullptr},
            {-45.0f,  u8"拉直 UV",    "straighten_uvs", true, nullptr, 0, nullptr},
            {0.0f,    u8"优化",       "optimize",       true, nullptr, 0, nullptr},
            {45.0f,   u8"创建 UV 壳", "cut",            true, nullptr, 0, nullptr},
            {90.0f,   u8"旋转面",     nullptr,          true, detail::mayaSubRotate().data(),  detail::mayaSubRotate().size(),  nullptr},
            {135.0f,  u8"排布",       nullptr,          true, detail::mayaSubLayout().data(),  detail::mayaSubLayout().size(),  nullptr},
            {180.0f,  u8"展开",       nullptr,          true, detail::mayaSubUnfold().data(),  detail::mayaSubUnfold().size(),  nullptr},
            {-135.0f, u8"规一化",     "normalize",      true, nullptr, 0, nullptr},
        }};
        return {u8"Maya Shift+右键 · 面 (Face)", kItems.data(), kItems.size()};
    }
    case MayaHotboxMode::Vertex: {
        static const std::array<RadialItemSpec, 5> kItems = {{
            {0.0f,    u8"优化",       "optimize",        true, nullptr, 0, nullptr},
            {45.0f,   u8"创建 UV 壳", "create_uv_shell", true, nullptr, 0, nullptr},
            {135.0f,  u8"排布",       nullptr,           true, detail::mayaSubLayout().data(), detail::mayaSubLayout().size(), nullptr},
            {180.0f,  u8"展开",       nullptr,           true, detail::mayaSubUnfold().data(), detail::mayaSubUnfold().size(), nullptr},
            {-135.0f, u8"规一化",     "normalize",       true, nullptr, 0, nullptr},
        }};
        return {u8"Maya Shift+右键 · 顶点 (Vertex)", kItems.data(), kItems.size()};
    }
    }
    return mayaShiftHotboxMenu(MayaHotboxMode::Uv);
}

/// Maya 2020 Ctrl+右键：选择转换（8 方向 + 二级子菜单）。
inline RadialMenuSpec mayaCtrlHotboxMenu()
{
    static const std::array<RadialItemSpec, 8> kItems = {{
        {-90.0f,  u8"到边",         nullptr,           true, detail::mayaSubToEdges().data(),    detail::mayaSubToEdges().size(),    nullptr},
        {-45.0f,  u8"扩大选择",     nullptr,           true, detail::mayaSubGrow().data(),       detail::mayaSubGrow().size(),       nullptr},
        {0.0f,    u8"到 UV",        nullptr,           true, detail::mayaSubToUvs().data(),      detail::mayaSubToUvs().size(),      nullptr},
        {45.0f,   u8"到 UV 壳",     "mode_island",     true, nullptr, 0, nullptr},
        {90.0f,   u8"到面",         nullptr,           true, detail::mayaSubToFaces().data(),    detail::mayaSubToFaces().size(),    nullptr},
        {135.0f,  u8"到 UV 壳边界", "select_boundary", true, nullptr, 0, nullptr},
        {180.0f,  u8"到顶点",       nullptr,           true, detail::mayaSubToVertices().data(), detail::mayaSubToVertices().size(), nullptr},
        {-135.0f, u8"收缩选择",     nullptr,           true, detail::mayaSubShrink().data(),     detail::mayaSubShrink().size(),     nullptr},
    }};
    return {u8"Maya Ctrl+右键 · 选择转换", kItems.data(), kItems.size()};
}

/// 统一获取 Maya 2020 方案下的径向菜单。
inline RadialMenuSpec resolveMayaHotboxMenu(bool shift, bool ctrl, MayaHotboxMode mode)
{
    switch (resolveMayaHotboxTrigger(shift, ctrl)) {
    case MayaHotboxTrigger::Shift:
        return mayaShiftHotboxMenu(mode);
    case MayaHotboxTrigger::Ctrl:
        return mayaCtrlHotboxMenu();
    case MayaHotboxTrigger::Common:
    default:
        return mayaCommonHotboxMenu();
    }
}

namespace detail {

template <typename ItemT>
inline int findRadialIndexImpl(double dx, double dy, const ItemT* items, std::size_t count)
{
    if (!items || count == 0) {
        return -1;
    }
    const double dist = std::sqrt(dx * dx + dy * dy);
    if (dist < kHotboxCancelRadiusPx) {
        return -1;
    }
    constexpr double kPi = 3.14159265358979323846;
    const double ang = std::atan2(dy, dx) * 180.0 / kPi;
    int best = -1;
    double bestDiff = 1e9;
    for (std::size_t i = 0; i < count; ++i) {
        double d = std::fmod(ang - static_cast<double>(items[i].angleDeg) + 180.0, 360.0);
        if (d < 0.0) {
            d += 360.0;
        }
        const double diff = std::fabs(d - 180.0);
        if (diff < bestDiff) {
            bestDiff = diff;
            best = static_cast<int>(i);
        }
    }
    return (best >= 0 && bestDiff <= kHotboxMaxAngleDiffDeg) ? best : -1;
}

} // namespace detail

inline int findRadialHoveredIndex(double dx, double dy, const RadialItemSpec* items, std::size_t count)
{
    return detail::findRadialIndexImpl(dx, dy, items, count);
}

inline int findRadialLeafHoveredIndex(double dx, double dy, const RadialLeafSpec* items, std::size_t count)
{
    return detail::findRadialIndexImpl(dx, dy, items, count);
}

/// 判定光标是否继续外划超过阈值，触发立即展开一级子菜单。
inline bool shouldExpandSubmenuByDistance(double dx, double dy,
                                          const RadialItemSpec* items, std::size_t count,
                                          int hoveredIndex)
{
    if (!items || hoveredIndex < 0 || static_cast<std::size_t>(hoveredIndex) >= count) {
        return false;
    }
    const RadialItemSpec& item = items[static_cast<std::size_t>(hoveredIndex)];
    if (!item.enabled || !item.hasSubmenu()) {
        return false;
    }
    const double dist = std::sqrt(dx * dx + dy * dy);
    return dist >= kHotboxSubmenuExpandDistPx;
}

/// 判定用户是否在朝含子菜单的一级方向划出后做出了明显的 L 形/折线拐弯手势：
/// - parentAngleDeg: 已锁定的含子菜单一级项角度（屏幕坐标系：-90=上，0=右，90=下，180=左）
/// - peakDx, peakDy: 沿一级方向划出的最远拐点相对一级圆心的偏移
/// - curDx, curDy: 当前光标相对一级圆心的偏移
/// 返回 true 时应立即以拐点为二级基准原点展开二级子菜单。
inline bool shouldExpandSubmenuByTurn(float parentAngleDeg,
                                      double peakDx, double peakDy,
                                      double curDx, double curDy)
{
    constexpr double kPi = 3.14159265358979323846;
    const double rad = static_cast<double>(parentAngleDeg) * kPi / 180.0;
    const double dirX = std::cos(rad);
    const double dirY = std::sin(rad);

    // 拐点必须已沿一级方向划出足够距离
    const double peakProj = peakDx * dirX + peakDy * dirY;
    if (peakProj < kHotboxTurnArmDistPx) {
        return false;
    }
    // 当前光标不可位于一级中心取消区
    const double curDist = std::sqrt(curDx * curDx + curDy * curDy);
    if (curDist < kHotboxCancelRadiusPx) {
        return false;
    }
    // 从拐点出发的折向位移向量
    const double turnDx = curDx - peakDx;
    const double turnDy = curDy - peakDy;
    const double turnDist = std::sqrt(turnDx * turnDx + turnDy * turnDy);
    if (turnDist < kHotboxTurnTriggerDistPx) {
        return false;
    }
    const double invTurn = 1.0 / turnDist;
    const double tnx = turnDx * invTurn;
    const double tny = turnDy * invTurn;
    const double forwardDot = tnx * dirX + tny * dirY;
    // 排除正反向直退回圆心（用户想取消）
    if (-forwardDot > kHotboxTurnMaxBackDot) {
        return false;
    }
    // 拐弯角度必须达到阈值（与一级方向夹角 >= kHotboxTurnMinAngleDeg）
    const double minCos = std::cos(kHotboxTurnMinAngleDeg * kPi / 180.0);
    return forwardDot <= minCos;
}

/// 判定用户是否在朝含子菜单的一级方向做快速直线划动（flick）：
/// 满足距离 >= kHotboxFlickMinDistPx 且沿该方向的速度 >= kHotboxFlickMinSpeedPxPerMs 时立即展开。
inline bool shouldExpandSubmenuByFlick(float parentAngleDeg,
                                       double dx, double dy,
                                       double stepDx, double stepDy,
                                       double elapsedMs)
{
    if (elapsedMs <= 0.0 || elapsedMs > 120.0) {
        return false;
    }
    constexpr double kPi = 3.14159265358979323846;
    const double rad = static_cast<double>(parentAngleDeg) * kPi / 180.0;
    const double dirX = std::cos(rad);
    const double dirY = std::sin(rad);
    const double proj = dx * dirX + dy * dirY;
    if (proj < kHotboxFlickMinDistPx) {
        return false;
    }
    const double stepProj = stepDx * dirX + stepDy * dirY;
    if (stepProj <= 0.0) {
        return false;
    }
    return (stepProj / elapsedMs) >= kHotboxFlickMinSpeedPxPerMs;
}

/// 原版热盒（支持可选二级子菜单）松开右键时的动作解析：
/// - 若已展开二级子菜单：按 (subDx, subDy) 命中二级叶子；
/// - 若未展开二级子菜单：按 (dx, dy) 命中一级项（即使含子菜单，只要自身 actionId 非空也可快速直接触发）。
inline const char* resolveOriginalHotboxReleaseAction(
    bool active,
    double dx, double dy,
    const HotboxItemSpec* items, std::size_t count,
    int subParentIndex,
    double subDx, double subDy)
{
    if (!active || !items || count == 0) {
        return nullptr;
    }
    const double dist1 = std::sqrt(dx * dx + dy * dy);
    if (dist1 < kHotboxCancelRadiusPx) {
        return nullptr;
    }
    if (subParentIndex >= 0 && static_cast<std::size_t>(subParentIndex) < count) {
        const HotboxItemSpec& parent = items[static_cast<std::size_t>(subParentIndex)];
        if (!parent.hasSubmenu()) {
            return nullptr;
        }
        const int subIdx = findRadialLeafHoveredIndex(subDx, subDy, parent.subItems, parent.subItemCount);
        if (subIdx < 0 || static_cast<std::size_t>(subIdx) >= parent.subItemCount) {
            return nullptr;
        }
        const RadialLeafSpec& leaf = parent.subItems[static_cast<std::size_t>(subIdx)];
        if (!leaf.enabled || !leaf.actionId || !*leaf.actionId) {
            return nullptr;
        }
        return leaf.actionId;
    }
    const int idx = findHotboxHoveredIndex(dx, dy, items, count);
    if (idx < 0 || static_cast<std::size_t>(idx) >= count) {
        return nullptr;
    }
    const HotboxItemSpec& item = items[static_cast<std::size_t>(idx)];
    return (item.actionId && *item.actionId) ? item.actionId : nullptr;
}

/// 判定二级径向热盒松开右键时最终命中的动作 ID：
/// - 未激活或回到一级中心取消区：返回 nullptr
/// - 二级子菜单已展开：按 (subDx, subDy) 命中二级叶子；若在二级中心取消区或 disabled 返回 nullptr
/// - 未展开二级子菜单：按 (dx, dy) 命中一级叶子；若为中心取消区、子菜单父项或 disabled 返回 nullptr
inline const char* resolveRadialHotboxReleaseAction(
    bool active,
    double dx, double dy,
    const RadialItemSpec* items, std::size_t count,
    int subParentIndex,
    double subDx, double subDy)
{
    if (!active || !items || count == 0) {
        return nullptr;
    }
    const double dist1 = std::sqrt(dx * dx + dy * dy);
    if (dist1 < kHotboxCancelRadiusPx) {
        return nullptr;
    }
    if (subParentIndex >= 0 && static_cast<std::size_t>(subParentIndex) < count) {
        const RadialItemSpec& parent = items[static_cast<std::size_t>(subParentIndex)];
        if (!parent.hasSubmenu()) {
            return nullptr;
        }
        const int subIdx = findRadialLeafHoveredIndex(subDx, subDy, parent.subItems, parent.subItemCount);
        if (subIdx < 0 || static_cast<std::size_t>(subIdx) >= parent.subItemCount) {
            return nullptr;
        }
        const RadialLeafSpec& leaf = parent.subItems[static_cast<std::size_t>(subIdx)];
        if (!leaf.enabled || !leaf.actionId || !*leaf.actionId) {
            return nullptr;
        }
        return leaf.actionId;
    }
    const int idx = findRadialHoveredIndex(dx, dy, items, count);
    if (idx < 0 || static_cast<std::size_t>(idx) >= count) {
        return nullptr;
    }
    const RadialItemSpec& item = items[static_cast<std::size_t>(idx)];
    if (!item.enabled || item.hasSubmenu() || !item.actionId || !*item.actionId) {
        return nullptr;
    }
    return item.actionId;
}

// ===========================================================================
// Maya 2020 Shift+右键 径向圆盘下方常规列表菜单（1:1 复刻，不带 -radialPosition 项）
// ===========================================================================

/// 下方列表复选框绑定的视口状态键。
enum class HotboxCheckKey {
    None = 0,
    TextureBorders = 1,
    DisplayImage = 2,
    CheckerMap = 3,
    DistortionShader = 4,
};

/// 供下方列表读取的视口勾选状态快照（无 Qt 依赖，便于离线单测）。
struct HotboxToggleState {
    bool textureBorders = false;
    bool displayImage = false;
    bool checkerMap = false;
    bool distortionShader = false;
};

inline bool resolveHotboxCheckState(HotboxCheckKey key, const HotboxToggleState& st)
{
    switch (key) {
    case HotboxCheckKey::TextureBorders:
        return st.textureBorders;
    case HotboxCheckKey::DisplayImage:
        return st.displayImage;
    case HotboxCheckKey::CheckerMap:
        return st.checkerMap;
    case HotboxCheckKey::DistortionShader:
        return st.distortionShader;
    case HotboxCheckKey::None:
    default:
        return false;
    }
}

/// 垂直列表菜单项（支持分隔符、二级子菜单、勾选态 checkbox 与 disabled 灰显态）。
struct ListMenuItemSpec {
    const char* labelUtf8 = "";
    const char* actionId = nullptr;
    bool enabled = true;
    bool isSeparator = false;
    HotboxCheckKey checkKey = HotboxCheckKey::None;
    const ListMenuItemSpec* subItems = nullptr;
    std::size_t subItemCount = 0;
    const char* hintUtf8 = nullptr;

    bool hasSubmenu() const { return !isSeparator && subItems != nullptr && subItemCount > 0; }
    bool isCheckable() const { return !isSeparator && checkKey != HotboxCheckKey::None; }
};

struct HotboxRect {
    double x = 0.0;
    double y = 0.0;
    double w = 0.0;
    double h = 0.0;

    bool contains(double px, double py) const
    {
        return px >= x && px <= (x + w) && py >= y && py <= (y + h);
    }
};

constexpr double kHotboxListRowHeightPx = 19.0;
constexpr double kHotboxListSepHeightPx = 6.0;
constexpr double kHotboxListPadYPx = 5.0;
constexpr double kHotboxListWidthPx = 186.0;
constexpr double kHotboxListSubWidthPx = 168.0;
constexpr double kHotboxListGapFromRadialPx = 114.0;
constexpr double kHotboxRadialProtectRadiusXPx = 140.0;
constexpr double kHotboxRadialProtectRadiusYPx = kHotboxListGapFromRadialPx;
constexpr double kHotboxViewportEdgeMarginPx = 8.0;

inline HotboxRect radialHotboxProtectRect(double centerX, double centerY)
{
    return {
        centerX - kHotboxRadialProtectRadiusXPx,
        centerY - kHotboxRadialProtectRadiusYPx,
        kHotboxRadialProtectRadiusXPx * 2.0,
        kHotboxRadialProtectRadiusYPx * 2.0,
    };
}

inline bool hotboxRectsOverlap(const HotboxRect& a, const HotboxRect& b)
{
    if (a.w <= 0.0 || a.h <= 0.0 || b.w <= 0.0 || b.h <= 0.0) {
        return false;
    }
    return a.x < (b.x + b.w) && (a.x + a.w) > b.x
        && a.y < (b.y + b.h) && (a.y + a.h) > b.y;
}

/// 判断光标是否正从径向中心朝固定列表菜单（hotboxLowerRect_）方向移动；
/// 用于在 Shift+右键模式下抑制「外划距离立即展开二级径向菜单」，防止直奔固定菜单时中途被锁死。
inline bool isCursorHeadingTowardListMenu(double centerX, double centerY,
                                          double cursorX, double cursorY,
                                          const HotboxRect& listRect)
{
    if (listRect.w <= 0.0 || listRect.h <= 0.0) {
        return false;
    }
    if (listRect.contains(cursorX, cursorY)) {
        return true;
    }
    const double dx = cursorX - centerX;
    const double dy = cursorY - centerY;
    if (listRect.y >= centerY + kHotboxListGapFromRadialPx - 1.0) {
        return dy > kHotboxCancelRadiusPx
            && cursorX >= listRect.x - 24.0
            && cursorX <= listRect.x + listRect.w + 24.0;
    }
    if (listRect.x >= centerX + kHotboxRadialProtectRadiusXPx - 1.0) {
        return dx > kHotboxCancelRadiusPx && std::fabs(dy) <= 55.0;
    }
    if (listRect.x + listRect.w <= centerX - kHotboxRadialProtectRadiusXPx + 1.0) {
        return dx < -kHotboxCancelRadiusPx && std::fabs(dy) <= 55.0;
    }
    return false;
}

/// 当光标进入固定列表菜单矩形时，判断是否仍应保持已展开的二级径向菜单；
/// 仅当光标位于二级径向菜单中心取消圆内，或位于其交互半径内且确实命中有效叶子方向时才保持。
inline bool shouldKeepRadialSubmenuOnListHover(double subCenterX, double subCenterY,
                                              double cursorX, double cursorY,
                                              int subHoveredIndex)
{
    const double sdx = cursorX - subCenterX;
    const double sdy = cursorY - subCenterY;
    const double subDist = std::sqrt(sdx * sdx + sdy * sdy);
    if (subDist < kHotboxCancelRadiusPx) {
        return true;
    }
    return subDist <= kHotboxSubmenuInteractiveRadiusPx && subHoveredIndex >= 0;
}

inline double clampListMenuScrollY(double scrollY, double fullH, double visibleH)
{
    const double maxScroll = std::max(0.0, fullH - visibleH);
    return std::max(0.0, std::min(maxScroll, scrollY));
}

namespace detail {

constexpr ListMenuItemSpec makeListSep()
{
    return {"", nullptr, false, true, HotboxCheckKey::None, nullptr, 0, nullptr};
}

constexpr ListMenuItemSpec makeListAction(const char* labelUtf8, const char* actionId,
                                          const char* hintUtf8 = nullptr)
{
    return {labelUtf8, actionId, true, false, HotboxCheckKey::None, nullptr, 0, hintUtf8};
}

constexpr ListMenuItemSpec makeListCheck(const char* labelUtf8, const char* actionId,
                                         HotboxCheckKey key, const char* hintUtf8 = nullptr)
{
    return {labelUtf8, actionId, true, false, key, nullptr, 0, hintUtf8};
}

constexpr ListMenuItemSpec makeListDisabled(const char* labelUtf8,
                                            const char* hintUtf8 = u8"Maya 专有功能（暂未实现）")
{
    return {labelUtf8, nullptr, false, false, HotboxCheckKey::None, nullptr, 0, hintUtf8};
}

constexpr ListMenuItemSpec makeListSub(const char* labelUtf8,
                                       const ListMenuItemSpec* subItems,
                                       std::size_t subCount,
                                       const char* hintUtf8 = nullptr)
{
    return {labelUtf8, nullptr, true, false, HotboxCheckKey::None, subItems, subCount, hintUtf8};
}

inline const std::array<ListMenuItemSpec, 6>& mayaListSubDistributeShells()
{
    static const std::array<ListMenuItemSpec, 6> kItems = {{
        makeListAction(u8"右侧", "distribute_u", u8"沿 U 方向水平分布"),
        makeListAction(u8"左侧", "distribute_u", u8"沿 U 方向水平分布"),
        makeListAction(u8"上",   "distribute_v", u8"沿 V 方向垂直分布"),
        makeListAction(u8"下移", "distribute_v", u8"沿 V 方向垂直分布"),
        makeListSep(),
        makeListAction(u8"朝向目标", "orient_to_target"),
    }};
    return kItems;
}

inline const std::array<ListMenuItemSpec, 12>& mayaListSubTools()
{
    static const std::array<ListMenuItemSpec, 12> kItems = {{
        makeListDisabled(u8"切割工具", u8"Maya 笔刷工具（暂未实现）"),
        makeListDisabled(u8"缝合工具", u8"Maya 笔刷工具（暂未实现）"),
        makeListSep(),
        makeListDisabled(u8"优化工具", u8"Maya 笔刷工具（暂未实现）"),
        makeListDisabled(u8"展开工具", u8"Maya 笔刷工具（暂未实现）"),
        makeListSep(),
        makeListDisabled(u8"抓取工具", u8"Maya 笔刷工具（暂未实现）"),
        makeListDisabled(u8"晶格工具", u8"Maya 笔刷工具（暂未实现）"),
        makeListDisabled(u8"固定工具", u8"Maya 笔刷工具（暂未实现）"),
        makeListDisabled(u8"收缩工具", u8"Maya 笔刷工具（暂未实现）"),
        makeListDisabled(u8"涂抹工具", u8"Maya 笔刷工具（暂未实现）"),
        makeListDisabled(u8"对称工具", u8"Maya 笔刷工具（暂未实现）"),
    }};
    return kItems;
}

inline const std::array<ListMenuItemSpec, 4>& mayaListSubPinning()
{
    static const std::array<ListMenuItemSpec, 4> kItems = {{
        makeListAction(u8"固定选择",     "pin_uvs"),
        makeListAction(u8"反转固定",     "invert_pin"),
        makeListAction(u8"取消固定选择", "unpin_uvs"),
        makeListAction(u8"取消固定所有", "unpin_all"),
    }};
    return kItems;
}

inline const std::array<ListMenuItemSpec, 1>& mayaListSubResetSettings()
{
    static const std::array<ListMenuItemSpec, 1> kItems = {{
        makeListAction(u8"重置 UV 编辑器 UI", "reset_ui"),
    }};
    return kItems;
}

inline const std::array<ListMenuItemSpec, 8>& mayaListSubSelectionConstraints()
{
    static const std::array<ListMenuItemSpec, 8> kItems = {{
        makeListDisabled(u8"禁用",       u8"Maya 持久选择约束（暂未实现）"),
        makeListDisabled(u8"背面",       u8"Maya 持久选择约束（暂未实现）"),
        makeListDisabled(u8"前面",       u8"Maya 持久选择约束（暂未实现）"),
        makeListDisabled(u8"几何体边界", u8"Maya 持久选择约束（暂未实现）"),
        makeListDisabled(u8"纹理边界",   u8"Maya 持久选择约束（暂未实现）"),
        makeListDisabled(u8"UV 循环边",  u8"Maya 持久选择约束（暂未实现）"),
        makeListDisabled(u8"UV 环形边",  u8"Maya 持久选择约束（暂未实现）"),
        makeListDisabled(u8"UV 壳",      u8"Maya 持久选择约束（暂未实现）"),
    }};
    return kItems;
}

inline const std::array<ListMenuItemSpec, 3>& mayaListSubTransformConstraints()
{
    static const std::array<ListMenuItemSpec, 3> kItems = {{
        makeListAction(u8"禁用",          "clear_edge_constraints", u8"清除边约束"),
        makeListAction(u8"边 · 水平 (H)", "constrain_edge_h",       u8"对选中边设置水平约束 (H)"),
        makeListAction(u8"边 · 垂直 (V)", "constrain_edge_v",       u8"对选中边设置垂直约束 (V)"),
    }};
    return kItems;
}

inline const std::array<ListMenuItemSpec, 17>& mayaListUvSpecific()
{
    static const std::array<ListMenuItemSpec, 17> kItems = {{
        makeListAction(u8"分布", "distribute_u", u8"沿 U 方向水平分布"),
        makeListAction(u8"翻转", "flip_u", u8"沿 U 方向水平翻转"),
        makeListAction(u8"映射边界", "map_border"),
        makeListAction(u8"对称", "symmetrize_uvs"),
        makeListAction(u8"单位化", "unitize"),
        makeListSep(),
        makeListAction(u8"自动接缝", "auto_seams"),
        makeListSep(),
        makeListAction(u8"创建 UV 壳", "cut"),
        makeListSep(),
        makeListAction(u8"切割 UV", "cut"),
        makeListAction(u8"删除 UV", "delete_uvs"),
        makeListAction(u8"合并 UV", "merge_uvs"),
        makeListAction(u8"缝合 UV", "sew"),
        makeListSep(),
        makeListAction(u8"测量像素距离", "measure_pixel_distance"),
        makeListSep(),
    }};
    return kItems;
}

inline const std::array<ListMenuItemSpec, 19>& mayaListShellSpecific()
{
    static const std::array<ListMenuItemSpec, 19> kItems = {{
        makeListAction(u8"自动接缝", "auto_seams"),
        makeListSep(),
        makeListAction(u8"匹配栅格", "snap_grid"),
        makeListAction(u8"匹配 UV", "match_uvs"),
        makeListAction(u8"规一化", "normalize"),
        makeListAction(u8"拉直边界", "straighten_border"),
        makeListAction(u8"拉直 UV", "straighten_uvs"),
        makeListAction(u8"单位化", "unitize"),
        makeListSep(),
        makeListSub(u8"分布壳", mayaListSubDistributeShells().data(), mayaListSubDistributeShells().size()),
        makeListAction(u8"聚集壳", "gather_shells"),
        makeListAction(u8"定向壳", "orient_auto"),
        makeListAction(u8"随机化壳", "randomize_shells"),
        makeListAction(u8"捕捉和堆叠壳", "snap_and_stack_shells"),
        makeListAction(u8"堆叠壳", "stack"),
        makeListAction(u8"堆叠和定向壳", "stack_orient_shells"),
        makeListAction(u8"堆叠类似的壳", "stack_similar_shells"),
        makeListAction(u8"取消堆叠壳", "unstack_shells"),
        makeListSep(),
    }};
    return kItems;
}

inline const std::array<ListMenuItemSpec, 6>& mayaListFaceSpecific()
{
    static const std::array<ListMenuItemSpec, 6> kItems = {{
        makeListAction(u8"循环", "cycle_uvs"),
        makeListAction(u8"翻转", "flip_u", u8"沿 U 方向水平翻转"),
        makeListAction(u8"匹配栅格", "snap_grid"),
        makeListAction(u8"匹配 UV", "match_uvs"),
        makeListAction(u8"对称", "symmetrize_uvs"),
        makeListSep(),
    }};
    return kItems;
}

inline const std::array<ListMenuItemSpec, 15>& mayaListCommonTail()
{
    static const std::array<ListMenuItemSpec, 15> kItems = {{
        makeListSub(u8"工具", mayaListSubTools().data(), mayaListSubTools().size(),
                    u8"Maya 10 项笔刷工具（均暂未实现）"),
        makeListSep(),
        makeListSub(u8"固定", mayaListSubPinning().data(), mayaListSubPinning().size()),
        makeListSep(),
        makeListSub(u8"重置设置", mayaListSubResetSettings().data(), mayaListSubResetSettings().size()),
        makeListSep(),
        makeListSub(u8"选择约束", mayaListSubSelectionConstraints().data(), mayaListSubSelectionConstraints().size()),
        makeListSub(u8"变换约束", mayaListSubTransformConstraints().data(), mayaListSubTransformConstraints().size()),
        makeListSep(),
        makeListAction(u8"切换壳边界", "view_borders"),
        makeListCheck(u8"纹理边界", "view_borders", HotboxCheckKey::TextureBorders),
        makeListSep(),
        makeListCheck(u8"显示图像", "view_bg_image", HotboxCheckKey::DisplayImage),
        makeListCheck(u8"棋盘格贴图", "view_checker", HotboxCheckKey::CheckerMap),
        makeListCheck(u8"扭曲着色器", "view_distortion", HotboxCheckKey::DistortionShader),
    }};
    return kItems;
}

} // namespace detail

/// 返回 Maya 2020 Shift+右键 径向圆盘下方的完整常规列表（模式专属 + 全模式公共）。
inline std::vector<ListMenuItemSpec> mayaShiftLowerMenu(MayaHotboxMode mode)
{
    std::vector<ListMenuItemSpec> out;
    switch (mode) {
    case MayaHotboxMode::Uv: {
        const auto& spec = detail::mayaListUvSpecific();
        out.insert(out.end(), spec.begin(), spec.end());
        break;
    }
    case MayaHotboxMode::UvShell: {
        const auto& spec = detail::mayaListShellSpecific();
        out.insert(out.end(), spec.begin(), spec.end());
        break;
    }
    case MayaHotboxMode::Face: {
        const auto& spec = detail::mayaListFaceSpecific();
        out.insert(out.end(), spec.begin(), spec.end());
        break;
    }
    case MayaHotboxMode::Edge:
    case MayaHotboxMode::Vertex:
    default:
        break;
    }
    const auto& tail = detail::mayaListCommonTail();
    out.insert(out.end(), tail.begin(), tail.end());
    return out;
}

inline double computeListMenuHeight(const ListMenuItemSpec* items, std::size_t count)
{
    if (!items || count == 0) {
        return 0.0;
    }
    double h = kHotboxListPadYPx * 2.0;
    for (std::size_t i = 0; i < count; ++i) {
        h += items[i].isSeparator ? kHotboxListSepHeightPx : kHotboxListRowHeightPx;
    }
    return h;
}

/// 计算下方列表主面板矩形：优先位于径向圆盘正下方；下方空间不足时禁止上移覆盖径向圆盘，
/// 改为自动避让到径向圆盘右侧（越界则翻至左侧），极端矮视口裁减到可视高度并支持滚动。
inline HotboxRect computeListMenuRect(double centerX, double centerY,
                                      const ListMenuItemSpec* items, std::size_t count,
                                      double viewportW, double viewportH,
                                      double width = kHotboxListWidthPx)
{
    const double fullH = computeListMenuHeight(items, count);
    if (fullH <= 0.0 || viewportW <= 0.0 || viewportH <= 0.0) {
        return {};
    }
    const double m = kHotboxViewportEdgeMarginPx;
    const double availW = std::max(1.0, viewportW - 2.0 * m);
    const double availH = std::max(1.0, viewportH - 2.0 * m);
    const double w = std::min(width, availW);

    // 1) 优先放在径向圆盘正下方（不侵入径向保护区）
    const double belowY = centerY + kHotboxListGapFromRadialPx;
    if (belowY + fullH <= viewportH - m) {
        const double maxX = std::max(m, viewportW - m - w);
        const double x = std::max(m, std::min(maxX, centerX - w * 0.5));
        return {x, belowY, w, fullH};
    }

    // 2) 下方空间不足：避让到径向圆盘右侧（越界则翻至左侧），绝不覆盖径向圆盘保护区
    const double rightX = centerX + kHotboxRadialProtectRadiusXPx;
    const double leftX = centerX - kHotboxRadialProtectRadiusXPx - w;
    double x = m;
    if (rightX + w <= viewportW - m) {
        x = rightX;
    } else if (leftX >= m) {
        x = leftX;
    } else {
        const double rightSpace = (viewportW - m) - centerX;
        const double leftSpace = centerX - m;
        if (rightSpace >= leftSpace) {
            x = std::max(m, viewportW - m - w);
        } else {
            x = m;
        }
    }

    // 3) 侧边垂直方向钳制在视口内；极端矮视口裁减到可视高度
    const double h = std::min(fullH, availH);
    const double maxY = std::max(m, viewportH - m - h);
    const double idealY = centerY - h * 0.5;
    const double y = std::max(m, std::min(maxY, idealY));
    return {x, y, w, h};
}

/// 计算下方列表二级子菜单矩形：默认在父菜单右侧展开，右侧越界或压住径向中心时自动翻至左侧；
/// 垂直方向钳制并支持极端矮视口高度裁减。
inline HotboxRect computeListSubmenuRect(const HotboxRect& parentRect, double parentRowY,
                                         const ListMenuItemSpec* subItems, std::size_t subCount,
                                         double viewportW, double viewportH,
                                         double subWidth = kHotboxListSubWidthPx,
                                         double radialCenterX = -1.0,
                                         double radialCenterY = -1.0)
{
    const double fullH = computeListMenuHeight(subItems, subCount);
    if (fullH <= 0.0 || viewportW <= 0.0 || viewportH <= 0.0) {
        return {};
    }
    const double m = kHotboxViewportEdgeMarginPx;
    const double availW = std::max(1.0, viewportW - 2.0 * m);
    const double availH = std::max(1.0, viewportH - 2.0 * m);
    const double w = std::min(subWidth, availW);
    const double h = std::min(fullH, availH);
    const double maxY = std::max(m, viewportH - m - h);
    const double y = std::max(m, std::min(maxY, parentRowY - kHotboxListPadYPx));

    const double rightX = parentRect.x + parentRect.w - 2.0;
    const double leftX = parentRect.x - w + 2.0;
    const bool hasRadial = (radialCenterX >= 0.0 && radialCenterY >= 0.0);
    const HotboxRect protect = hasRadial ? radialHotboxProtectRect(radialCenterX, radialCenterY)
                                         : HotboxRect{};
    const bool rightFits = (rightX + w <= viewportW - m);
    const bool leftFits = (leftX >= m);
    const bool rightHitsProtect = hasRadial && hotboxRectsOverlap({rightX, y, w, h}, protect);
    const bool leftHitsProtect = hasRadial && hotboxRectsOverlap({leftX, y, w, h}, protect);

    double x = rightX;
    if (rightFits && !rightHitsProtect) {
        x = rightX;
    } else if (leftFits && !leftHitsProtect) {
        x = leftX;
    } else if (leftFits && (!rightFits || rightHitsProtect)) {
        x = leftX;
    } else if (rightFits) {
        x = rightX;
    } else {
        const double maxX = std::max(m, viewportW - m - w);
        x = std::max(m, std::min(maxX, rightX));
    }
    return {x, y, w, h};
}

/// 命中测试垂直列表菜单：返回命中的索引；若在矩形外或落在分隔符上返回 -1。
inline int hitTestListMenu(double px, double py, const HotboxRect& rect,
                           const ListMenuItemSpec* items, std::size_t count,
                           double* outRowY = nullptr,
                           double scrollY = 0.0)
{
    if (!items || count == 0 || !rect.contains(px, py)) {
        return -1;
    }
    double curY = rect.y + kHotboxListPadYPx - scrollY;
    for (std::size_t i = 0; i < count; ++i) {
        const double rowH = items[i].isSeparator ? kHotboxListSepHeightPx : kHotboxListRowHeightPx;
        if (py >= curY && py < curY + rowH) {
            if (items[i].isSeparator) {
                return -1;
            }
            if (outRowY) {
                *outRowY = curY;
            }
            return static_cast<int>(i);
        }
        curY += rowH;
    }
    return -1;
}

/// 判定下方列表松开右键时最终命中的动作 ID：
/// - 拦截 disabled 项、分隔符、子菜单父项，避免空触发或误触。
inline const char* resolveListMenuReleaseAction(bool active,
                                                const ListMenuItemSpec* items, std::size_t count,
                                                int hoveredIndex,
                                                int subParentIndex,
                                                int subHoveredIndex)
{
    if (!active || !items || count == 0) {
        return nullptr;
    }
    if (subParentIndex >= 0 && static_cast<std::size_t>(subParentIndex) < count) {
        const ListMenuItemSpec& parent = items[static_cast<std::size_t>(subParentIndex)];
        if (parent.hasSubmenu() && subHoveredIndex >= 0
            && static_cast<std::size_t>(subHoveredIndex) < parent.subItemCount) {
            const ListMenuItemSpec& sub = parent.subItems[static_cast<std::size_t>(subHoveredIndex)];
            if (sub.isSeparator || !sub.enabled || !sub.actionId || !*sub.actionId) {
                return nullptr;
            }
            return sub.actionId;
        }
    }
    if (hoveredIndex < 0 || static_cast<std::size_t>(hoveredIndex) >= count) {
        return nullptr;
    }
    const ListMenuItemSpec& item = items[static_cast<std::size_t>(hoveredIndex)];
    if (item.isSeparator || !item.enabled || item.hasSubmenu() || !item.actionId || !*item.actionId) {
        return nullptr;
    }
    return item.actionId;
}

} // namespace muv
