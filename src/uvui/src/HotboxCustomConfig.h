#pragma once

#include "HotboxPolicy.h"

#include <QString>

#include <array>
#include <vector>

namespace muvui {

/// 自定义原版热盒可选动作条目（引用既有 toolkit / CUI actionId）。
struct HotboxActionOption {
    QString actionId;
    QString defaultLabel;
    QString category;
};

/// 自定义原版热盒二级子菜单叶子项。
struct CustomHotboxLeaf {
    float angleDeg = 0.0f;
    QString label;
    QString actionId;
};

/// 自定义原版热盒一级方向项（8 方向之一）。
struct CustomHotboxItem {
    float angleDeg = 0.0f;
    QString label;
    QString actionId;
    std::vector<CustomHotboxLeaf> subItems;

    bool hasSubmenu() const { return !subItems.empty(); }
};

/// 自定义原版热盒分组（Default / Ctrl / Shift / Alt）。
struct CustomHotboxGroup {
    muv::HotboxGroup group = muv::HotboxGroup::Default;
    QString title;
    std::array<CustomHotboxItem, 8> items{};
};

/// 自定义原版热盒完整配置（与 prefs.json 解耦，单独保存为 hotbox_custom.json，方便后续整体移除）。
struct CustomHotboxConfig {
    std::array<CustomHotboxGroup, 4> groups{};
};

/// 默认自定义热盒配置文件路径：%APPDATA%/MaxUVDock/hotbox_custom.json。
QString defaultCustomHotboxPath();

/// 从 HotboxPolicy::allHotboxGroups() 构造默认原版热盒配置（含默认二级子菜单）。
CustomHotboxConfig defaultOriginalHotboxConfig();

/// 读取自定义热盒 JSON；文件不存在、损坏或字段缺失时安全回退到默认原版配置。
CustomHotboxConfig loadCustomHotboxConfig(const QString& path, bool* loaded = nullptr);

/// 保存自定义热盒配置到 JSON（自动创建目录）。
bool saveCustomHotboxConfig(const QString& path, const CustomHotboxConfig& cfg, QString* error = nullptr);

/// 删除自定义热盒 JSON 文件以恢复默认配置。
bool resetCustomHotboxConfig(const QString& path, QString* error = nullptr);

/// 返回可供自定义热盒下拉选择的常用既有动作目录。
const std::vector<HotboxActionOption>& hotboxActionCatalog();

/// 8 个标准方向的角度与中文名称（与 HotboxPolicy 一致：上/右上/右/右下/下/左下/左/左上）。
const std::array<float, 8>& hotboxStandardAngles();
QString hotboxDirectionName(float angleDeg);

} // namespace muvui
