#pragma once

#include <QString>

#include "WindowSizePolicy.h"

/// 界面偏好（对齐参考项目 user_prefs.json 的键名与默认值）。
/// 仅包含与场景无关的显示类设置：棋盘格（样式 / 密度 / 强度 / Tiling / 暗化 / 3D 映射开关）、
/// 视图开关（网格 / 面填充 / 线框）与背景贴图路径。
struct UiPrefs {
    bool showChecker = true;                                  ///< show_checker
    QString checkerStyleId = QStringLiteral("numbered_color"); ///< checker_style（样式 ID）
    int checkerCells = 8;                                     ///< checker_cells（每象限格数）
    double checkerStrength = 1.0;                             ///< checker_strength（0..1）
    double checkerTilingU = 1.0;                              ///< checker_tiling_u（0.1..64）
    double checkerTilingV = 1.0;                              ///< checker_tiling_v（0.1..64）
    bool checkerDim = false;                                  ///< dim_image（暗化背景）
    bool checkerOnMesh = true;                                ///< checker_on_mesh（映射到 3D 模型表面）
    bool showGrid = true;                                     ///< show_grid
    int gridSubdivisions = 64;                                ///< grid_subdivisions（16/32/64/128/256/512/1024）
    unsigned int snapTargets = 1u;                            ///< snap_targets（muv::SnapTarget 位掩码，默认 SnapGrid）
    bool showUdim = false;                                    ///< show_udim（显示 UDIM 象限边界与 1001+ 编号）
    bool showTransformBox = true;                             ///< show_transform_box（显示统一变换框，独立于 U/V 坐标轴，默认开启）
    bool showGizmo = true;                                    ///< show_gizmo（显示 U/V 坐标轴与 W/E/R 操控件，默认开启）
    double gizmoScale = 1.0;                                  ///< gizmo_scale（坐标轴与操控件视觉缩放倍率 0.5..2.5）
    bool showFaces = true;                                    ///< show_faces
    bool showWireframe = true;                                ///< show_wireframe
    bool showBorders = true;                                  ///< show_uv_borders（加粗高亮 UV 壳边界）
    bool isolateSelection = false;                            ///< isolate_selection（仅显示选中的 UV 孤岛）
    bool highlight3dFaceFill = true;                          ///< highlight_3d_face_fill（3D面亮：选中面高亮填充）
    bool show3dSeams = true;                                  ///< show_3d_uv_seams（3D切线：模型表面显示 UV 切线）
    bool hotboxEnabled = true;                                ///< maya_hotkeys_enabled（右键热盒开关，默认开启）
    int hotboxScheme = 0;                                     ///< hotbox_scheme（0 = 方案 1 原版，1 = 方案 2 Maya 2020 版）
    bool layoutRegular = true;                                ///< layout_regular（打包规整成组排布开关，关闭为紧凑嵌填排布）
    int layoutPadding = 8;                                    ///< layout_padding（打包孤岛间距，px，0..128）
    int layoutMargin = 2;                                     ///< layout_margin（打包四周边距，px，0..128）
    int relaxStrength = 2;                                    ///< relax_strength（优化松弛强度：0=轻，1=中，2=强）
    bool confirmConvertEditable = true;                       ///< confirm_convert_editable（只读参数化对象自动转 Editable Poly 前弹确认框）
    QString seamColor = QStringLiteral("#28F55F");            ///< seam_color（3D 切线颜色，#RRGGBB）
    double faceFillStrength = 1.0;                            ///< face_fill_strength（3D面亮强度 0..1，低值更稀疏）
    QString backgroundImage;                                  ///< background_image（背景贴图绝对路径）
    /// background_mode：single（仅 0-1 象限）/ repeat（所有 UDIM 象限重复）/ udim（按 UDIM 文件逐象限）
    QString backgroundMode = QStringLiteral("single");
    int windowSizeVersion = muvui::kWindowSizeVersion;        ///< window_size_version（2 = 1.415:1 / 1104x780 默认尺寸基线）
    int windowWidth = 0;                                      ///< window_width（0 = 未保存，使用默认 1104x780）
    int windowHeight = 0;                                     ///< window_height（0 = 未保存，使用默认 1104x780）
    bool windowSizeMigrated = false;                          ///< 仅内存标记：旧版 prefs 首次升级已重置尺寸
};

namespace uiprefs {

/// 默认偏好文件路径：%APPDATA%/MaxUVDock/prefs.json（不可用时回退到临时目录）。
QString defaultPath();

/// 读取偏好文件；文件不存在或解析失败时返回默认值，ok 置 false。
UiPrefs load(const QString& path, bool* ok = nullptr);

/// 写入偏好文件（自动创建目录）。失败时通过 error 给出原因。
bool save(const QString& path, const UiPrefs& prefs, QString* error = nullptr);

} // namespace uiprefs
