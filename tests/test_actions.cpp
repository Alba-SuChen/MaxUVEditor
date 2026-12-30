// Phase 6 批次 30：CUI / 快捷键动作清单（EditorActionCatalog）一致性测试。
// 纯数据、不依赖 3ds Max SDK；守护已发布动作 ID 的稳定性与工具箱映射的完整性。
#include "test_common.h"

#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <sstream>
#include <string>

#include "EditorActionCatalog.h"
#include "GizmoScalePolicy.h"
#include "HotboxPolicy.h"
#ifdef MUV_HAS_UIPREFS
#include "HotboxCustomConfig.h"
#include "UiPrefs.h"
#include <QString>
#include <Qt>
#endif
#include "ViewCamera2D.h"
#include "muv/Topology.h"
#include "muv/UvTools.h"

using namespace muvmax;

namespace {

// 已发布 ID 锁定（批次 28 的 1..43 不可变动；新动作只能追加在末尾）。
static_assert(kActOpenEditor == 1, "published action id drifted");
static_assert(kActModeVertex == 4, "published action id drifted");
static_assert(kActUnfold == 23, "published action id drifted");
static_assert(kActViewGrid == 34, "published action id drifted");
static_assert(kActFaceFill3d == 42, "published action id drifted");
static_assert(kActShowSeams3d == 43, "published action id drifted");
static_assert(kActSmartSewSmall == 44, "batch 30 actions must append after 43");
static_assert(kActExitEditor == 105, "batch 30 published ids drifted");
static_assert(kActEdgeAlignPickTarget == 106, "batch 33 actions must append after 105");
static_assert(kActEdgeAlignToggleOverlay == 111, "batch 33 last action id drifted");
static_assert(kActUndo == 112, "batch 34 actions must append after 111");
static_assert(kActRedo == 113, "batch 34 last action id drifted");
static_assert(kActHotboxToggle == 114, "batch 35 action must append after 113");
static_assert(kActToggleSeam == 115, "batch 55 actions must append after 114");
static_assert(kActClearSeams == 116, "batch 55 last action id drifted");
static_assert(kActOrientToEdge == 117, "batch 61 action must append after 116");
static_assert(kActSelectOverlap == 118, "batch 63 action must append after 117");
static_assert(kActToggleTdHeatmap == 119, "batch 66 action must append after 118");
static_assert(kActMultiStitch == 120, "batch 67 action id must be 120 (119 reserved for batch 66)");
static_assert(kActRevertAllEdits == 121, "batch 70 action must append after 120");
static_assert(kActConstrainEdgeH == 122, "batch 74 actions must append after 121");
static_assert(kActConstrainEdgeV == 123, "batch 74 action id drifted");
static_assert(kActClearEdgeConstraints == 124, "batch 74 action id drifted");
static_assert(kActLockUvToggle == 125, "batch 74 action id drifted");
static_assert(kActChannelClear == 126, "batch 74 action id drifted");
static_assert(kActBgImagePickModel == 127, "batch 74 last action id drifted");
static_assert(kActInvertPin == 128, "batch 87 actions must append after 127");
static_assert(kActResetUi == 129, "batch 87 action id drifted");
static_assert(kActGatherShells == 130, "batch 87 action id drifted");
static_assert(kActStackOrientShells == 131, "batch 87 action id drifted");
static_assert(kActUnstackShells == 132, "batch 87 action id drifted");
static_assert(kActRandomizeShells == 133, "batch 87 last action id drifted");
static_assert(kActStraightenBorder == 134, "batch 88 actions must append after 133");
static_assert(kActStackSimilarShells == 135, "batch 88 action id drifted");
static_assert(kActCycleUvs == 136, "batch 88 action id drifted");
static_assert(kActMeasurePixelDistance == 137, "batch 88 last action id drifted");
static_assert(kActMatchUvs == 138, "batch 90 actions must append after 137");
static_assert(kActSymmetrizeUvs == 139, "batch 90 action id drifted");
static_assert(kActMapBorder == 140, "batch 90 last action id drifted");
static_assert(kActSnapAndStackShells == 141, "batch 99 actions must append after 140");
static_assert(kActSnapTogether == 142, "batch 99 action id drifted");
static_assert(kActDeleteUvs == 143, "batch 99 action id drifted");
static_assert(kActOrientToTarget == 144, "batch 99 action id drifted");
static_assert(kActLayoutU == 145, "batch 99 action id drifted");
static_assert(kActLayoutV == 146, "batch 99 action id drifted");
static_assert(kActUnfoldU == 147, "batch 99 action id drifted");
static_assert(kActUnfoldV == 148, "batch 99 action id drifted");
static_assert(kActProjNormal == 149, "batch 99 action id drifted");
static_assert(kActSelectContainedEdges == 150, "batch 99 action id drifted");
static_assert(kActSelectEdgeRing == 151, "batch 99 action id drifted");
static_assert(kActSelectEdgePerimeter == 152, "batch 99 action id drifted");
static_assert(kActGrowLoop == 153, "batch 99 action id drifted");
static_assert(kActShrinkLoop == 154, "batch 99 action id drifted");
static_assert(kActSelectUvPerimeter == 155, "batch 99 action id drifted");
static_assert(kActSelectUvEdgeLoop == 156, "batch 99 action id drifted");
static_assert(kActSelectFacePath == 157, "batch 99 action id drifted");
static_assert(kActSelectContainedFaces == 158, "batch 99 action id drifted");
static_assert(kActSelectConnectedFaces == 159, "batch 99 action id drifted");
static_assert(kActSelectFacePerimeter == 160, "batch 99 action id drifted");
static_assert(kActSelectVertexPerimeter == 161, "batch 99 action id drifted");
static_assert(kActCreateUvShell == 162, "batch 99 last action id drifted");

/// 工具箱 / 面板实际可处理的动作 ID（与 UVEditorPanel::handleToolkitAction 的分支一一对应）。
bool isHandledToolkitId(const std::string& id)
{
    static const std::set<std::string> kHandled = {
        // 层级与视图
        "mode_vertex", "mode_edge", "mode_face", "mode_island",
        "view_grid", "view_faces", "view_wire", "view_borders", "view_isolate", "view_checker", "view_dim",
        "view_bg_image", "view_distortion",
        // 工具动作
        "undo", "redo", "push_to_max", "select_all", "invert", "select_clear", "grow", "shrink", "similar_faces",
        "select_boundary", "select_flipped", "select_edge_loop", "select_shortest_path", "select_hard_edges",
        "unfold", "pack", "cut", "sew", "move_sew", "split_uvs", "merge_uvs", "auto_seams",
        "proj_planar_auto", "proj_box", "frame",
        // 接缝 / 展开
        "smart_sew_small", "cut_by_angle", "cut_by_sg", "cut_by_mat",
        "optimize", "straighten_uvs", "straighten_shell", "orient_auto", "orient_u", "orient_v", "unitize",
        "pin_uvs", "unpin_uvs", "unpin_all",
        // 对齐 / 分布 / 吸附
        "align_min_u", "align_center_u", "align_max_u", "align_min_v", "align_center_v", "align_max_v",
        "linear_align", "distribute_u", "distribute_v", "align_shells_to_shell", "snap_shells_adjacent",
        "snap_grid", "snap_pixel",
        // 变换
        "rot90_ccw", "rot90", "rot180", "rot_custom", "flip_u", "flip_v",
        // UDIM
        "udim_left", "udim_right", "udim_up", "udim_down", "distribute_udim", "udim_copy",
        // 密度 / 排布 / 投影
        "get_density", "set_density", "stack", "normalize",
        "proj_planar_x", "proj_planar_y", "proj_planar_z", "proj_cyl_auto", "proj_sphere",
        // 场景 / 通道
        "pull_from_max", "channel_new", "channel_copy", "channel_clear", "open_native_max",
        // 面板 / 背景 / 帮助
        "checker_settings", "checker_next_style", "bg_image_open", "bg_image_pick_model", "bg_image_repeat", "bg_image_udim",
        "bg_image_clear", "export_snapshot", "export_wire_snapshot", "help_hotkeys", "help_about", "exit_app",
        // 边线对齐（批次 33）
        "edge_align_pick_target", "edge_align_clear_target", "edge_align_top_bottom",
        "edge_align_four", "edge_align_dialog", "edge_align_toggle_overlay",
        // 右键热盒（批次 35）
        "hotbox_toggle",
        // 手动接缝切换 / 清除（批次 55）
        "toggle_seam", "clear_seams",
        // 按选中边对齐孤岛（批次 61）
        "orient_to_edge",
        // 选择重叠面（批次 63）
        "select_overlap",
        // TD 偏差着色热力图（批次 66）
        "toggle_td_heatmap",
        // 批量移动并缝合（批次 67）
        "multi_stitch",
        // 一键还原初始 UV（批次 70）
        "revert_all_edits",
        // 边约束 H/V/清除、锁定 UV（批次 74）
        "constrain_edge_h", "constrain_edge_v", "clear_edge_constraints", "lock_uv_toggle",
        // Maya 热盒第 1 批轻量实用功能（批次 87）
        "invert_pin", "reset_ui", "gather_shells", "stack_orient_shells", "unstack_shells", "randomize_shells",
        // Maya 热盒第 2 批中等复杂度实用功能（批次 88）
        "straighten_border", "stack_similar_shells", "cycle_uvs", "measure_pixel_distance",
        // Maya 热盒第 3 批中等复杂度实用功能（批次 90）
        "match_uvs", "symmetrize_uvs", "map_border",
        // Maya 热盒零散实用项补齐（批次 99）
        "snap_and_stack_shells", "snap_together", "delete_uvs", "orient_to_target",
        "layout_u", "layout_v", "unfold_u", "unfold_v", "proj_normal",
        "select_contained_edges", "select_edge_ring", "select_edge_perimeter",
        "grow_loop", "shrink_loop", "select_uv_perimeter", "select_uv_edge_loop",
        "select_face_path", "select_contained_faces", "select_connected_faces",
        "select_face_perimeter", "select_vertex_perimeter", "create_uv_shell",
    };
    return kHandled.count(id) != 0;
}

bool isPluginSpecialId(int id)
{
    switch (id) {
    case kActOpenEditor:
    case kActRefreshSelected:
    case kActToolSelect:
    case kActToolMove:
    case kActToolRotate:
    case kActToolScale:
    case kActFaceFill3d:
    case kActShowSeams3d:
        return true;
    default:
        return false;
    }
}

bool isToggleId(int id)
{
    switch (id) {
    case kActViewGrid:
    case kActViewFaces:
    case kActViewWire:
    case kActViewBorders:
    case kActViewIsolate:
    case kActViewChecker:
    case kActViewDim:
    case kActFaceFill3d:
    case kActShowSeams3d:
    case kActEdgeAlignToggleOverlay:
    case kActHotboxToggle:
    case kActLockUvToggle:
        return true;
    default:
        return false;
    }
}

} // namespace

void runActionCatalogTests()
{
    const std::vector<EditorActionDef>& defs = editorActionDefs();
    TEST_CHECK(defs.size() >= 100);
    TEST_CHECK(defs.size() == 162);

    // ID 严格升序且唯一；首尾与已发布区间正确。
    bool ascending = true;
    for (std::size_t i = 1; i < defs.size(); ++i) {
        if (defs[i].id <= defs[i - 1].id) {
            ascending = false;
        }
    }
    TEST_CHECK(ascending);
    TEST_CHECK(!defs.empty() && defs.front().id == kActOpenEditor);
    TEST_CHECK(!defs.empty() && defs.back().id == kActCreateUvShell);
    if (defs.size() >= 43) {
        TEST_CHECK(defs[42].id == kActShowSeams3d);
        TEST_CHECK(std::strcmp(defs[42].text, u8"3D切线（3D 表面 UV 切线）") == 0);
    }
    if (defs.size() >= 106) {
        TEST_CHECK(defs[104].id == kActExitEditor);
        TEST_CHECK(defs[105].id == kActEdgeAlignPickTarget);
    }

    std::set<std::string> texts;
    std::set<int> toggleIds;
    bool allTextValid = true;
    bool allDescValid = true;
    for (const EditorActionDef& d : defs) {
        if (!d.text || !*d.text || std::strlen(d.text) < 2) {
            allTextValid = false;
        }
        if (!d.description || !*d.description) {
            allDescValid = false;
        }
        texts.insert(d.text ? d.text : "");
        if (d.toggle) {
            toggleIds.insert(d.id);
        }
    }
    TEST_CHECK(allTextValid);
    TEST_CHECK(allDescValid);
    TEST_CHECK(texts.size() == defs.size()); // 显示名不重复（CUI 列表可区分）

    // 开关动作与插件 / 面板 IsChecked 查询一致。
    std::set<int> expectedToggle;
    for (const EditorActionDef& d : defs) {
        if (isToggleId(d.id)) {
            expectedToggle.insert(d.id);
        }
    }
    TEST_CHECK(toggleIds == expectedToggle);

    // 每个动作要么由插件层特殊分派，要么有唯一的工具箱映射，且映射必须被面板实际处理。
    std::set<std::string> mappedIds;
    int mappedCount = 0;
    int specialCount = 0;
    int invalidMapped = 0;
    int unknownToolkit = 0;
    for (const EditorActionDef& d : defs) {
        const char* t = editorActionToolkitId(d.id);
        if (isPluginSpecialId(d.id)) {
            ++specialCount;
            if (t) {
                invalidMapped += 1; // 特殊分派动作不应再挂工具箱映射
            }
            continue;
        }
        if (!t || !*t) {
            ++invalidMapped;
            continue;
        }
        ++mappedCount;
        const std::string id(t);
        bool charsOk = !id.empty();
        for (char ch : id) {
            if (!((ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') || ch == '_')) {
                charsOk = false;
            }
        }
        if (!charsOk) {
            ++invalidMapped;
        }
        if (!mappedIds.insert(id).second) {
            ++invalidMapped; // 两个动作映射到同一工具箱动作
        }
        if (!isHandledToolkitId(id)) {
            ++unknownToolkit;
        }
    }
    TEST_CHECK(mappedCount + specialCount == static_cast<int>(defs.size()));
    TEST_CHECK(invalidMapped == 0);
    TEST_CHECK(unknownToolkit == 0);
    TEST_CHECK(editorActionToolkitId(kActOpenEditor) == nullptr);
    TEST_CHECK(editorActionToolkitId(kActToolMove) == nullptr);
    TEST_CHECK(editorActionToolkitId(99999) == nullptr);

    // 抽查映射（批次 28 兼容 + 批次 30 新增）。
    const auto toolkitIs = [](int id, const char* expected) {
        const char* t = editorActionToolkitId(id);
        return t && std::strcmp(t, expected) == 0;
    };
    TEST_CHECK(toolkitIs(kActModeVertex, "mode_vertex"));
    TEST_CHECK(toolkitIs(kActPushToMax, "push_to_max"));
    TEST_CHECK(toolkitIs(kActUnfold, "unfold"));
    TEST_CHECK(toolkitIs(kActViewChecker, "view_checker"));
    TEST_CHECK(toolkitIs(kActSmartSewSmall, "smart_sew_small"));
    TEST_CHECK(toolkitIs(kActCutBySmoothGroup, "cut_by_sg"));
    TEST_CHECK(toolkitIs(kActRelax, "optimize"));
    TEST_CHECK(toolkitIs(kActOrientU, "orient_u"));
    TEST_CHECK(toolkitIs(kActAlignMinU, "align_min_u"));
    TEST_CHECK(toolkitIs(kActDistributeV, "distribute_v"));
    TEST_CHECK(toolkitIs(kActRot90Ccw, "rot90_ccw"));
    TEST_CHECK(toolkitIs(kActRotateCustom, "rot_custom"));
    TEST_CHECK(toolkitIs(kActFlipV, "flip_v"));
    TEST_CHECK(toolkitIs(kActDistributeUdim, "distribute_udim"));
    TEST_CHECK(toolkitIs(kActUdimCopy, "udim_copy"));
    TEST_CHECK(toolkitIs(kActGetDensity, "get_density"));
    TEST_CHECK(toolkitIs(kActProjPlanarZ, "proj_planar_z"));
    TEST_CHECK(toolkitIs(kActProjCylindrical, "proj_cyl_auto"));
    TEST_CHECK(toolkitIs(kActChannelCopy, "channel_copy"));
    TEST_CHECK(toolkitIs(kActOpenNativeUVWs, "open_native_max"));
    TEST_CHECK(toolkitIs(kActBgImageUdim, "bg_image_udim"));
    TEST_CHECK(toolkitIs(kActExitEditor, "exit_app"));
    TEST_CHECK(toolkitIs(kActEdgeAlignPickTarget, "edge_align_pick_target"));
    TEST_CHECK(toolkitIs(kActEdgeAlignClearTarget, "edge_align_clear_target"));
    TEST_CHECK(toolkitIs(kActEdgeAlignTopBottom, "edge_align_top_bottom"));
    TEST_CHECK(toolkitIs(kActEdgeAlignFour, "edge_align_four"));
    TEST_CHECK(toolkitIs(kActEdgeAlignDialog, "edge_align_dialog"));
    TEST_CHECK(toolkitIs(kActEdgeAlignToggleOverlay, "edge_align_toggle_overlay"));
    TEST_CHECK(toolkitIs(kActUndo, "undo"));
    TEST_CHECK(toolkitIs(kActRedo, "redo"));
    TEST_CHECK(toolkitIs(kActHotboxToggle, "hotbox_toggle"));
    TEST_CHECK(toolkitIs(kActToggleSeam, "toggle_seam"));
    TEST_CHECK(toolkitIs(kActClearSeams, "clear_seams"));
    TEST_CHECK(toolkitIs(kActOrientToEdge, "orient_to_edge"));
    TEST_CHECK(toolkitIs(kActSelectOverlap, "select_overlap"));
    TEST_CHECK(toolkitIs(kActToggleTdHeatmap, "toggle_td_heatmap"));
    TEST_CHECK(toolkitIs(kActMultiStitch, "multi_stitch"));
    TEST_CHECK(toolkitIs(kActRevertAllEdits, "revert_all_edits"));
    TEST_CHECK(toolkitIs(kActConstrainEdgeH, "constrain_edge_h"));
    TEST_CHECK(toolkitIs(kActConstrainEdgeV, "constrain_edge_v"));
    TEST_CHECK(toolkitIs(kActClearEdgeConstraints, "clear_edge_constraints"));
    TEST_CHECK(toolkitIs(kActLockUvToggle, "lock_uv_toggle"));
    TEST_CHECK(toolkitIs(kActChannelClear, "channel_clear"));
    TEST_CHECK(toolkitIs(kActBgImagePickModel, "bg_image_pick_model"));

    // 校验全部 4 组右键热盒（共 32 项）的 actionId 均在 UVEditorPanel::handleToolkitAction 中有效可分发。
    const auto& hotboxGroups = muv::allHotboxGroups();
    TEST_CHECK(hotboxGroups.size() == 4);
    for (const muv::HotboxGroupSpec& grp : hotboxGroups) {
        TEST_CHECK(grp.titleUtf8 && *grp.titleUtf8);
        for (const muv::HotboxItemSpec& item : grp.items) {
            TEST_CHECK(item.labelUtf8 && *item.labelUtf8);
            TEST_CHECK(item.actionId && *item.actionId);
            TEST_CHECK(isHandledToolkitId(item.actionId));
        }
    }
    TEST_CHECK(muv::resolveHotboxGroup(true, true, true) == muv::HotboxGroup::Alt);
    TEST_CHECK(muv::resolveHotboxGroup(false, true, true) == muv::HotboxGroup::Shift);
    TEST_CHECK(muv::resolveHotboxGroup(false, false, true) == muv::HotboxGroup::Ctrl);
    TEST_CHECK(muv::resolveHotboxGroup(false, false, false) == muv::HotboxGroup::Default);

    const muv::HotboxGroupSpec& altGroup = muv::hotboxGroupSpec(muv::HotboxGroup::Alt);
    // 中心取消区（半径 < 22px）必须安全取消，不触发任何动作。
    TEST_CHECK(muv::resolveHotboxReleaseAction(true, 10.0, 10.0, altGroup.items.data(), altGroup.items.size()) == nullptr);
    // 45° 方向应命中「顺时针 +90°」("rot90")，且激活态松开返回有效动作 ID。
    const char* rot90Action = muv::resolveHotboxReleaseAction(true, 60.0, 60.0, altGroup.items.data(), altGroup.items.size());
    TEST_CHECK(rot90Action != nullptr && std::strcmp(rot90Action, "rot90") == 0);
    // 未激活态（如已被真正失焦取消）不触发动作；MenuBar 抢焦点不取消热盒。
    TEST_CHECK(muv::resolveHotboxReleaseAction(false, 60.0, 60.0, altGroup.items.data(), altGroup.items.size()) == nullptr);
    TEST_CHECK(!muv::shouldCancelHotboxOnFocusOut(true));
    TEST_CHECK(muv::shouldCancelHotboxOnFocusOut(false));

    // ---- 批次 82：双套热盒切换 + Maya 2020 热盒（纯右键 / Shift+右键 5 模式 / Ctrl+右键 / 二级子菜单与中心取消） ----
    TEST_CHECK(muv::nextHotboxScheme(muv::HotboxScheme::Original) == muv::HotboxScheme::Maya2020);
    TEST_CHECK(muv::nextHotboxScheme(muv::HotboxScheme::Maya2020) == muv::HotboxScheme::Original);
    TEST_CHECK(muv::resolveMayaHotboxTrigger(true, true) == muv::MayaHotboxTrigger::Shift);
    TEST_CHECK(muv::resolveMayaHotboxTrigger(true, false) == muv::MayaHotboxTrigger::Shift);
    TEST_CHECK(muv::resolveMayaHotboxTrigger(false, true) == muv::MayaHotboxTrigger::Ctrl);
    TEST_CHECK(muv::resolveMayaHotboxTrigger(false, false) == muv::MayaHotboxTrigger::Common);

    // 校验所有 Maya 2020 菜单项：enabled 叶子必须有有效 actionId 且可被面板分发；disabled 项不可绑定动作。
    auto verifyRadialMenu = [](const muv::RadialMenuSpec& menu, std::size_t expectedCount) {
        TEST_CHECK(menu.titleUtf8 && *menu.titleUtf8);
        TEST_CHECK(menu.items != nullptr);
        TEST_CHECK(menu.itemCount == expectedCount);
        for (std::size_t i = 0; i < menu.itemCount; ++i) {
            const muv::RadialItemSpec& item = menu.items[i];
            TEST_CHECK(item.labelUtf8 && *item.labelUtf8);
            if (item.hasSubmenu()) {
                TEST_CHECK(item.actionId == nullptr);
                for (std::size_t j = 0; j < item.subItemCount; ++j) {
                    const muv::RadialLeafSpec& leaf = item.subItems[j];
                    TEST_CHECK(leaf.labelUtf8 && *leaf.labelUtf8);
                    if (leaf.enabled) {
                        TEST_CHECK(leaf.actionId != nullptr && *leaf.actionId != '\0');
                        TEST_CHECK(isHandledToolkitId(leaf.actionId));
                    } else {
                        TEST_CHECK(leaf.actionId == nullptr);
                    }
                }
            } else if (item.enabled) {
                TEST_CHECK(item.actionId != nullptr && *item.actionId != '\0');
                TEST_CHECK(isHandledToolkitId(item.actionId));
            } else {
                TEST_CHECK(item.actionId == nullptr);
            }
        }
    };

    // 1) 纯右键：公共组件模式切换（5 项，跳过 NURBS）。
    const muv::RadialMenuSpec commonMenu = muv::resolveMayaHotboxMenu(false, false, muv::MayaHotboxMode::Uv);
    verifyRadialMenu(commonMenu, 5);
    const char* commonEdge = muv::resolveRadialHotboxReleaseAction(
        true, 0.0, -60.0, commonMenu.items, commonMenu.itemCount, -1, 0.0, 0.0);
    const char* commonFace = muv::resolveRadialHotboxReleaseAction(
        true, 0.0, 60.0, commonMenu.items, commonMenu.itemCount, -1, 0.0, 0.0);
    const char* commonVert = muv::resolveRadialHotboxReleaseAction(
        true, -60.0, 0.0, commonMenu.items, commonMenu.itemCount, -1, 0.0, 0.0);
    const char* commonUv = muv::resolveRadialHotboxReleaseAction(
        true, 60.0, 0.0, commonMenu.items, commonMenu.itemCount, -1, 0.0, 0.0);
    const char* commonShell = muv::resolveRadialHotboxReleaseAction(
        true, -60.0, -60.0, commonMenu.items, commonMenu.itemCount, -1, 0.0, 0.0);
    const char* commonNurbsSkipped = muv::resolveRadialHotboxReleaseAction(
        true, 60.0, -60.0, commonMenu.items, commonMenu.itemCount, -1, 0.0, 0.0);
    TEST_CHECK(commonEdge != nullptr && std::strcmp(commonEdge, "mode_edge") == 0);
    TEST_CHECK(commonFace != nullptr && std::strcmp(commonFace, "mode_face") == 0);
    TEST_CHECK(commonVert != nullptr && std::strcmp(commonVert, "mode_vertex") == 0);
    TEST_CHECK(commonUv != nullptr && std::strcmp(commonUv, "mode_vertex") == 0);
    TEST_CHECK(commonShell != nullptr && std::strcmp(commonShell, "mode_island") == 0);
    TEST_CHECK(commonNurbsSkipped == nullptr);

    // 2) Shift+右键：5 种组件模式动态菜单校验。
    const muv::RadialMenuSpec uvMenu = muv::resolveMayaHotboxMenu(true, false, muv::MayaHotboxMode::Uv);
    const muv::RadialMenuSpec shellMenu = muv::resolveMayaHotboxMenu(true, false, muv::MayaHotboxMode::UvShell);
    const muv::RadialMenuSpec edgeMenu = muv::resolveMayaHotboxMenu(true, false, muv::MayaHotboxMode::Edge);
    const muv::RadialMenuSpec faceMenu = muv::resolveMayaHotboxMenu(true, false, muv::MayaHotboxMode::Face);
    const muv::RadialMenuSpec vertMenu = muv::resolveMayaHotboxMenu(true, false, muv::MayaHotboxMode::Vertex);
    verifyRadialMenu(uvMenu, 8);
    verifyRadialMenu(shellMenu, 8);
    verifyRadialMenu(edgeMenu, 8);
    verifyRadialMenu(faceMenu, 8);
    verifyRadialMenu(vertMenu, 5);

    // 抽检各模式关键方位动作：
    // - UV 点模式：E=优化("optimize")，NW=规一化("normalize")
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, 60.0, 0.0, uvMenu.items, uvMenu.itemCount, -1, 0.0, 0.0), "optimize") == 0);
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, -60.0, -60.0, uvMenu.items, uvMenu.itemCount, -1, 0.0, 0.0), "normalize") == 0);
    // - UV 壳模式：NE=沿 V 方向翻转("flip_v")，NW=沿 U 方向翻转("flip_u")
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, 60.0, -60.0, shellMenu.items, shellMenu.itemCount, -1, 0.0, 0.0), "flip_v") == 0);
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, -60.0, -60.0, shellMenu.items, shellMenu.itemCount, -1, 0.0, 0.0), "flip_u") == 0);
    // - Edge 边模式：N=移动并缝合边("move_sew")，SE=缝合("sew")，S=缝合到一起("multi_stitch")，SW=剪切("cut")，NW=将壳定向到边("orient_to_edge")
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, 0.0, -60.0, edgeMenu.items, edgeMenu.itemCount, -1, 0.0, 0.0), "move_sew") == 0);
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, 60.0, 60.0, edgeMenu.items, edgeMenu.itemCount, -1, 0.0, 0.0), "sew") == 0);
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, 0.0, 60.0, edgeMenu.items, edgeMenu.itemCount, -1, 0.0, 0.0), "multi_stitch") == 0);
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, -60.0, 60.0, edgeMenu.items, edgeMenu.itemCount, -1, 0.0, 0.0), "cut") == 0);
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, -60.0, -60.0, edgeMenu.items, edgeMenu.itemCount, -1, 0.0, 0.0), "orient_to_edge") == 0);
    // - Face 面模式：NE=拉直 UV("straighten_uvs")，SE=创建 UV 壳("cut")
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, 60.0, -60.0, faceMenu.items, faceMenu.itemCount, -1, 0.0, 0.0), "straighten_uvs") == 0);
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, 60.0, 60.0, faceMenu.items, faceMenu.itemCount, -1, 0.0, 0.0), "cut") == 0);
    // - Vertex 顶点模式：SE=创建 UV 壳("create_uv_shell")，NW=规一化("normalize")
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, 60.0, 60.0, vertMenu.items, vertMenu.itemCount, -1, 0.0, 0.0), "create_uv_shell") == 0);
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, -60.0, -60.0, vertMenu.items, vertMenu.itemCount, -1, 0.0, 0.0), "normalize") == 0);

    // 3) Ctrl+右键：选择转换（8 方向 + 二级子菜单）。
    const muv::RadialMenuSpec ctrlMenu = muv::resolveMayaHotboxMenu(false, true, muv::MayaHotboxMode::Uv);
    verifyRadialMenu(ctrlMenu, 8);
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, 60.0, 60.0, ctrlMenu.items, ctrlMenu.itemCount, -1, 0.0, 0.0), "mode_island") == 0);
    TEST_CHECK(std::strcmp(muv::resolveRadialHotboxReleaseAction(true, -60.0, 60.0, ctrlMenu.items, ctrlMenu.itemCount, -1, 0.0, 0.0), "select_boundary") == 0);

    // 4) 二级径向子菜单展开、命中、disabled 防误触与中心取消判定。
    // UV 点模式 W(180°) 为「展开」子菜单（索引 6）。
    const int unfoldParentIdx = muv::findRadialHoveredIndex(-80.0, 0.0, uvMenu.items, uvMenu.itemCount);
    TEST_CHECK(unfoldParentIdx == 6);
    TEST_CHECK(uvMenu.items[unfoldParentIdx].hasSubmenu());
    // 未达外划阈值时不应立即展开；超过 kHotboxSubmenuExpandDistPx(112px) 时立即展开。
    TEST_CHECK(!muv::shouldExpandSubmenuByDistance(-80.0, 0.0, uvMenu.items, uvMenu.itemCount, unfoldParentIdx));
    TEST_CHECK(muv::shouldExpandSubmenuByDistance(-120.0, 0.0, uvMenu.items, uvMenu.itemCount, unfoldParentIdx));
    // 未展开子菜单直接松开父项，不触发动作。
    TEST_CHECK(muv::resolveRadialHotboxReleaseAction(true, -80.0, 0.0, uvMenu.items, uvMenu.itemCount, -1, 0.0, 0.0) == nullptr);
    // 展开「展开」子菜单后：W 命中「展开」("unfold")；NW 命中「沿 U 方向展开」("unfold_u")；SW 命中「沿 V 方向展开」("unfold_v")。
    const char* subUnfold = muv::resolveRadialHotboxReleaseAction(
        true, -120.0, 0.0, uvMenu.items, uvMenu.itemCount, unfoldParentIdx, -50.0, 0.0);
    TEST_CHECK(subUnfold != nullptr && std::strcmp(subUnfold, "unfold") == 0);
    const char* subUnfoldU = muv::resolveRadialHotboxReleaseAction(
        true, -120.0, 0.0, uvMenu.items, uvMenu.itemCount, unfoldParentIdx, -50.0, -50.0);
    TEST_CHECK(subUnfoldU != nullptr && std::strcmp(subUnfoldU, "unfold_u") == 0);
    const char* subUnfoldV = muv::resolveRadialHotboxReleaseAction(
        true, -120.0, 0.0, uvMenu.items, uvMenu.itemCount, unfoldParentIdx, -50.0, 50.0);
    TEST_CHECK(subUnfoldV != nullptr && std::strcmp(subUnfoldV, "unfold_v") == 0);
    // 回到一级中心取消区（< 22px）或停在二级中心取消区（< 22px）均必须安全取消。
    TEST_CHECK(muv::resolveRadialHotboxReleaseAction(
        true, 5.0, 5.0, uvMenu.items, uvMenu.itemCount, unfoldParentIdx, -50.0, 0.0) == nullptr);
    TEST_CHECK(muv::resolveRadialHotboxReleaseAction(
        true, -120.0, 0.0, uvMenu.items, uvMenu.itemCount, unfoldParentIdx, 8.0, 8.0) == nullptr);
    // Ctrl+右键「到边」(N, idx=0) -> NW 命中「到循环边」("select_edge_loop")；「到面」(S, idx=4) -> N 命中「到面路径」("select_face_path")。
    const int toEdgesIdx = muv::findRadialHoveredIndex(0.0, -80.0, ctrlMenu.items, ctrlMenu.itemCount);
    TEST_CHECK(toEdgesIdx == 0);
    const char* subLoop = muv::resolveRadialHotboxReleaseAction(
        true, 0.0, -120.0, ctrlMenu.items, ctrlMenu.itemCount, toEdgesIdx, -50.0, -50.0);
    TEST_CHECK(subLoop != nullptr && std::strcmp(subLoop, "select_edge_loop") == 0);
    const int toFacesIdx = muv::findRadialHoveredIndex(0.0, 80.0, ctrlMenu.items, ctrlMenu.itemCount);
    TEST_CHECK(toFacesIdx == 4);
    const char* subFacePath = muv::resolveRadialHotboxReleaseAction(
        true, 0.0, 120.0, ctrlMenu.items, ctrlMenu.itemCount, toFacesIdx, 0.0, -50.0);
    TEST_CHECK(subFacePath != nullptr && std::strcmp(subFacePath, "select_face_path") == 0);
    const char* subToFace = muv::resolveRadialHotboxReleaseAction(
        true, 0.0, 120.0, ctrlMenu.items, ctrlMenu.itemCount, toFacesIdx, 0.0, 50.0);
    TEST_CHECK(subToFace != nullptr && std::strcmp(subToFace, "mode_face") == 0);

    // -----------------------------------------------------------------------
    // 批次 83 回归测试：
    // 1) 顶/底对齐菜单与工具箱映射（MaxV=顶、MinV=底，对齐 ViewCamera2D 与 CUI）
    // 2) H/V 约束快捷键、Z 键聚焦选区或全部、输入框内 Ctrl+Z 防抢占
    // 3) pin / 边约束五函数与面板异步守卫
    // 4) UDIM 复制保留 MN_SEL、存盘前还原棋盘格/强制清理绿线、安装器 UAC 路径、A_IS_DELETED 判活
    // -----------------------------------------------------------------------
    muftest::beginSection("Batch 83 regressions (align/hotkeys/async/mn_sel/save)");

    // 1a) 几何与视口坐标验证：在 UV 视口中更大 V 对应更小屏幕 Y（顶部），AlignEdge::MaxV 为顶对齐、MinV 为底对齐。
    {
        muv::ViewCamera2D cam;
        const muv::Vec2 lowV = cam.worldToScreen(muv::Vec2{0.5f, 0.1f}, 800.0f, 600.0f);
        const muv::Vec2 highV = cam.worldToScreen(muv::Vec2{0.5f, 0.9f}, 800.0f, 600.0f);
        TEST_CHECK(highV.v < lowV.v); // 更大 V 位于屏幕上方（顶）

        // 构造两个分离 UV 孤岛：岛 0 在 v=[0.0, 0.2]，岛 1 在 v=[0.6, 0.8]
        muv::Mesh m;
        m.addPolygon({{0,0,0},{1,0,0},{1,1,0},{0,1,0}},
                     {{0.0f,0.0f},{0.2f,0.0f},{0.2f,0.2f},{0.0f,0.2f}});
        m.addPolygon({{2,0,0},{3,0,0},{3,1,0},{2,1,0}},
                     {{0.5f,0.6f},{0.7f,0.6f},{0.7f,0.8f},{0.5f,0.8f}});
        muv::UvTopology topo;
        topo.build(m);
        muv::Selection sel;
        sel.mode = muv::SelMode::Face;
        muv::resetSelection(m, topo, sel);
        sel.faces = {1, 1};
        muv::syncSelectionMasks(m, topo, sel);

        muv::Mesh mTop = m;
        TEST_CHECK(muv::alignIslands(mTop, topo, sel, muv::AlignEdge::MaxV).ok);
        // 顶对齐（MaxV）：岛 0 最高 V 移到 0.8
        TEST_CHECK(mTop.uvs[2].v > 0.79f && mTop.uvs[2].v < 0.81f);

        muv::Mesh mBot = m;
        TEST_CHECK(muv::alignIslands(mBot, topo, sel, muv::AlignEdge::MinV).ok);
        // 底对齐（MinV）：岛 1 最低 V 移到 0.0
        TEST_CHECK(mBot.uvs[4].v > -0.01f && mBot.uvs[4].v < 0.01f);
    }

    // 1b) CUI 目录验证：kActAlignMaxV="align_max_v"（顶），kActAlignMinV="align_min_v"（底）
    TEST_CHECK(toolkitIs(kActAlignMaxV, "align_max_v"));
    TEST_CHECK(toolkitIs(kActAlignMinV, "align_min_v"));

    // 静态源码守卫辅助函数
    namespace fs = std::filesystem;
    const fs::path rootDir = fs::u8path(__FILE__).parent_path().parent_path();
    auto readText = [&](const fs::path& rel) -> std::string {
        std::ifstream in(rootDir / rel, std::ios::binary);
        if (!in) return {};
        std::ostringstream ss;
        ss << in.rdbuf();
        return ss.str();
    };
    auto extractFnBody = [](const std::string& src, const std::string& sig, std::size_t maxLen = 4000) -> std::string {
        const std::size_t pos = src.find(sig);
        if (pos == std::string::npos) return {};
        return src.substr(pos, std::min(maxLen, src.size() - pos));
    };

    const std::string panelSrc = readText(fs::path("src") / "uvui" / "src" / "UVEditorPanel.cpp");
    const std::string toolkitSrc = readText(fs::path("src") / "uvui" / "src" / "UVToolkit.cpp");
    const std::string viewportSrc = readText(fs::path("src") / "uvui" / "src" / "UVViewport.cpp");
    const std::string meshBridgeSrc = readText(fs::path("src") / "maxplugin" / "src" / "MeshBridge.cpp");
    const std::string uvUndoSrc = readText(fs::path("src") / "maxplugin" / "src" / "UVUndo.cpp");
    const std::string pluginSrc = readText(fs::path("src") / "maxplugin" / "src" / "MaxUVDockPlugin.cpp");
    const std::string seamSrc = readText(fs::path("src") / "maxplugin" / "src" / "SeamSplineOverlay.cpp");
    const std::string installerSrc = readText(fs::path("installer") / "MaxUVEditor_Installer.ps1");

    TEST_CHECK(!panelSrc.empty());
    TEST_CHECK(!toolkitSrc.empty());
    TEST_CHECK(!viewportSrc.empty());
    TEST_CHECK(!meshBridgeSrc.empty());
    TEST_CHECK(!uvUndoSrc.empty());
    TEST_CHECK(!pluginSrc.empty());
    TEST_CHECK(!seamSrc.empty());
    TEST_CHECK(!installerSrc.empty());

    // 1c) 菜单与工具箱「顶/底对齐」映射校验（防止反接回归）
    TEST_CHECK(panelSrc.find(u8"{\"顶对齐\", \"align_max_v\"}") != std::string::npos);
    TEST_CHECK(panelSrc.find(u8"{\"底对齐\", \"align_min_v\"}") != std::string::npos);
    TEST_CHECK(panelSrc.find(u8"{\"顶对齐\", \"align_min_v\"}") == std::string::npos);
    TEST_CHECK(panelSrc.find(u8"{\"底对齐\", \"align_max_v\"}") == std::string::npos);
    TEST_CHECK(toolkitSrc.find(u8"QString::fromUtf8(\"顶\"), \"align_max_v\"") != std::string::npos);
    TEST_CHECK(toolkitSrc.find(u8"QString::fromUtf8(\"底\"), \"align_min_v\"") != std::string::npos);

    // 2) H/V 约束快捷键与 Z 聚焦、输入框内 Ctrl+Z 保护
    {
        const std::string panelKeyPress = extractFnBody(panelSrc, "void UVEditorPanel::keyPressEvent(", 4500);
        TEST_CHECK(!panelKeyPress.empty());
        TEST_CHECK(panelKeyPress.find("case Qt::Key_H:") != std::string::npos);
        TEST_CHECK(panelKeyPress.find("constrain_edge_h") != std::string::npos);
        TEST_CHECK(panelKeyPress.find("case Qt::Key_V:") != std::string::npos);
        TEST_CHECK(panelKeyPress.find("constrain_edge_v") != std::string::npos);
        // Key_Z 必须走 frameSelectionOrAll 而非 frameAll
        const std::size_t kzPos = panelKeyPress.find("case Qt::Key_Z:");
        TEST_CHECK(kzPos != std::string::npos);
        const std::string kzSlice = panelKeyPress.substr(kzPos, std::min<std::size_t>(260, panelKeyPress.size() - kzPos));
        TEST_CHECK(kzSlice.find("frameSelectionOrAll()") != std::string::npos);
        TEST_CHECK(kzSlice.find("frameAll()") == std::string::npos);

        const std::string vpKeyPress = extractFnBody(viewportSrc, "void UVViewport::keyPressEvent(", 2200);
        TEST_CHECK(!vpKeyPress.empty());
        const std::size_t vpKzPos = vpKeyPress.find("case Qt::Key_Z:");
        TEST_CHECK(vpKzPos != std::string::npos);
        const std::string vpKzSlice = vpKeyPress.substr(vpKzPos, std::min<std::size_t>(420, vpKeyPress.size() - vpKzPos));
        TEST_CHECK(vpKzSlice.find("frameSelectionOrAll()") != std::string::npos);

        // makeHistoryAction 必须检查 focusWidget() 是否为 QLineEdit / QAbstractSpinBox
        const std::string histSlice = extractFnBody(panelSrc, "auto makeHistoryAction =", 1400);
        TEST_CHECK(histSlice.find("QApplication::focusWidget()") != std::string::npos);
        TEST_CHECK(histSlice.find("qobject_cast<QLineEdit*>(fw)") != std::string::npos);
        TEST_CHECK(histSlice.find("qobject_cast<QAbstractSpinBox*>(fw)") != std::string::npos);
    }

    // 3) pin / 边约束五函数与面板异步守卫
    {
        const std::string f1 = extractFnBody(viewportSrc, "int UVViewport::pinSelectedUvs()", 300);
        const std::string f2 = extractFnBody(viewportSrc, "int UVViewport::unpinSelectedUvs()", 300);
        const std::string f3 = extractFnBody(viewportSrc, "int UVViewport::unpinAllUvs()", 300);
        const std::string f4 = extractFnBody(viewportSrc, "int UVViewport::setSelectedEdgeConstraint(", 300);
        const std::string f5 = extractFnBody(viewportSrc, "int UVViewport::clearEdgeConstraints(", 350);
        TEST_CHECK(f1.find("busyComputing_") != std::string::npos);
        TEST_CHECK(f2.find("busyComputing_") != std::string::npos);
        TEST_CHECK(f3.find("busyComputing_") != std::string::npos);
        TEST_CHECK(f4.find("busyComputing_") != std::string::npos);
        TEST_CHECK(f5.find("busyComputing_") != std::string::npos);

        const std::string asyncSlice = extractFnBody(panelSrc, "const bool mutatingDuringAsync =", 1200);
        TEST_CHECK(asyncSlice.find("\"pin_uvs\"") != std::string::npos);
        TEST_CHECK(asyncSlice.find("\"unpin_uvs\"") != std::string::npos);
        TEST_CHECK(asyncSlice.find("\"unpin_all\"") != std::string::npos);
        TEST_CHECK(asyncSlice.find("\"constrain_edge_h\"") != std::string::npos);
        TEST_CHECK(asyncSlice.find("\"constrain_edge_v\"") != std::string::npos);
        TEST_CHECK(asyncSlice.find("\"clear_edge_constraints\"") != std::string::npos);
    }

    // 4) UDIM 复制保留 MN_SEL + 存盘安全 + 安装器 UAC + A_IS_DELETED
    {
        const std::string dupFn = extractFnBody(meshBridgeSrc, "bool duplicateNodeFaces(", 3200);
        TEST_CHECK(dupFn.find("BitArray savedFaceSel") != std::string::npos);
        TEST_CHECK(dupFn.find("restoreFaceSel()") != std::string::npos);
        const std::size_t savePos = dupFn.find("BitArray savedFaceSel");
        const std::size_t clearPos = dupFn.find("mm.ClearFFlags(MN_SEL)");
        TEST_CHECK(savePos != std::string::npos && clearPos != std::string::npos && savePos < clearPos);

        const std::string nodeFn = extractFnBody(uvUndoSrc, "INode* nodeFromHandle(", 500);
        TEST_CHECK(nodeFn.find("A_IS_DELETED") != std::string::npos);

        const std::string notifyFn = extractFnBody(pluginSrc, "static void sceneNotifyProc(", 1200);
        TEST_CHECK(notifyFn.find("NOTIFY_FILE_PRE_SAVE") != std::string::npos);
        TEST_CHECK(notifyFn.find("checker_.restoreAll()") != std::string::npos);

        const std::string clearFn = extractFnBody(seamSrc, "void SeamSplineOverlay::clearAllNamed(", 1200);
        TEST_CHECK(clearFn.find("forceForSave") != std::string::npos);
        TEST_CHECK(clearFn.find("PRE_SAVE_FORCE_CLEAR") != std::string::npos);

        TEST_CHECK(installerSrc.find("$ScriptPath = $MyInvocation.MyCommand.Path") != std::string::npos);
        TEST_CHECK(installerSrc.find("\"`\"$ScriptPath`\"\"") != std::string::npos
                   || installerSrc.find("`\"$ScriptPath`\"") != std::string::npos);
    }

    // -----------------------------------------------------------------------
    // 批次 86：Maya 2020 Shift+右键 径向圆盘下方常规列表菜单（1:1 复刻）单测
    // -----------------------------------------------------------------------
    muftest::beginSection("Batch 86 Maya 2020 Shift+RMB lower list menu");
    {
        auto verifyLowerMenu = [](const std::vector<muv::ListMenuItemSpec>& items,
                                  std::size_t expectedTotal,
                                  std::size_t expectedSeps) {
            TEST_CHECK(items.size() == expectedTotal);
            std::size_t seps = 0;
            for (const muv::ListMenuItemSpec& it : items) {
                if (it.isSeparator) {
                    ++seps;
                    TEST_CHECK(!it.enabled);
                    TEST_CHECK(it.actionId == nullptr);
                    TEST_CHECK(!it.hasSubmenu());
                    continue;
                }
                TEST_CHECK(it.labelUtf8 && *it.labelUtf8);
                if (it.hasSubmenu()) {
                    TEST_CHECK(it.actionId == nullptr);
                    for (std::size_t j = 0; j < it.subItemCount; ++j) {
                        const muv::ListMenuItemSpec& sub = it.subItems[j];
                        if (sub.isSeparator) {
                            TEST_CHECK(!sub.enabled && sub.actionId == nullptr);
                            continue;
                        }
                        TEST_CHECK(sub.labelUtf8 && *sub.labelUtf8);
                        if (sub.enabled) {
                            TEST_CHECK(sub.actionId != nullptr && *sub.actionId != '\0');
                            TEST_CHECK(isHandledToolkitId(sub.actionId));
                        } else {
                            TEST_CHECK(sub.actionId == nullptr);
                        }
                    }
                } else if (it.enabled) {
                    TEST_CHECK(it.actionId != nullptr && *it.actionId != '\0');
                    TEST_CHECK(isHandledToolkitId(it.actionId));
                } else {
                    TEST_CHECK(it.actionId == nullptr);
                }
            }
            TEST_CHECK(seps == expectedSeps);
        };

        const auto uvList = muv::mayaShiftLowerMenu(muv::MayaHotboxMode::Uv);
        const auto shellList = muv::mayaShiftLowerMenu(muv::MayaHotboxMode::UvShell);
        const auto faceList = muv::mayaShiftLowerMenu(muv::MayaHotboxMode::Face);
        const auto edgeList = muv::mayaShiftLowerMenu(muv::MayaHotboxMode::Edge);
        const auto vertList = muv::mayaShiftLowerMenu(muv::MayaHotboxMode::Vertex);

        // 1) 各模式下方列表项总数与分隔符数（1:1 对齐 texturePanelCreatePopupContextMenu.mel L105-L283）
        verifyLowerMenu(uvList, 32, 10);
        verifyLowerMenu(shellList, 34, 8);
        verifyLowerMenu(faceList, 21, 6);
        verifyLowerMenu(edgeList, 15, 5);
        verifyLowerMenu(vertList, 15, 5);

        // 2) 各模式首项/关键顺序校验
        TEST_CHECK(std::strcmp(uvList[0].labelUtf8, u8"分布") == 0 && std::strcmp(uvList[0].actionId, "distribute_u") == 0);
        TEST_CHECK(std::strcmp(uvList[1].labelUtf8, u8"翻转") == 0 && std::strcmp(uvList[1].actionId, "flip_u") == 0);
        TEST_CHECK(std::strcmp(uvList[2].labelUtf8, u8"映射边界") == 0 && uvList[2].enabled
                   && std::strcmp(uvList[2].actionId, "map_border") == 0);
        TEST_CHECK(std::strcmp(uvList[4].labelUtf8, u8"单位化") == 0 && std::strcmp(uvList[4].actionId, "unitize") == 0);
        TEST_CHECK(uvList[5].isSeparator);
        TEST_CHECK(std::strcmp(uvList[6].labelUtf8, u8"自动接缝") == 0 && std::strcmp(uvList[6].actionId, "auto_seams") == 0);
        TEST_CHECK(std::strcmp(uvList[10].labelUtf8, u8"切割 UV") == 0 && std::strcmp(uvList[10].actionId, "cut") == 0);
        TEST_CHECK(std::strcmp(uvList[11].labelUtf8, u8"删除 UV") == 0 && uvList[11].enabled
                   && std::strcmp(uvList[11].actionId, "delete_uvs") == 0);
        TEST_CHECK(std::strcmp(uvList[12].labelUtf8, u8"合并 UV") == 0 && std::strcmp(uvList[12].actionId, "merge_uvs") == 0);
        TEST_CHECK(std::strcmp(uvList[13].labelUtf8, u8"缝合 UV") == 0 && std::strcmp(uvList[13].actionId, "sew") == 0);
        TEST_CHECK(std::strcmp(uvList[15].labelUtf8, u8"测量像素距离") == 0 && uvList[15].enabled
                   && std::strcmp(uvList[15].actionId, "measure_pixel_distance") == 0);

        TEST_CHECK(std::strcmp(shellList[0].labelUtf8, u8"自动接缝") == 0 && std::strcmp(shellList[0].actionId, "auto_seams") == 0);
        TEST_CHECK(std::strcmp(shellList[2].labelUtf8, u8"匹配栅格") == 0 && std::strcmp(shellList[2].actionId, "snap_grid") == 0);
        TEST_CHECK(std::strcmp(shellList[4].labelUtf8, u8"规一化") == 0 && std::strcmp(shellList[4].actionId, "normalize") == 0);
        TEST_CHECK(std::strcmp(shellList[6].labelUtf8, u8"拉直 UV") == 0 && std::strcmp(shellList[6].actionId, "straighten_uvs") == 0);
        TEST_CHECK(std::strcmp(shellList[9].labelUtf8, u8"分布壳") == 0 && shellList[9].hasSubmenu() && shellList[9].subItemCount == 6);
        TEST_CHECK(std::strcmp(shellList[11].labelUtf8, u8"定向壳") == 0 && std::strcmp(shellList[11].actionId, "orient_auto") == 0);
        TEST_CHECK(std::strcmp(shellList[14].labelUtf8, u8"堆叠壳") == 0 && std::strcmp(shellList[14].actionId, "stack") == 0);

        TEST_CHECK(std::strcmp(faceList[0].labelUtf8, u8"循环") == 0 && faceList[0].enabled
                   && std::strcmp(faceList[0].actionId, "cycle_uvs") == 0);
        TEST_CHECK(std::strcmp(faceList[1].labelUtf8, u8"翻转") == 0 && std::strcmp(faceList[1].actionId, "flip_u") == 0);
        TEST_CHECK(std::strcmp(faceList[2].labelUtf8, u8"匹配栅格") == 0 && std::strcmp(faceList[2].actionId, "snap_grid") == 0);

        // 3) 全模式公共尾段校验（Edge 模式索引 0..14）：工具(10 笔刷+2 分隔)、固定、重置设置、选择约束、变换约束、4 勾选框
        TEST_CHECK(std::strcmp(edgeList[0].labelUtf8, u8"工具") == 0 && edgeList[0].subItemCount == 12);
        TEST_CHECK(std::strcmp(edgeList[2].labelUtf8, u8"固定") == 0 && edgeList[2].subItemCount == 4);
        TEST_CHECK(std::strcmp(edgeList[4].labelUtf8, u8"重置设置") == 0 && edgeList[4].subItemCount == 1);
        TEST_CHECK(std::strcmp(edgeList[6].labelUtf8, u8"选择约束") == 0 && edgeList[6].subItemCount == 8);
        TEST_CHECK(std::strcmp(edgeList[7].labelUtf8, u8"变换约束") == 0 && edgeList[7].subItemCount == 3);
        TEST_CHECK(std::strcmp(edgeList[9].labelUtf8, u8"切换壳边界") == 0 && !edgeList[9].isCheckable());
        TEST_CHECK(std::strcmp(edgeList[10].labelUtf8, u8"纹理边界") == 0 && edgeList[10].checkKey == muv::HotboxCheckKey::TextureBorders);
        TEST_CHECK(std::strcmp(edgeList[12].labelUtf8, u8"显示图像") == 0 && edgeList[12].checkKey == muv::HotboxCheckKey::DisplayImage);
        TEST_CHECK(std::strcmp(edgeList[13].labelUtf8, u8"棋盘格贴图") == 0 && edgeList[13].checkKey == muv::HotboxCheckKey::CheckerMap);
        TEST_CHECK(std::strcmp(edgeList[14].labelUtf8, u8"扭曲着色器") == 0 && edgeList[14].checkKey == muv::HotboxCheckKey::DistortionShader);

        // 4) 勾选态读取校验
        muv::HotboxToggleState st{};
        st.textureBorders = true;
        st.displayImage = false;
        st.checkerMap = true;
        st.distortionShader = true;
        TEST_CHECK(muv::resolveHotboxCheckState(muv::HotboxCheckKey::None, st) == false);
        TEST_CHECK(muv::resolveHotboxCheckState(muv::HotboxCheckKey::TextureBorders, st) == true);
        TEST_CHECK(muv::resolveHotboxCheckState(muv::HotboxCheckKey::DisplayImage, st) == false);
        TEST_CHECK(muv::resolveHotboxCheckState(muv::HotboxCheckKey::CheckerMap, st) == true);
        TEST_CHECK(muv::resolveHotboxCheckState(muv::HotboxCheckKey::DistortionShader, st) == true);

        // 5) 命中测试、分隔符跳过、二级子菜单展开命中与 disabled 项拦截
        const muv::HotboxRect edgeRect = muv::computeListMenuRect(
            400.0, 150.0, edgeList.data(), edgeList.size(), 1000.0, 800.0);
        // 索引 0 = 工具；索引 1 = 分隔符（必须跳过返回 -1）；索引 2 = 固定（子菜单父项）
        const double midX = edgeRect.x + edgeRect.w * 0.5;
        const double row0Y = edgeRect.y + muv::kHotboxListPadYPx + 5.0;
        const double sep1Y = edgeRect.y + muv::kHotboxListPadYPx + muv::kHotboxListRowHeightPx + 2.0;
        double pinRowY = 0.0;
        const double row2Y = edgeRect.y + muv::kHotboxListPadYPx + muv::kHotboxListRowHeightPx + muv::kHotboxListSepHeightPx + 5.0;
        TEST_CHECK(muv::hitTestListMenu(midX, row0Y, edgeRect, edgeList.data(), edgeList.size()) == 0);
        TEST_CHECK(muv::hitTestListMenu(midX, sep1Y, edgeRect, edgeList.data(), edgeList.size()) == -1);
        TEST_CHECK(muv::hitTestListMenu(midX, row2Y, edgeRect, edgeList.data(), edgeList.size(), &pinRowY) == 2);
        // 矩形外返回 -1
        TEST_CHECK(muv::hitTestListMenu(edgeRect.x - 10.0, row0Y, edgeRect, edgeList.data(), edgeList.size()) == -1);

        // 展开「固定」子菜单（索引 2）：0=固定选择(pin_uvs), 1=反转固定(invert_pin), 2=取消固定选择(unpin_uvs), 3=取消固定所有(unpin_all)
        const muv::HotboxRect pinSubRect = muv::computeListSubmenuRect(
            edgeRect, pinRowY, edgeList[2].subItems, edgeList[2].subItemCount, 1000.0, 800.0);
        TEST_CHECK(pinSubRect.x >= edgeRect.x + edgeRect.w - 3.0); // 右侧空间充足时向右展开
        const double subMidX = pinSubRect.x + pinSubRect.w * 0.5;
        const int hitPin = muv::hitTestListMenu(subMidX, pinSubRect.y + muv::kHotboxListPadYPx + 5.0,
                                                pinSubRect, edgeList[2].subItems, edgeList[2].subItemCount);
        const int hitInvPin = muv::hitTestListMenu(subMidX, pinSubRect.y + muv::kHotboxListPadYPx + muv::kHotboxListRowHeightPx + 5.0,
                                                   pinSubRect, edgeList[2].subItems, edgeList[2].subItemCount);
        TEST_CHECK(hitPin == 0);
        TEST_CHECK(hitInvPin == 1);
        const char* actPin = muv::resolveListMenuReleaseAction(true, edgeList.data(), edgeList.size(), 2, 2, hitPin);
        const char* actInvPin = muv::resolveListMenuReleaseAction(true, edgeList.data(), edgeList.size(), 2, 2, hitInvPin);
        const char* actUnpinAll = muv::resolveListMenuReleaseAction(true, edgeList.data(), edgeList.size(), 2, 2, 3);
        const char* actParentOnly = muv::resolveListMenuReleaseAction(true, edgeList.data(), edgeList.size(), 2, -1, -1);
        TEST_CHECK(actPin != nullptr && std::strcmp(actPin, "pin_uvs") == 0);
        TEST_CHECK(actInvPin != nullptr && std::strcmp(actInvPin, "invert_pin") == 0);
        TEST_CHECK(actUnpinAll != nullptr && std::strcmp(actUnpinAll, "unpin_all") == 0);
        TEST_CHECK(actParentOnly == nullptr);  // 子菜单父项不直接触发
        // 「变换约束」(索引 7) -> 水平/垂直/清除
        TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, edgeList.data(), edgeList.size(), 7, 7, 0), "clear_edge_constraints") == 0);
        TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, edgeList.data(), edgeList.size(), 7, 7, 1), "constrain_edge_h") == 0);
        TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, edgeList.data(), edgeList.size(), 7, 7, 2), "constrain_edge_v") == 0);
        // 「工具」(索引 0) 全部 10 项笔刷均为 disabled，任意子项均拦截返回 nullptr
        for (std::size_t j = 0; j < edgeList[0].subItemCount; ++j) {
            TEST_CHECK(muv::resolveListMenuReleaseAction(true, edgeList.data(), edgeList.size(), 0, 0, static_cast<int>(j)) == nullptr);
        }
        // 未激活态拦截
        TEST_CHECK(muv::resolveListMenuReleaseAction(false, edgeList.data(), edgeList.size(), 9, -1, -1) == nullptr);

        // 6) 视口底部/右侧边缘防越界钳制测试
        const muv::HotboxRect clampedBottomRight = muv::computeListMenuRect(
            980.0, 740.0, shellList.data(), shellList.size(), 1000.0, 760.0);
        TEST_CHECK(clampedBottomRight.x + clampedBottomRight.w <= 1000.0 - muv::kHotboxViewportEdgeMarginPx + 1e-6);
        TEST_CHECK(clampedBottomRight.y + clampedBottomRight.h <= 760.0 - muv::kHotboxViewportEdgeMarginPx + 1e-6);
        TEST_CHECK(clampedBottomRight.x >= muv::kHotboxViewportEdgeMarginPx - 1e-6);
        TEST_CHECK(clampedBottomRight.y >= muv::kHotboxViewportEdgeMarginPx - 1e-6);

        // 二级子菜单靠近右边界时自动翻至父菜单左侧，且不超出底部
        const muv::HotboxRect flippedSub = muv::computeListSubmenuRect(
            clampedBottomRight, 720.0, edgeList[0].subItems, edgeList[0].subItemCount, 1000.0, 760.0);
        TEST_CHECK(flippedSub.x < clampedBottomRight.x);
        TEST_CHECK(flippedSub.x >= muv::kHotboxViewportEdgeMarginPx - 1e-6);
        TEST_CHECK(flippedSub.y + flippedSub.h <= 760.0 - muv::kHotboxViewportEdgeMarginPx + 1e-6);

        // -----------------------------------------------------------------------
        // 批次 87：Maya 2020 热盒下方菜单第 1 批 6 项点亮与可分发校验
        // -----------------------------------------------------------------------
        muftest::beginSection("Batch 87 Maya 2020 Hotbox 6 newly enabled actions");
        {
            // 1) UV 壳模式下方列表 4 项：聚集壳(10)、随机化壳(12)、堆叠和定向壳(15)、取消堆叠壳(17)
            TEST_CHECK(shellList[10].enabled && std::strcmp(shellList[10].labelUtf8, u8"聚集壳") == 0
                       && std::strcmp(shellList[10].actionId, "gather_shells") == 0);
            TEST_CHECK(shellList[12].enabled && std::strcmp(shellList[12].labelUtf8, u8"随机化壳") == 0
                       && std::strcmp(shellList[12].actionId, "randomize_shells") == 0);
            TEST_CHECK(shellList[15].enabled && std::strcmp(shellList[15].labelUtf8, u8"堆叠和定向壳") == 0
                       && std::strcmp(shellList[15].actionId, "stack_orient_shells") == 0);
            TEST_CHECK(shellList[17].enabled && std::strcmp(shellList[17].labelUtf8, u8"取消堆叠壳") == 0
                       && std::strcmp(shellList[17].actionId, "unstack_shells") == 0);

            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, shellList.data(), shellList.size(), 10, -1, -1), "gather_shells") == 0);
            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, shellList.data(), shellList.size(), 12, -1, -1), "randomize_shells") == 0);
            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, shellList.data(), shellList.size(), 15, -1, -1), "stack_orient_shells") == 0);
            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, shellList.data(), shellList.size(), 17, -1, -1), "unstack_shells") == 0);

            // 2) 全模式公共尾段 2 项：固定->反转固定(invert_pin)、重置设置->重置 UV 编辑器 UI(reset_ui)
            TEST_CHECK(edgeList[2].subItems[1].enabled
                       && std::strcmp(edgeList[2].subItems[1].labelUtf8, u8"反转固定") == 0
                       && std::strcmp(edgeList[2].subItems[1].actionId, "invert_pin") == 0);
            TEST_CHECK(edgeList[4].subItems[0].enabled
                       && std::strcmp(edgeList[4].subItems[0].labelUtf8, u8"重置 UV 编辑器 UI") == 0
                       && std::strcmp(edgeList[4].subItems[0].actionId, "reset_ui") == 0);
            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, edgeList.data(), edgeList.size(), 2, 2, 1), "invert_pin") == 0);
            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, edgeList.data(), edgeList.size(), 4, 4, 0), "reset_ui") == 0);

            // 3) 面板异步守卫包含新增写入动作
            const std::string asyncSlice = extractFnBody(panelSrc, "const bool mutatingDuringAsync =", 1400);
            TEST_CHECK(asyncSlice.find("\"invert_pin\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"gather_shells\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"stack_orient_shells\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"unstack_shells\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"randomize_shells\"") != std::string::npos);
        }

        // -----------------------------------------------------------------------
        // 批次 88：Maya 2020 热盒下方菜单第 2 批 4 项点亮与可分发校验
        // -----------------------------------------------------------------------
        muftest::beginSection("Batch 88 Maya 2020 Hotbox 4 newly enabled actions");
        {
            // 1) UV 点模式下方列表：测量像素距离(15)
            TEST_CHECK(uvList[15].enabled && std::strcmp(uvList[15].labelUtf8, u8"测量像素距离") == 0
                       && std::strcmp(uvList[15].actionId, "measure_pixel_distance") == 0);
            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, uvList.data(), uvList.size(), 15, -1, -1), "measure_pixel_distance") == 0);

            // 2) UV 壳模式下方列表：拉直边界(5)、堆叠类似的壳(16)
            TEST_CHECK(shellList[5].enabled && std::strcmp(shellList[5].labelUtf8, u8"拉直边界") == 0
                       && std::strcmp(shellList[5].actionId, "straighten_border") == 0);
            TEST_CHECK(shellList[16].enabled && std::strcmp(shellList[16].labelUtf8, u8"堆叠类似的壳") == 0
                       && std::strcmp(shellList[16].actionId, "stack_similar_shells") == 0);
            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, shellList.data(), shellList.size(), 5, -1, -1), "straighten_border") == 0);
            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, shellList.data(), shellList.size(), 16, -1, -1), "stack_similar_shells") == 0);

            // 3) 面模式下方列表：循环(0)
            TEST_CHECK(faceList[0].enabled && std::strcmp(faceList[0].labelUtf8, u8"循环") == 0
                       && std::strcmp(faceList[0].actionId, "cycle_uvs") == 0);
            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, faceList.data(), faceList.size(), 0, -1, -1), "cycle_uvs") == 0);

            // 4) UV 点模式 Shift+右键 径向二级子菜单「拉直 -> 拉直边界」同步点亮
            const auto& straightSub = muv::detail::mayaSubStraighten();
            TEST_CHECK(straightSub[2].enabled && std::strcmp(straightSub[2].labelUtf8, u8"拉直边界") == 0
                       && std::strcmp(straightSub[2].actionId, "straighten_border") == 0);

            // 5) 面板异步守卫包含新增写入动作，只读测量动作不受阻塞
            const std::string asyncSlice = extractFnBody(panelSrc, "const bool mutatingDuringAsync =", 1600);
            TEST_CHECK(asyncSlice.find("\"straighten_border\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"stack_similar_shells\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"cycle_uvs\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"measure_pixel_distance\"") == std::string::npos);
        }

        // -----------------------------------------------------------------------
        // 批次 90：Maya 2020 热盒下方菜单第 3 批 3 项点亮与可分发校验
        // -----------------------------------------------------------------------
        muftest::beginSection("Batch 90 Maya 2020 Hotbox 3 newly enabled actions");
        {
            // 1) UV 点模式 Shift+右键 径向二级子菜单「捕捉 -> 匹配 UV」同步点亮
            const auto& snapSub = muv::detail::mayaSubSnap();
            TEST_CHECK(snapSub[3].enabled && std::strcmp(snapSub[3].labelUtf8, u8"匹配 UV") == 0
                       && std::strcmp(snapSub[3].actionId, "match_uvs") == 0);

            // 2) UV 点模式下方列表：映射边界(2)、对称(3)
            TEST_CHECK(uvList[2].enabled && std::strcmp(uvList[2].labelUtf8, u8"映射边界") == 0
                       && std::strcmp(uvList[2].actionId, "map_border") == 0);
            TEST_CHECK(uvList[3].enabled && std::strcmp(uvList[3].labelUtf8, u8"对称") == 0
                       && std::strcmp(uvList[3].actionId, "symmetrize_uvs") == 0);
            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, uvList.data(), uvList.size(), 2, -1, -1), "map_border") == 0);
            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, uvList.data(), uvList.size(), 3, -1, -1), "symmetrize_uvs") == 0);

            // 3) UV 壳模式下方列表：匹配 UV(3)
            TEST_CHECK(shellList[3].enabled && std::strcmp(shellList[3].labelUtf8, u8"匹配 UV") == 0
                       && std::strcmp(shellList[3].actionId, "match_uvs") == 0);
            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, shellList.data(), shellList.size(), 3, -1, -1), "match_uvs") == 0);

            // 4) 面模式下方列表：匹配 UV(3)、对称(4)
            TEST_CHECK(faceList[3].enabled && std::strcmp(faceList[3].labelUtf8, u8"匹配 UV") == 0
                       && std::strcmp(faceList[3].actionId, "match_uvs") == 0);
            TEST_CHECK(faceList[4].enabled && std::strcmp(faceList[4].labelUtf8, u8"对称") == 0
                       && std::strcmp(faceList[4].actionId, "symmetrize_uvs") == 0);
            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, faceList.data(), faceList.size(), 3, -1, -1), "match_uvs") == 0);
            TEST_CHECK(std::strcmp(muv::resolveListMenuReleaseAction(true, faceList.data(), faceList.size(), 4, -1, -1), "symmetrize_uvs") == 0);

            // 5) 面板异步守卫包含新增写入动作
            const std::string asyncSlice = extractFnBody(panelSrc, "const bool mutatingDuringAsync =", 1800);
            TEST_CHECK(asyncSlice.find("\"match_uvs\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"symmetrize_uvs\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"map_border\"") != std::string::npos);
        }

        // -----------------------------------------------------------------------
        // 批次 91：交互与撤销体验修复源码契约守卫
        // -----------------------------------------------------------------------
        muftest::beginSection("Batch 91 interaction & selection undo source guards");
        {
            const std::string vpSrc = readText(fs::path("src") / "uvui" / "src" / "UVViewport.cpp");
            const std::string pluginSrc = readText(fs::path("src") / "maxplugin" / "src" / "MaxUVDockPlugin.cpp");
            const std::string undoSrc = readText(fs::path("src") / "maxplugin" / "src" / "UVUndo.cpp");

            // 1) selectionPivot 使用选区 UV 包围盒中心（minU/maxU/minV/maxV）而非顶点数均值
            const std::string pivBody = extractFnBody(vpSrc, "muv::Vec2 UVViewport::selectionPivot() const", 1400);
            TEST_CHECK(pivBody.find("minU") != std::string::npos && pivBody.find("maxU") != std::string::npos);
            TEST_CHECK(pivBody.find("0.5 * (minU + maxU)") != std::string::npos);

            // 2) rotateSelectionBy 旋转后提交单条撤销历史 pushHistoryState()
            const std::string rotBody = extractFnBody(vpSrc, "bool UVViewport::rotateSelectionBy(float angleDeg)", 4500);
            TEST_CHECK(rotBody.find("pushHistoryState()") != std::string::npos);

            // 3) notifySelectionChanged 仅在用户操作且选区确实变化时记录一条选区撤销
            const std::string selNotifyBody = extractFnBody(vpSrc, "void UVViewport::notifySelectionChanged(bool fromUser)", 1000);
            TEST_CHECK(selNotifyBody.find("selection_ != lastCommittedSelection_") != std::string::npos);
            TEST_CHECK(selNotifyBody.find("pushSelectionHistoryState()") != std::string::npos);
            TEST_CHECK(selNotifyBody.find("selectionUndoHandler_") != std::string::npos);

            // 4) 3ds Max 插件接入选区撤销与 UVSelectionRestoreObj
            TEST_CHECK(pluginSrc.find("setSelectionUndoHandler") != std::string::npos);
            TEST_CHECK(pluginSrc.find("commitUvSelectionChange") != std::string::npos);
            TEST_CHECK(pluginSrc.find("applyUndoSelection") != std::string::npos);
            TEST_CHECK(undoSrc.find("UVSelectionRestoreObj") != std::string::npos);
        }

        // -----------------------------------------------------------------------
        // 批次 92：UV 二级菜单新建 UV、背景网格线开关持久化与版本脚本核查
        // -----------------------------------------------------------------------
        muftest::beginSection("Batch 92 channel_new menu, grid toggle prefs & version guards");
        {
#ifdef MUV_HAS_UIPREFS
            const fs::path tmpPrefs = fs::temp_directory_path() / "muv_test_batch92_prefs.json";
            std::error_code ec;
            fs::remove(tmpPrefs, ec);
            const QString qPath = QString::fromStdWString(tmpPrefs.wstring());

            UiPrefs pOff;
            pOff.showGrid = false;
            QString err;
            TEST_CHECK(uiprefs::save(qPath, pOff, &err));
            bool okLoad = false;
            const UiPrefs loadedOff = uiprefs::load(qPath, &okLoad);
            TEST_CHECK(okLoad);
            TEST_CHECK(loadedOff.showGrid == false);

            UiPrefs pOn;
            pOn.showGrid = true;
            TEST_CHECK(uiprefs::save(qPath, pOn, &err));
            okLoad = false;
            const UiPrefs loadedOn = uiprefs::load(qPath, &okLoad);
            TEST_CHECK(okLoad);
            TEST_CHECK(loadedOn.showGrid == true);
            fs::remove(tmpPrefs, ec);
#endif
            const std::string panelSrc = readText(fs::path("src") / "uvui" / "src" / "UVEditorPanel.cpp");
            const std::string vpSrc = readText(fs::path("src") / "uvui" / "src" / "UVViewport.cpp");
            const std::string instSrc = readText(fs::path("installer") / "MaxUVEditor_Installer.ps1");
            const std::string pkgSrc = readText(fs::path("scripts") / "package_release.ps1");

            // 1) UV 下拉菜单包含「新建 UV...」并复用 channel_new + busyComputing() 守卫
            const std::string chMenuBody = extractFnBody(panelSrc, "void UVEditorPanel::rebuildChannelMenu()", 1200);
            TEST_CHECK(chMenuBody.find("channel_new") != std::string::npos);
            TEST_CHECK(chMenuBody.find(u8"新建 UV") != std::string::npos);
            const std::string asyncSlice = extractFnBody(panelSrc, "const bool mutatingDuringAsync =", 1800);
            TEST_CHECK(asyncSlice.find("\"channel_new\"") != std::string::npos);

            // 2) 工具栏「网格线」开关按钮、UiPrefs 持久化与 UDIM 独立渲染
            TEST_CHECK(panelSrc.find(u8"网格线") != std::string::npos);
            TEST_CHECK(panelSrc.find("setShowGrid(!viewport_->showGrid())") != std::string::npos);
            TEST_CHECK(vpSrc.find("uniform float uGrid;") != std::string::npos);
            TEST_CHECK(vpSrc.find("setUniformValue(\"uGrid\", showGrid_ ? 1.0f : 0.0f)") != std::string::npos);
            TEST_CHECK(vpSrc.find("if (showUdim_ && showGrid_") == std::string::npos);

            // 3) 安装向导与打包脚本读取 VERSION 单一来源
            TEST_CHECK(instSrc.find("SubtitleText") != std::string::npos);
            TEST_CHECK(instSrc.find("Join-Path $ParentDir \"VERSION\"") != std::string::npos);
            TEST_CHECK(pkgSrc.find("[switch]$DryRun") != std::string::npos);
            TEST_CHECK(pkgSrc.find("MaxUVEditor_Installer.ps1") != std::string::npos);
        }

        // -----------------------------------------------------------------------
        // 批次 93：Maya 热盒下方列表菜单避让径向圆盘与极端矮视口滚动单测
        // -----------------------------------------------------------------------
        muftest::beginSection("Batch 93 Maya hotbox lower list menu avoidance & scroll");
        {
            const auto edgeItems = muv::mayaShiftLowerMenu(muv::MayaHotboxMode::Edge);
            const auto shellItems = muv::mayaShiftLowerMenu(muv::MayaHotboxMode::UvShell);
            TEST_CHECK(!edgeItems.empty());
            TEST_CHECK(!shellItems.empty());

            auto checkInsideViewport = [](const muv::HotboxRect& r, double vw, double vh) {
                const double m = muv::kHotboxViewportEdgeMarginPx;
                return r.w > 0.0 && r.h > 0.0
                    && r.x >= m - 1e-6 && (r.x + r.w) <= vw - m + 1e-6
                    && r.y >= m - 1e-6 && (r.y + r.h) <= vh - m + 1e-6;
            };

            // 1) 正常高度视口（1280x960，中心触发）：下方空间充足，位于径向圆盘正下方且不重叠
            {
                const double cx = 640.0, cy = 260.0, vw = 1280.0, vh = 960.0;
                const muv::HotboxRect protect = muv::radialHotboxProtectRect(cx, cy);
                const muv::HotboxRect r = muv::computeListMenuRect(
                    cx, cy, edgeItems.data(), edgeItems.size(), vw, vh);
                TEST_CHECK(checkInsideViewport(r, vw, vh));
                TEST_CHECK(std::abs(r.y - (cy + muv::kHotboxListGapFromRadialPx)) < 1e-6);
                TEST_CHECK(!muv::hotboxRectsOverlap(r, protect));
            }

            // 2a) 靠底触发（空间不足，1104x780，中心偏下）：自动避让到径向圆盘右侧，不重叠
            {
                const double cx = 500.0, cy = 620.0, vw = 1104.0, vh = 780.0;
                const muv::HotboxRect protect = muv::radialHotboxProtectRect(cx, cy);
                const muv::HotboxRect r = muv::computeListMenuRect(
                    cx, cy, shellItems.data(), shellItems.size(), vw, vh);
                TEST_CHECK(checkInsideViewport(r, vw, vh));
                TEST_CHECK(r.x >= cx + muv::kHotboxRadialProtectRadiusXPx - 1e-6);
                TEST_CHECK(!muv::hotboxRectsOverlap(r, protect));

                // 右侧菜单展开二级子菜单：应向右展开，不压住径向保护区
                int subIdx = -1;
                for (std::size_t i = 0; i < shellItems.size(); ++i) {
                    if (shellItems[i].hasSubmenu()) { subIdx = static_cast<int>(i); break; }
                }
                TEST_CHECK(subIdx >= 0);
                const auto& subParent = shellItems[static_cast<std::size_t>(subIdx)];
                const muv::HotboxRect subR = muv::computeListSubmenuRect(
                    r, cy, subParent.subItems, subParent.subItemCount,
                    vw, vh, muv::kHotboxListSubWidthPx, cx, cy);
                TEST_CHECK(checkInsideViewport(subR, vw, vh));
                TEST_CHECK(!muv::hotboxRectsOverlap(subR, protect));
            }

            // 2b) 靠右下触发（右侧越界）：主菜单翻到径向圆盘左侧，二级子菜单自动翻到更左侧且不压住径向中心
            {
                const double cx = 920.0, cy = 600.0, vw = 1104.0, vh = 780.0;
                const muv::HotboxRect protect = muv::radialHotboxProtectRect(cx, cy);
                const muv::HotboxRect r = muv::computeListMenuRect(
                    cx, cy, shellItems.data(), shellItems.size(), vw, vh);
                TEST_CHECK(checkInsideViewport(r, vw, vh));
                TEST_CHECK(r.x + r.w <= cx - muv::kHotboxRadialProtectRadiusXPx + 1e-6);
                TEST_CHECK(!muv::hotboxRectsOverlap(r, protect));

                int subIdx = -1;
                for (std::size_t i = 0; i < shellItems.size(); ++i) {
                    if (shellItems[i].hasSubmenu()) { subIdx = static_cast<int>(i); break; }
                }
                TEST_CHECK(subIdx >= 0);
                const auto& subParent = shellItems[static_cast<std::size_t>(subIdx)];
                const muv::HotboxRect subR = muv::computeListSubmenuRect(
                    r, cy, subParent.subItems, subParent.subItemCount,
                    vw, vh, muv::kHotboxListSubWidthPx, cx, cy);
                TEST_CHECK(checkInsideViewport(subR, vw, vh));
                TEST_CHECK(subR.x + subR.w <= r.x + 2.0 + 1e-6);
                TEST_CHECK(!muv::hotboxRectsOverlap(subR, protect));
            }

            // 3) 极端矮视口（1104x280）：高度裁减到视口可视高度，不与径向保护区重叠，支持滚动命中
            {
                const double cx = 552.0, cy = 140.0, vw = 1104.0, vh = 280.0;
                const muv::HotboxRect protect = muv::radialHotboxProtectRect(cx, cy);
                const muv::HotboxRect r = muv::computeListMenuRect(
                    cx, cy, shellItems.data(), shellItems.size(), vw, vh);
                const double fullH = muv::computeListMenuHeight(shellItems.data(), shellItems.size());
                TEST_CHECK(fullH > vh);
                TEST_CHECK(checkInsideViewport(r, vw, vh));
                TEST_CHECK(std::abs(r.h - (vh - 2.0 * muv::kHotboxViewportEdgeMarginPx)) < 1e-6);
                TEST_CHECK(!muv::hotboxRectsOverlap(r, protect));

                const double maxScroll = muv::clampListMenuScrollY(1e9, fullH, r.h);
                TEST_CHECK(std::abs(maxScroll - (fullH - r.h)) < 1e-6);
                TEST_CHECK(muv::clampListMenuScrollY(-50.0, fullH, r.h) == 0.0);

                // 滚动到底部后，最后一项「扭曲着色器」应可命中
                const int lastIdx = static_cast<int>(shellItems.size()) - 1;
                const int hitLast = muv::hitTestListMenu(
                    r.x + 20.0, r.y + r.h - muv::kHotboxListPadYPx - 4.0,
                    r, shellItems.data(), shellItems.size(), nullptr, maxScroll);
                TEST_CHECK(hitLast == lastIdx);
            }

            // 4) UVViewport::updateHotboxHover 守卫与绘制顺序静态校验
            const std::string vpSrc = readText(fs::path("src") / "uvui" / "src" / "UVViewport.cpp");
            const std::string hoverBody = extractFnBody(vpSrc, "void UVViewport::updateHotboxHover(const QPointF& pos)", 10000);
            const std::size_t cancelPos = hoverBody.find("dist1 < muv::kHotboxCancelRadiusPx");
            const std::size_t lowerPos = hoverBody.find("hotboxLowerItems_.empty()");
            TEST_CHECK(cancelPos != std::string::npos);
            TEST_CHECK(lowerPos != std::string::npos);
            TEST_CHECK(cancelPos < lowerPos);
            TEST_CHECK(hoverBody.find("shouldKeepRadialSubmenuOnListHover") != std::string::npos);
            TEST_CHECK(hoverBody.find("collapseHotboxSubmenu()") != std::string::npos);
            TEST_CHECK(hoverBody.find("isCursorHeadingTowardListMenu") != std::string::npos);

            // 5) Batch 94 回归：先触发径向二级菜单 -> 再将鼠标移入 hotboxLowerRect_ 自动退出并命中固定菜单项
            {
                // 5a) 固定菜单在正下方：从中心直奔下方 (90° 方向 112px) 应识别为朝向固定菜单，避免提前锁死二级径向菜单
                const double cx = 640.0, cy = 260.0, vw = 1280.0, vh = 960.0;
                const muv::HotboxRect belowRect = muv::computeListMenuRect(
                    cx, cy, edgeItems.data(), edgeItems.size(), vw, vh);
                TEST_CHECK(muv::isCursorHeadingTowardListMenu(cx, cy, cx, cy + 112.0, belowRect));
                TEST_CHECK(!muv::isCursorHeadingTowardListMenu(cx, cy, cx - 112.0, cy - 112.0, belowRect));

                // 5b) 固定菜单在侧边（右侧 / 左侧）：横向划向固定菜单时不提前触发 0°/180° 距离展开
                const muv::HotboxRect rightRect = muv::computeListMenuRect(
                    500.0, 620.0, shellItems.data(), shellItems.size(), 1104.0, 780.0);
                TEST_CHECK(muv::isCursorHeadingTowardListMenu(500.0, 620.0, 612.0, 620.0, rightRect));
                TEST_CHECK(!muv::isCursorHeadingTowardListMenu(500.0, 620.0, 500.0, 508.0, rightRect));

                const muv::HotboxRect leftRect = muv::computeListMenuRect(
                    920.0, 600.0, shellItems.data(), shellItems.size(), 1104.0, 780.0);
                TEST_CHECK(muv::isCursorHeadingTowardListMenu(920.0, 600.0, 808.0, 600.0, leftRect));

                // 5c) 已展开 180° 径向二级菜单（subCenter = cx - 92, cy）后移入右侧固定列表菜单：自动退出二级菜单并命中固定项
                const double subCx = 500.0 - muv::kHotboxSubmenuOffsetPx;
                const double subCy = 620.0;
                const double targetX = rightRect.x + 24.0;
                const double targetY = rightRect.y + muv::kHotboxListPadYPx + muv::kHotboxListRowHeightPx * 0.5;
                TEST_CHECK(!muv::shouldKeepRadialSubmenuOnListHover(subCx, subCy, targetX, targetY, -1));
                const int hitIdx = muv::hitTestListMenu(
                    targetX, targetY, rightRect, shellItems.data(), shellItems.size());
                TEST_CHECK(hitIdx == 0);
                const char* act = muv::resolveListMenuReleaseAction(
                    true, shellItems.data(), shellItems.size(), hitIdx, -1, -1);
                TEST_CHECK(act != nullptr && std::string(act) == "auto_seams");

                // 5d) 已展开 90°「旋转」二级菜单（subCenter = cx, cy + 92，叶子在 0°/180°）后向下移入正下方固定列表菜单：
                //     未命中二级叶子 (-1) 时自动退出二级菜单并命中固定项
                const double rotSubCx = cx;
                const double rotSubCy = cy + muv::kHotboxSubmenuOffsetPx;
                const double belowTargetX = belowRect.x + 24.0;
                const double belowTargetY = belowRect.y + muv::kHotboxListPadYPx + muv::kHotboxListRowHeightPx * 0.5;
                TEST_CHECK(!muv::shouldKeepRadialSubmenuOnListHover(rotSubCx, rotSubCy, belowTargetX, belowTargetY, -1));

                // 5e) 光标仍在二级径向菜单自身取消圆内或有效叶子热区内时，保持二级径向菜单不误退出
                TEST_CHECK(muv::shouldKeepRadialSubmenuOnListHover(subCx, subCy, subCx + 5.0, subCy, -1));
                TEST_CHECK(muv::shouldKeepRadialSubmenuOnListHover(subCx, subCy, subCx - 84.0, subCy, 0));
            }
        }
    }

    // -----------------------------------------------------------------------
    // 原版热盒新布局、自定义热盒 JSON、二级快速拐弯手势与松弛强度持久化单测
    // -----------------------------------------------------------------------
    {
        // 1) 原版热盒 Default 组新布局映射与左下二级子菜单（往左=align_center_u，往下=align_center_v）
        const muv::HotboxGroupSpec& defGrp = muv::hotboxGroupSpec(muv::HotboxGroup::Default);
        const auto checkOriginalDir = [&](double dx, double dy, const char* expectedAction) {
            const char* act = muv::resolveOriginalHotboxReleaseAction(
                true, dx, dy, defGrp.items.data(), defGrp.items.size(), -1, 0.0, 0.0);
            TEST_CHECK(act != nullptr && std::strcmp(act, expectedAction) == 0);
        };
        checkOriginalDir(0.0, -60.0, "align_max_v");      // 上：上对齐
        checkOriginalDir(60.0, -60.0, "straighten_uvs");  // 右上：保持不变（拉直 UV 边）
        checkOriginalDir(60.0, 0.0, "align_max_u");       // 右：右对齐
        checkOriginalDir(60.0, 60.0, "orient_to_edge");   // 右下：按边摆正 UV 壳
        checkOriginalDir(0.0, 60.0, "align_min_v");       // 下：下对齐
        checkOriginalDir(-60.0, 60.0, "align_center_u");  // 左下未展开直接松开：水平中间对齐
        checkOriginalDir(-60.0, 0.0, "align_min_u");      // 左：左对齐
        checkOriginalDir(-60.0, -60.0, "straighten_shell"); // 左上：拉直 UV 壳

        // 左下（索引 5）含二级子菜单：往左(180°) -> align_center_u；往下(90°) -> align_center_v
        const int swIdx = muv::findHotboxHoveredIndex(-60.0, 60.0, defGrp.items.data(), defGrp.items.size());
        TEST_CHECK(swIdx == 5);
        TEST_CHECK(defGrp.items[static_cast<std::size_t>(swIdx)].hasSubmenu());
        TEST_CHECK(defGrp.items[static_cast<std::size_t>(swIdx)].subItemCount == 2);
        const char* swSubLeft = muv::resolveOriginalHotboxReleaseAction(
            true, -60.0, 60.0, defGrp.items.data(), defGrp.items.size(), swIdx, -40.0, 0.0);
        const char* swSubDown = muv::resolveOriginalHotboxReleaseAction(
            true, -60.0, 60.0, defGrp.items.data(), defGrp.items.size(), swIdx, 0.0, 40.0);
        TEST_CHECK(swSubLeft != nullptr && std::strcmp(swSubLeft, "align_center_u") == 0);
        TEST_CHECK(swSubDown != nullptr && std::strcmp(swSubDown, "align_center_v") == 0);
        // 回到一级中心取消区或二级中心取消区均取消
        TEST_CHECK(muv::resolveOriginalHotboxReleaseAction(
            true, 5.0, 5.0, defGrp.items.data(), defGrp.items.size(), swIdx, -40.0, 0.0) == nullptr);
        TEST_CHECK(muv::resolveOriginalHotboxReleaseAction(
            true, -60.0, 60.0, defGrp.items.data(), defGrp.items.size(), swIdx, 5.0, 5.0) == nullptr);

        // 2) Maya 风格 L 形/折线拐弯手势 & 快速直线划动判定
        // 沿左下 (135°) 划出约 56px（peak = -40, +40），再往左拐 24px（cur = -64, +40）-> 立即展开二级菜单
        TEST_CHECK(muv::shouldExpandSubmenuByTurn(135.0f, -40.0, 40.0, -64.0, 40.0));
        // 沿左下 (135°) 划出约 56px，再往下拐 24px（cur = -40, +64）-> 立即展开二级菜单
        TEST_CHECK(muv::shouldExpandSubmenuByTurn(135.0f, -40.0, 40.0, -40.0, 64.0));
        // 距离不足 kHotboxTurnArmDistPx(42px) 不提前展开
        TEST_CHECK(!muv::shouldExpandSubmenuByTurn(135.0f, -20.0, 20.0, -45.0, 20.0));
        // 正反向直退回圆心（-40,+40 -> -20,+20）视为取消而非拐弯
        TEST_CHECK(!muv::shouldExpandSubmenuByTurn(135.0f, -40.0, 40.0, -20.0, 20.0));
        // 快速直线划动（flick）：沿 135° 距离 >= 64px 且速度 >= 0.65 px/ms 立即展开
        TEST_CHECK(muv::shouldExpandSubmenuByFlick(135.0f, -55.0, 55.0, -15.0, 15.0, 20.0));
        // 慢速移动不触发 flick
        TEST_CHECK(!muv::shouldExpandSubmenuByFlick(135.0f, -55.0, 55.0, -2.0, 2.0, 50.0));

#ifdef MUV_HAS_UIPREFS
        // 3) 自定义热盒 JSON 读写、覆盖、损坏回退与恢复默认
        {
            const fs::path tmpCustom = fs::temp_directory_path() / "muv_test_hotbox_custom.json";
            std::error_code ec;
            fs::remove(tmpCustom, ec);
            const QString qCustomPath = QString::fromStdWString(tmpCustom.wstring());

            // 文件不存在时回退默认（loaded == false），且默认左下含 2 个二级项
            bool loaded = true;
            const muvui::CustomHotboxConfig defCfg = muvui::loadCustomHotboxConfig(qCustomPath, &loaded);
            TEST_CHECK(!loaded);
            TEST_CHECK(defCfg.groups[0].items[0].actionId == QStringLiteral("align_max_v"));
            TEST_CHECK(defCfg.groups[0].items[5].subItems.size() == 2);

            // 修改并保存，重新读取应保留自定义动作与二级子菜单
            muvui::CustomHotboxConfig edited = defCfg;
            edited.groups[0].items[0].actionId = QStringLiteral("unfold");
            edited.groups[0].items[0].label = QString::fromUtf8("测试展开");
            edited.groups[0].items[0].subItems.push_back({0.0f, QString::fromUtf8("子松弛"), QStringLiteral("optimize")});
            QString err;
            TEST_CHECK(muvui::saveCustomHotboxConfig(qCustomPath, edited, &err));

            loaded = false;
            const muvui::CustomHotboxConfig reloaded = muvui::loadCustomHotboxConfig(qCustomPath, &loaded);
            TEST_CHECK(loaded);
            TEST_CHECK(reloaded.groups[0].items[0].actionId == QStringLiteral("unfold"));
            TEST_CHECK(reloaded.groups[0].items[0].label == QString::fromUtf8("测试展开"));
            TEST_CHECK(reloaded.groups[0].items[0].subItems.size() == 1);
            TEST_CHECK(reloaded.groups[0].items[0].subItems[0].actionId == QStringLiteral("optimize"));

            // 写入损坏 JSON 时安全回退默认
            {
                std::ofstream ofs(tmpCustom, std::ios::binary | std::ios::trunc);
                ofs << "{ broken json";
            }
            loaded = true;
            const muvui::CustomHotboxConfig fallback = muvui::loadCustomHotboxConfig(qCustomPath, &loaded);
            TEST_CHECK(!loaded);
            TEST_CHECK(fallback.groups[0].items[0].actionId == QStringLiteral("align_max_v"));

            // 重置恢复默认应删除文件
            TEST_CHECK(muvui::resetCustomHotboxConfig(qCustomPath, &err));
            TEST_CHECK(!fs::exists(tmpCustom));
        }

        // 4) UiPrefs 松弛强度（轻/中/强）持久化读写与边界回退
        {
            const fs::path tmpPrefs = fs::temp_directory_path() / "muv_test_relax_strength_prefs.json";
            std::error_code ec;
            fs::remove(tmpPrefs, ec);
            const QString qPrefsPath = QString::fromStdWString(tmpPrefs.wstring());

            // 默认强度应为 2（强）
            UiPrefs defP;
            TEST_CHECK(defP.relaxStrength == 2);

            for (const int lvl : {0, 1, 2}) {
                UiPrefs p;
                p.relaxStrength = lvl;
                QString err;
                TEST_CHECK(uiprefs::save(qPrefsPath, p, &err));
                bool okLoad = false;
                const UiPrefs got = uiprefs::load(qPrefsPath, &okLoad);
                TEST_CHECK(okLoad);
                TEST_CHECK(got.relaxStrength == lvl);
            }
            fs::remove(tmpPrefs, ec);
        }
#endif

        // 5) 优化松弛右键上下文菜单 & 双套热盒统一视觉风格静态校验
        {
            muftest::beginSection("Unified hotbox visual style & relax context menu");
            const std::string tkH = readText(fs::path("src") / "uvui" / "src" / "UVToolkit.h");
            const std::string tkCpp = readText(fs::path("src") / "uvui" / "src" / "UVToolkit.cpp");
            TEST_CHECK(tkH.find("relaxStrengthBtns_") == std::string::npos);
            TEST_CHECK(tkH.find("optimizeBtn_") != std::string::npos);
            TEST_CHECK(tkCpp.find("松弛强度:") == std::string::npos);
            TEST_CHECK(tkCpp.find("Qt::CustomContextMenu") != std::string::npos);
            TEST_CHECK(tkCpp.find("QActionGroup") != std::string::npos);
            TEST_CHECK(tkCpp.find("轻（保留手调形状）") != std::string::npos);
            TEST_CHECK(tkCpp.find("中（均衡）") != std::string::npos);
            TEST_CHECK(tkCpp.find("强（一次到位，默认）") != std::string::npos);
            TEST_CHECK(tkCpp.find("右键切换强度") != std::string::npos);

            const std::string vpSrc = readText(fs::path("src") / "uvui" / "src" / "UVViewport.cpp");
            const std::string drawBody = extractFnBody(vpSrc, "void UVViewport::drawHotbox(QPainter& painter) const", 12000);
            TEST_CHECK(!drawBody.empty());
            TEST_CHECK(drawBody.find("isMaya") == std::string::npos);
            TEST_CHECK(drawBody.find("drawEllipse(center, radius, radius)") == std::string::npos);
            TEST_CHECK(drawBody.find("drawRadialButton") != std::string::npos);
            TEST_CHECK(drawBody.find("isCutAction") != std::string::npos);
            TEST_CHECK(drawBody.find("0x46, 0x7B, 0xA0") != std::string::npos);
            TEST_CHECK(drawBody.find("0x79, 0xA8, 0xC6") != std::string::npos);
            TEST_CHECK(drawBody.find("0x3A, 0x3A, 0x3A") != std::string::npos);
            TEST_CHECK(drawBody.find("0xD9, 0x77, 0x57") != std::string::npos);
        }

        // 6) 批次 99：Maya 2020 热盒剩余零散实用项全部点亮与映射校验（10 笔刷 + 8 持久选择约束仍灰显）
        {
            muftest::beginSection("Batch 99 Maya 2020 Hotbox remaining practical items enabled");
            const auto uvList = muv::mayaShiftLowerMenu(muv::MayaHotboxMode::Uv);
            const auto shellList = muv::mayaShiftLowerMenu(muv::MayaHotboxMode::UvShell);
            const auto edgeList = muv::mayaShiftLowerMenu(muv::MayaHotboxMode::Edge);

            // 下方列表剩余 3 项已点亮
            TEST_CHECK(uvList[11].enabled && std::strcmp(uvList[11].actionId, "delete_uvs") == 0);
            TEST_CHECK(shellList[13].enabled && std::strcmp(shellList[13].labelUtf8, u8"捕捉和堆叠壳") == 0
                       && std::strcmp(shellList[13].actionId, "snap_and_stack_shells") == 0);
            TEST_CHECK(shellList[9].hasSubmenu() && shellList[9].subItemCount == 6
                       && shellList[9].subItems[5].enabled
                       && std::strcmp(shellList[9].subItems[5].labelUtf8, u8"朝向目标") == 0
                       && std::strcmp(shellList[9].subItems[5].actionId, "orient_to_target") == 0);

            // 径向二级：捕捉/排布/展开/映射
            const muv::RadialMenuSpec b99UvMenu = muv::mayaShiftHotboxMenu(muv::MayaHotboxMode::Uv);
            const muv::RadialMenuSpec b99ShellMenu = muv::mayaShiftHotboxMenu(muv::MayaHotboxMode::UvShell);
            const muv::RadialMenuSpec b99VertMenu = muv::mayaShiftHotboxMenu(muv::MayaHotboxMode::Vertex);
            const muv::RadialMenuSpec b99CtrlMenu = muv::mayaCtrlHotboxMenu();

            // 捕捉二级：捕捉和堆叠 / 捕捉到一起
            TEST_CHECK(b99UvMenu.items[0].subItems[0].enabled && std::strcmp(b99UvMenu.items[0].subItems[0].actionId, "snap_and_stack_shells") == 0);
            TEST_CHECK(b99UvMenu.items[0].subItems[1].enabled && std::strcmp(b99UvMenu.items[0].subItems[1].actionId, "snap_together") == 0);
            // 排布二级：沿 U / 沿 V
            TEST_CHECK(b99UvMenu.items[5].subItems[1].enabled && std::strcmp(b99UvMenu.items[5].subItems[1].actionId, "layout_u") == 0);
            TEST_CHECK(b99UvMenu.items[5].subItems[2].enabled && std::strcmp(b99UvMenu.items[5].subItems[2].actionId, "layout_v") == 0);
            // 展开二级：沿 U / 沿 V
            TEST_CHECK(b99UvMenu.items[6].subItems[1].enabled && std::strcmp(b99UvMenu.items[6].subItems[1].actionId, "unfold_u") == 0);
            TEST_CHECK(b99UvMenu.items[6].subItems[2].enabled && std::strcmp(b99UvMenu.items[6].subItems[2].actionId, "unfold_v") == 0);
            // 映射二级：基于法线的映射
            TEST_CHECK(b99ShellMenu.items[0].subItems[2].enabled && std::strcmp(b99ShellMenu.items[0].subItems[2].actionId, "proj_normal") == 0);
            // 顶点模式：创建 UV 壳
            TEST_CHECK(b99VertMenu.items[1].enabled && std::strcmp(b99VertMenu.items[1].labelUtf8, u8"创建 UV 壳") == 0
                       && std::strcmp(b99VertMenu.items[1].actionId, "create_uv_shell") == 0);

            // Ctrl+右键选择转换与扩缩细分：全部一级与二级叶子均已点亮且 actionId 非空
            for (std::size_t i = 0; i < b99CtrlMenu.itemCount; ++i) {
                const muv::RadialItemSpec& it = b99CtrlMenu.items[i];
                TEST_CHECK(it.enabled);
                if (it.hasSubmenu()) {
                    for (std::size_t j = 0; j < it.subItemCount; ++j) {
                        TEST_CHECK(it.subItems[j].enabled);
                        TEST_CHECK(it.subItems[j].actionId != nullptr && isHandledToolkitId(it.subItems[j].actionId));
                    }
                } else {
                    TEST_CHECK(it.actionId != nullptr && isHandledToolkitId(it.actionId));
                }
            }

            // 确认 10 个笔刷工具与 8 个持久选择约束仍为灰显
            for (std::size_t j = 0; j < edgeList[0].subItemCount; ++j) {
                if (!edgeList[0].subItems[j].isSeparator) {
                    TEST_CHECK(!edgeList[0].subItems[j].enabled);
                }
            }
            for (std::size_t j = 0; j < edgeList[6].subItemCount; ++j) {
                TEST_CHECK(!edgeList[6].subItems[j].enabled);
            }

            // 面板异步守卫包含新增全部写 UV 动作
            const std::string asyncSlice = extractFnBody(panelSrc, "const bool mutatingDuringAsync =", 2000);
            TEST_CHECK(asyncSlice.find("\"snap_and_stack_shells\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"snap_together\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"delete_uvs\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"orient_to_target\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"layout_u\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"layout_v\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"unfold_u\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"unfold_v\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"proj_normal\"") != std::string::npos);
            TEST_CHECK(asyncSlice.find("\"create_uv_shell\"") != std::string::npos);
        }

        // 7) 批次 102：统一多功能变换框、+/- 调轴长钳制与输入框保护、有 UV 象限 UDIM 统计
        {
            muftest::beginSection("Batch 102 unified transform box, gizmo scale & UDIM tile occupancy");

            // 7.1) +/- 轴长缩放钳制与步进
            TEST_CHECK(std::fabs(muvui::clampGizmoScale(0.1f) - 0.5f) < 1e-5f);
            TEST_CHECK(std::fabs(muvui::clampGizmoScale(5.0f) - 2.5f) < 1e-5f);
            TEST_CHECK(std::fabs(muvui::clampGizmoScale(std::numeric_limits<float>::quiet_NaN()) - 1.0f) < 1e-5f);
            TEST_CHECK(std::fabs(muvui::stepGizmoScale(1.0f, 1) - 1.25f) < 1e-5f);
            TEST_CHECK(std::fabs(muvui::stepGizmoScale(1.0f, -1) - 0.75f) < 1e-5f);
            TEST_CHECK(std::fabs(muvui::stepGizmoScale(2.5f, 1) - 2.5f) < 1e-5f);
            TEST_CHECK(std::fabs(muvui::stepGizmoScale(0.5f, -1) - 0.5f) < 1e-5f);

            // 7.2) +/- 快捷键匹配（主键盘 =/+/-、小键盘 KeypadModifier、焦点在输入框时不抢占）
#ifdef MUV_HAS_UIPREFS
            TEST_CHECK(muvui::matchGizmoScaleKey(Qt::Key_Equal, Qt::NoModifier, false) == 1);
            TEST_CHECK(muvui::matchGizmoScaleKey(Qt::Key_Plus, Qt::ShiftModifier, false) == 1);
            TEST_CHECK(muvui::matchGizmoScaleKey(Qt::Key_Plus, Qt::KeypadModifier, false) == 1);
            TEST_CHECK(muvui::matchGizmoScaleKey(Qt::Key_Minus, Qt::NoModifier, false) == -1);
            TEST_CHECK(muvui::matchGizmoScaleKey(Qt::Key_Minus, Qt::KeypadModifier, false) == -1);
            // 焦点在 QLineEdit / QAbstractSpinBox 时禁止抢占
            TEST_CHECK(muvui::matchGizmoScaleKey(Qt::Key_Plus, Qt::NoModifier, true) == 0);
            TEST_CHECK(muvui::matchGizmoScaleKey(Qt::Key_Minus, Qt::KeypadModifier, true) == 0);
            TEST_CHECK(muvui::matchGizmoScaleKey(Qt::Key_Equal, Qt::NoModifier, true) == 0);
            // Ctrl / Alt 组合不触发
            TEST_CHECK(muvui::matchGizmoScaleKey(Qt::Key_Plus, Qt::ControlModifier, false) == 0);
            TEST_CHECK(muvui::matchGizmoScaleKey(Qt::Key_Minus, Qt::AltModifier, false) == 0);

            // UiPrefs gizmo_scale 持久化与钳制
            const fs::path tmpPrefs = fs::temp_directory_path() / "muv_test_batch102_prefs.json";
            std::error_code ec;
            fs::remove(tmpPrefs, ec);
            const QString qPrefsPath = QString::fromUtf8(tmpPrefs.u8string().c_str());
            UiPrefs p;
            p.gizmoScale = 1.75;
            QString err;
            TEST_CHECK(uiprefs::save(qPrefsPath, p, &err));
            bool okLoad = false;
            const UiPrefs got = uiprefs::load(qPrefsPath, &okLoad);
            TEST_CHECK(okLoad);
            TEST_CHECK(std::fabs(got.gizmoScale - 1.75) < 1e-6);
            TEST_CHECK(got.showGizmo);
            TEST_CHECK(got.showTransformBox);
            fs::remove(tmpPrefs, ec);

            // 批次 104：show_transform_box 与 show_gizmo 独立持久化且互不干扰
            {
                const fs::path tmpDecouple = fs::temp_directory_path() / "muv_test_batch104_prefs.json";
                fs::remove(tmpDecouple, ec);
                const QString qDecouplePath = QString::fromUtf8(tmpDecouple.u8string().c_str());

                UiPrefs p1;
                p1.showTransformBox = true;
                p1.showGizmo = false;
                TEST_CHECK(uiprefs::save(qDecouplePath, p1, &err));
                bool ok1 = false;
                const UiPrefs g1 = uiprefs::load(qDecouplePath, &ok1);
                TEST_CHECK(ok1);
                TEST_CHECK(g1.showTransformBox);
                TEST_CHECK(!g1.showGizmo);

                UiPrefs p2;
                p2.showTransformBox = false;
                p2.showGizmo = true;
                TEST_CHECK(uiprefs::save(qDecouplePath, p2, &err));
                bool ok2 = false;
                const UiPrefs g2 = uiprefs::load(qDecouplePath, &ok2);
                TEST_CHECK(ok2);
                TEST_CHECK(!g2.showTransformBox);
                TEST_CHECK(g2.showGizmo);
                fs::remove(tmpDecouple, ec);
            }
#endif

            // 7.3) collectOccupiedUdimTiles：精确统计有 UV 分布的整数象限，边界 [0,1]^2 不误判，幽灵 UV 过滤
            muv::Mesh m;
            // 面 0: [0, 1] x [0, 1] -> 仅 (0, 0)
            m.uvs.push_back(muv::Vec2{0.0f, 0.0f});
            m.uvs.push_back(muv::Vec2{1.0f, 0.0f});
            m.uvs.push_back(muv::Vec2{1.0f, 1.0f});
            m.uvs.push_back(muv::Vec2{0.0f, 1.0f});
            // 面 1: [1.2, 1.8] x [0.2, 0.8] -> (1, 0)
            m.uvs.push_back(muv::Vec2{1.2f, 0.2f});
            m.uvs.push_back(muv::Vec2{1.8f, 0.2f});
            m.uvs.push_back(muv::Vec2{1.8f, 0.8f});
            m.uvs.push_back(muv::Vec2{1.2f, 0.8f});
            // 面 2: 跨边界 [1.5, 2.5] x [1.2, 1.8] -> (1, 1) 与 (2, 1)
            m.uvs.push_back(muv::Vec2{1.5f, 1.2f});
            m.uvs.push_back(muv::Vec2{2.5f, 1.2f});
            m.uvs.push_back(muv::Vec2{2.5f, 1.8f});
            m.uvs.push_back(muv::Vec2{1.5f, 1.8f});
            // 幽灵 UV 顶点（未在 faces 中引用），不应进入统计
            m.uvs.push_back(muv::Vec2{5.5f, 5.5f});

            for (std::uint32_t f = 0; f < 3; ++f) {
                muv::Face fc;
                fc.firstCorner = f * 4;
                fc.cornerCount = 4;
                m.faces.push_back(fc);
                for (std::uint32_t k = 0; k < 4; ++k) {
                    muv::Corner c;
                    c.vertex = f * 4 + k;
                    c.uv = f * 4 + k;
                    m.corners.push_back(c);
                }
            }

            const auto tiles = muv::collectOccupiedUdimTiles(m);
            TEST_CHECK(tiles.size() == 4);
            TEST_CHECK((tiles[0] == muv::UdimTileCoord{0, 0}));
            TEST_CHECK((tiles[1] == muv::UdimTileCoord{1, 0}));
            TEST_CHECK((tiles[2] == muv::UdimTileCoord{1, 1}));
            TEST_CHECK((tiles[3] == muv::UdimTileCoord{2, 1}));

            // 空网格返回空
            muv::Mesh emptyMesh;
            TEST_CHECK(muv::collectOccupiedUdimTiles(emptyMesh).empty());
        }
    }
}
