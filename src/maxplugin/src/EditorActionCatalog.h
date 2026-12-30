#pragma once

// Phase 6：CUI / 快捷键动作清单（纯数据，不依赖 3ds Max SDK，便于单元测试）。
//
// 动作 ID 会写入 ActionTable 并随 CUI / .KBD 配置持久化：
// 已发布 ID 不得修改或复用，新动作只能追加在枚举末尾。
// 动作文本 / 描述均为 UTF-8 字面量，注册时由 EditorActions 转成 SDK MSTR。

#include <vector>

namespace muvmax {

/// 动作 ID（表内唯一）。
enum EditorActionId : int {
    // ---- 批次 28 已发布（1..43）：ID 与顺序不可改动 ----
    kActOpenEditor = 1,
    kActRefreshSelected,
    kActPushToMax,

    // 选择层级 1/2/3/4
    kActModeVertex,
    kActModeEdge,
    kActModeFace,
    kActModeIsland,

    // 工具模式 Q/W/E/R
    kActToolSelect,
    kActToolMove,
    kActToolRotate,
    kActToolScale,

    // 选区操作
    kActSelectAll,
    kActInvert,
    kActSelectClear,
    kActGrow,
    kActShrink,
    kActSimilarFaces,
    kActSelectBoundary,
    kActSelectFlipped,
    kActSelectEdgeLoop,
    kActSelectShortestPath,
    kActSelectHardEdges,

    // 核心 UV 操作
    kActUnfold,
    kActPack,
    kActCut,
    kActSew,
    kActMoveSew,
    kActSplitUvs,
    kActMergeUvs,
    kActAutoSeams,
    kActProjPlanarAuto,
    kActProjBox,

    // 视图
    kActFrameAll,
    kActViewGrid,
    kActViewFaces,
    kActViewWire,
    kActViewBorders,
    kActViewIsolate,
    kActViewChecker,
    kActCheckerNextStyle,
    kActViewDim,
    kActFaceFill3d,
    kActShowSeams3d,

    // ---- 批次 30 追加（44..105）：覆盖工具箱与面板其余动作 ----

    // 接缝 / 拓扑
    kActSmartSewSmall,
    kActCutByAngle,
    kActCutBySmoothGroup,
    kActCutByMaterial,

    // 展开 / 整理
    kActRelax,
    kActStraightenEdges,
    kActStraightenShell,
    kActOrientAuto,
    kActOrientU,
    kActOrientV,
    kActUnitize,
    kActPin,
    kActUnpin,
    kActUnpinAll,

    // 对齐 / 分布 / 吸附
    kActAlignMinU,
    kActAlignCenterU,
    kActAlignMaxU,
    kActAlignMinV,
    kActAlignCenterV,
    kActAlignMaxV,
    kActLinearAlign,
    kActDistributeU,
    kActDistributeV,
    kActAlignShellsToShell,
    kActSnapShellsAdjacent,
    kActSnapGrid,
    kActSnapPixel,

    // 变换
    kActRot90Ccw,
    kActRot90Cw,
    kActRot180,
    kActRotateCustom,
    kActFlipU,
    kActFlipV,

    // UDIM
    kActUdimLeft,
    kActUdimRight,
    kActUdimUp,
    kActUdimDown,
    kActDistributeUdim,
    kActUdimCopy,

    // 纹素密度 / 排布
    kActGetDensity,
    kActSetDensity,
    kActStack,
    kActNormalize,

    // 投影
    kActProjPlanarX,
    kActProjPlanarY,
    kActProjPlanarZ,
    kActProjCylindrical,
    kActProjSpherical,

    // 场景 / 通道
    kActPullFromMax,
    kActChannelNew,
    kActChannelCopy,
    kActOpenNativeUVWs,

    // 面板 / 背景 / 帮助
    kActCheckerSettings,
    kActBgImageOpen,
    kActBgImageRepeat,
    kActBgImageUdim,
    kActBgImageClear,
    kActExportSnapshot,
    kActExportWireSnapshot,
    kActHelpHotkeys,
    kActHelpAbout,
    kActExitEditor,

    // ---- 批次 33 追加（106..111）：边线对齐（沿目标边界 / 曲线贴合 + 3D 比例松弛） ----
    kActEdgeAlignPickTarget,
    kActEdgeAlignClearTarget,
    kActEdgeAlignTopBottom,
    kActEdgeAlignFour,
    kActEdgeAlignDialog,
    kActEdgeAlignToggleOverlay,

    // ---- 批次 34 追加（112..113）：撤回 / 前进 ----
    kActUndo,
    kActRedo,

    // ---- 批次 35 追加（114）：右键热盒开关 ----
    kActHotboxToggle,

    // ---- 批次 55 追加（115..116）：手动接缝切换 / 清除 ----
    kActToggleSeam,
    kActClearSeams,

    // ---- 批次 61 追加（117）：按选中边对齐孤岛 ----
    kActOrientToEdge,

    // ---- 批次 63 追加（118）：选择重叠面 ----
    kActSelectOverlap,

    // ---- 批次 66 追加（119）：TD 偏差着色热力图 ----
    kActToggleTdHeatmap = 119,

    // ---- 批次 67 追加（120）：批量移动并缝合（Multi-Stitch）----
    // 注：枚举保持严格升序、不复用已发布 ID。
    kActMultiStitch = 120,

    // ---- 批次 70 追加（121）：一键还原初始 UV ----
    kActRevertAllEdits = 121,

    // ---- 批次 74 追加（122..127）：边约束 H/V/清除、锁定 UV、清空/删除通道、拾取模型贴图到背景 ----
    kActConstrainEdgeH = 122,
    kActConstrainEdgeV = 123,
    kActClearEdgeConstraints = 124,
    kActLockUvToggle = 125,
    kActChannelClear = 126,
    kActBgImagePickModel = 127,

    // ---- 批次 87 追加（128..133）：Maya 热盒第 1 批轻量实用功能 ----
    kActInvertPin = 128,
    kActResetUi = 129,
    kActGatherShells = 130,
    kActStackOrientShells = 131,
    kActUnstackShells = 132,
    kActRandomizeShells = 133,

    // ---- 批次 88 追加（134..137）：Maya 热盒第 2 批中等复杂度实用功能 ----
    kActStraightenBorder = 134,
    kActStackSimilarShells = 135,
    kActCycleUvs = 136,
    kActMeasurePixelDistance = 137,

    // ---- 批次 90 追加（138..140）：Maya 热盒第 3 批（匹配 UV / 对称 / 映射边界） ----
    kActMatchUvs = 138,
    kActSymmetrizeUvs = 139,
    kActMapBorder = 140,

    // ---- 批次 99 追加（141..162）：Maya 热盒零散实用项补齐 ----
    kActSnapAndStackShells = 141,
    kActSnapTogether = 142,
    kActDeleteUvs = 143,
    kActOrientToTarget = 144,
    kActLayoutU = 145,
    kActLayoutV = 146,
    kActUnfoldU = 147,
    kActUnfoldV = 148,
    kActProjNormal = 149,
    kActSelectContainedEdges = 150,
    kActSelectEdgeRing = 151,
    kActSelectEdgePerimeter = 152,
    kActGrowLoop = 153,
    kActShrinkLoop = 154,
    kActSelectUvPerimeter = 155,
    kActSelectUvEdgeLoop = 156,
    kActSelectFacePath = 157,
    kActSelectContainedFaces = 158,
    kActSelectConnectedFaces = 159,
    kActSelectFacePerimeter = 160,
    kActSelectVertexPerimeter = 161,
    kActCreateUvShell = 162,
};

/// 单个动作的静态描述。
struct EditorActionDef {
    int id;
    const char* text;        ///< 菜单 / 按钮 / 快捷键列表显示名
    const char* description; ///< 提示与 CUI 描述
    bool toggle;             ///< 是否可勾选（CUI 显示按下/勾选状态）
};

/// 动作定义表（按 ID 严格升序）。
const std::vector<EditorActionDef>& editorActionDefs();

/// 该动作对应的工具箱 / 面板动作 ID（由 UVEditorPanel::triggerToolkitAction 处理）。
/// 返回 nullptr 表示由插件层特殊分派（打开编辑器、刷新、Q/W/E/R 工具、3D面亮 / 3D切线开关）。
const char* editorActionToolkitId(int actionId);

} // namespace muvmax
