#include "EditorActionCatalog.h"

#include <cstring>

namespace muvmax {

const std::vector<EditorActionDef>& editorActionDefs()
{
    static const std::vector<EditorActionDef> kDefs = {
        // ---- 1..43：批次 28 已发布，文本保持稳定 ----
        {kActOpenEditor, u8"打开 UV 编辑器", u8"显示并激活 MaxUVEditor 独立窗口", false},
        {kActRefreshSelected, u8"刷新选中对象 UV", u8"重新读取当前选中对象的 UV 并刷新编辑器", false},
        {kActPushToMax, u8"写回 UV 到 3ds Max", u8"把编辑器中的 UV 写回选中对象（进入原生撤销栈）", false},

        {kActModeVertex, u8"选择层级：点 [1]", u8"切换 UV 选择层级为顶点", false},
        {kActModeEdge, u8"选择层级：边 [2]", u8"切换 UV 选择层级为边", false},
        {kActModeFace, u8"选择层级：面 [3]", u8"切换 UV 选择层级为面", false},
        {kActModeIsland, u8"选择层级：孤岛 [4]", u8"切换 UV 选择层级为 UV 壳（孤岛）", false},

        {kActToolSelect, u8"工具：选择 [Q]", u8"切换为选择工具，不移动 UV", false},
        {kActToolMove, u8"工具：移动 [W]", u8"切换为移动工具", false},
        {kActToolRotate, u8"工具：旋转 [E]", u8"切换为旋转工具", false},
        {kActToolScale, u8"工具：缩放 [R]", u8"切换为缩放工具", false},

        {kActSelectAll, u8"全选", u8"选择当前层级下的全部 UV 元素", false},
        {kActInvert, u8"反选", u8"反转当前 UV 选区", false},
        {kActSelectClear, u8"清除选择", u8"清空当前 UV 选区", false},
        {kActGrow, u8"扩大选区", u8"按相邻关系扩大当前选区", false},
        {kActShrink, u8"缩小选区", u8"按相邻关系缩小当前选区", false},
        {kActSimilarFaces, u8"选择相似面", u8"按形状 / 面积相似度选择面", false},
        {kActSelectBoundary, u8"选择边界边", u8"选择 UV 边界（开放边）", false},
        {kActSelectFlipped, u8"选择翻转面", u8"选择 UV 朝向被翻转的面", false},
        {kActSelectEdgeLoop, u8"选择循环边", u8"沿四边形拓扑选择连续边链", false},
        {kActSelectShortestPath, u8"选择最短路径", u8"在两个边之间选择最短路径", false},
        {kActSelectHardEdges, u8"选择硬边", u8"按接缝角度阈值选择硬边", false},

        {kActUnfold, u8"自动展开（展平）", u8"按当前算法对选中 UV 孤岛展平并打包", false},
        {kActPack, u8"自动打包", u8"把 UV 孤岛重新排布到 0-1 象限", false},
        {kActCut, u8"切开（切缝）", u8"沿接缝 / 选中边切开 UV", false},
        {kActSew, u8"缝合", u8"焊接选中 UV 边界顶点", false},
        {kActMoveSew, u8"移动并缝合", u8"把一条 UV 边界边移动并缝合到另一条", false},
        {kActSplitUvs, u8"拆分点", u8"拆分选中 UV 顶点", false},
        {kActMergeUvs, u8"焊接点", u8"焊接选中 UV 顶点", false},
        {kActAutoSeams, u8"一键智能切缝", u8"按角度自动标记接缝、切开并展平", false},
        {kActProjPlanarAuto, u8"平面投影（自动）", u8"按最佳轴向做平面投影", false},
        {kActProjBox, u8"自动 6 向投影", u8"按盒式 6 向自动投影", false},

        {kActFrameAll, u8"框选全部（Frame All）", u8"缩放视口以显示全部 UV", false},

        {kActViewGrid, u8"视图：背景网格", u8"开关 UV 视口背景网格", true},
        {kActViewFaces, u8"视图：面填充", u8"开关 UV 视口面填充", true},
        {kActViewWire, u8"视图：线框", u8"开关 UV 视口线框", true},
        {kActViewBorders, u8"视图：边界加粗", u8"加粗显示 UV 壳边界", true},
        {kActViewIsolate, u8"视图：孤立", u8"仅显示选中的 UV 孤岛", true},
        {kActViewChecker, u8"视图：棋盘格", u8"开关 UV 视口棋盘格背景", true},
        {kActCheckerNextStyle, u8"棋盘格：下一套样式", u8"在已开启的棋盘格中循环切换样式", false},
        {kActViewDim, u8"视图：暗化背景贴图", u8"暗化背景贴图 / 棋盘格以便看清 UV", true},
        {kActFaceFill3d, u8"3D面亮（3D 视口选中面高亮）", u8"开关 3D 视口中选中面的高亮填充", true},
        {kActShowSeams3d, u8"3D切线（3D 表面 UV 切线）", u8"开关 3D 模型表面绿色 UV 切线显示", true},

        // ---- 44..105：批次 30 追加 ----

        // 接缝 / 拓扑
        {kActSmartSewSmall, u8"切缝：合并碎壳", u8"把相邻的小 UV 壳合并（智能缝合）", false},
        {kActCutByAngle, u8"切缝：按角度切", u8"按接缝角度阈值标记硬边并切开 UV", false},
        {kActCutBySmoothGroup, u8"切缝：按平滑组切", u8"沿平滑组边界切开 UV", false},
        {kActCutByMaterial, u8"切缝：按材质 ID 切", u8"沿材质 ID 边界切开 UV", false},

        // 展开 / 整理
        {kActRelax, u8"展开：优化松弛", u8"对选中 UV 孤岛执行 ARAP 松弛", false},
        {kActStraightenEdges, u8"展开：拉直 UV 边", u8"拉直选中的 UV 边", false},
        {kActStraightenShell, u8"展开：拉直 UV 壳", u8"拉直选中 UV 壳", false},
        {kActOrientAuto, u8"展开：一键摆正", u8"自动把选中 UV 壳旋转到轴对齐", false},
        {kActOrientU, u8"展开：摆正水平", u8"把选中 UV 壳的主轴摆正到水平方向", false},
        {kActOrientV, u8"展开：摆正垂直", u8"把选中 UV 壳的主轴摆正到垂直方向", false},
        {kActUnitize, u8"展开：单面归一化", u8"把每个 UV 面单独归一到 0-1", false},
        {kActPin, u8"钉住：钉住选中 UV", u8"固定选中 UV 顶点，不被展平 / 松弛移动", false},
        {kActUnpin, u8"钉住：取消钉住", u8"取消选中 UV 顶点的钉住状态", false},
        {kActUnpinAll, u8"钉住：清除全部", u8"清除所有 UV 顶点的钉住状态", false},

        // 对齐 / 分布 / 吸附
        {kActAlignMinU, u8"对齐：左对齐 (Min U)", u8"把选中 UV 壳对齐到选区最小 U", false},
        {kActAlignCenterU, u8"对齐：水平居中 (Center U)", u8"把选中 UV 壳对齐到选区水平中心", false},
        {kActAlignMaxU, u8"对齐：右对齐 (Max U)", u8"把选中 UV 壳对齐到选区最大 U", false},
        {kActAlignMinV, u8"对齐：底对齐 (Min V)", u8"把选中 UV 壳对齐到选区最小 V", false},
        {kActAlignCenterV, u8"对齐：垂直居中 (Center V)", u8"把选中 UV 壳对齐到选区垂直中心", false},
        {kActAlignMaxV, u8"对齐：顶对齐 (Max V)", u8"把选中 UV 壳对齐到选区最大 V", false},
        {kActLinearAlign, u8"对齐：拉直线", u8"把选中 UV 顶点拉直成一条直线", false},
        {kActDistributeU, u8"分布：水平均匀分布", u8"把选中 UV 壳在水平方向均匀分布", false},
        {kActDistributeV, u8"分布：垂直均匀分布", u8"把选中 UV 壳在垂直方向均匀分布", false},
        {kActAlignShellsToShell, u8"对齐：壳对齐壳", u8"按 UV 壳形状把选中壳对齐到活动壳", false},
        {kActSnapShellsAdjacent, u8"对齐：壳紧贴排布", u8"把选中 UV 壳紧贴相邻壳排布", false},
        {kActSnapGrid, u8"吸附：吸附网格", u8"把选中 UV 吸附到网格步长", false},
        {kActSnapPixel, u8"吸附：吸附像素", u8"把选中 UV 吸附到像素网格", false},

        // 变换
        {kActRot90Ccw, u8"变换：逆时针 90°", u8"把选中 UV 逆时针旋转 90°", false},
        {kActRot90Cw, u8"变换：顺时针 90°", u8"把选中 UV 顺时针旋转 90°", false},
        {kActRot180, u8"变换：旋转 180°", u8"把选中 UV 旋转 180°", false},
        {kActRotateCustom, u8"变换：旋转（自由角度）", u8"按工具箱的旋转角度旋转选中 UV", false},
        {kActFlipU, u8"变换：水平翻转", u8"把选中 UV 沿 U 方向翻转", false},
        {kActFlipV, u8"变换：垂直翻转", u8"把选中 UV 沿 V 方向翻转", false},

        // UDIM
        {kActUdimLeft, u8"UDIM：向左移动 (-U)", u8"把选中 UV 移到左侧相邻 UDIM 象限", false},
        {kActUdimRight, u8"UDIM：向右移动 (+U)", u8"把选中 UV 移到右侧相邻 UDIM 象限", false},
        {kActUdimUp, u8"UDIM：向上移动 (+V)", u8"把选中 UV 移到上方相邻 UDIM 象限", false},
        {kActUdimDown, u8"UDIM：向下移动 (-V)", u8"把选中 UV 移到下方相邻 UDIM 象限", false},
        {kActDistributeUdim, u8"UDIM：分发到多象限", u8"把选中 UV 壳从 1001 起依次分发到多个 UDIM 象限", false},
        {kActUdimCopy, u8"UDIM：复制到下一象限", u8"复制选中 UV 壳到右侧相邻 UDIM（写回时克隆对应几何面）", false},

        // 纹素密度 / 排布
        {kActGetDensity, u8"密度：获取纹素密度", u8"读取选中 UV 的当前纹素密度并送到工具箱", false},
        {kActSetDensity, u8"密度：应用纹素密度", u8"按工具箱的目标密度统一缩放选中 UV 壳", false},
        {kActStack, u8"排布：堆叠 UV 壳", u8"把选中 UV 壳按形状堆叠到同一位置", false},
        {kActNormalize, u8"排布：归一化 0-1", u8"把选中 UV 缩放进 0-1 象限", false},

        // 投影
        {kActProjPlanarX, u8"投影：平面 X", u8"沿 X 轴做平面投影", false},
        {kActProjPlanarY, u8"投影：平面 Y", u8"沿 Y 轴做平面投影", false},
        {kActProjPlanarZ, u8"投影：平面 Z", u8"沿 Z 轴做平面投影", false},
        {kActProjCylindrical, u8"投影：柱面投影", u8"把选中面做柱面投影", false},
        {kActProjSpherical, u8"投影：球面投影", u8"把选中面做球面投影", false},

        // 场景 / 通道
        {kActPullFromMax, u8"场景：从 Max 读取", u8"提示场景同步会自动刷新当前对象 UV", false},
        {kActChannelNew, u8"通道：新建 UV 通道", u8"在选中对象上新建 UV 映射通道", false},
        {kActChannelCopy, u8"通道：复制当前 UV 通道", u8"把当前 UV 通道复制到另一个映射通道", false},
        {kActOpenNativeUVWs, u8"场景：打开 Max 原生 Edit UVWs", u8"打开 3ds Max 自带的 UV 编辑窗口", false},

        // 面板 / 背景 / 帮助
        {kActCheckerSettings, u8"面板：棋盘格设置", u8"打开棋盘格样式与尺寸设置", false},
        {kActBgImageOpen, u8"背景：打开背景贴图", u8"选择一张图片作为 UV 视口背景", false},
        {kActBgImageRepeat, u8"背景：平铺背景贴图", u8"设置平铺背景贴图的重复次数", false},
        {kActBgImageUdim, u8"背景：UDIM 背景贴图", u8"为多个 UDIM 象限选择背景贴图", false},
        {kActBgImageClear, u8"背景：清除背景贴图", u8"移除 UV 视口背景贴图", false},
        {kActExportSnapshot, u8"面板：导出 UV 快照", u8"把当前 UV 视口导出为图片", false},
        {kActExportWireSnapshot, u8"面板：导出线框快照", u8"按参数导出纯线框 UV 快照", false},
        {kActHelpHotkeys, u8"帮助：快捷键说明", u8"显示编辑器快捷键与鼠标操作说明", false},
        {kActHelpAbout, u8"帮助：关于", u8"显示 MaxUVEditor 版本与基本信息", false},
        {kActExitEditor, u8"面板：关闭 UV 编辑器窗口", u8"关闭 UV 编辑器窗口（不退出 3ds Max）", false},

        // ---- 106..111：批次 33 追加（边线对齐） ----
        {kActEdgeAlignPickTarget, u8"边线对齐：拾取对齐目标", u8"把当前选中 UV 壳（无选区时整个模型）的边界轮廓设为对齐目标", false},
        {kActEdgeAlignClearTarget, u8"边线对齐：清除对齐目标", u8"清除已拾取的对齐目标轮廓与参考线", false},
        {kActEdgeAlignTopBottom, u8"边线对齐：执行上下对齐", u8"把选中 UV 壳的上下边线对齐到目标轮廓并做 3D 比例松弛", false},
        {kActEdgeAlignFour, u8"边线对齐：一键四边对齐", u8"把选中 UV 壳的上下左右四边铺满目标轮廓", false},
        {kActEdgeAlignDialog, u8"边线对齐：对齐与松弛对话框", u8"打开边线对齐与松弛设置对话框（对齐方式 / 模式 / 曲线匹配 / 松弛）", false},
        {kActEdgeAlignToggleOverlay, u8"边线对齐：显示参考线", u8"显示或隐藏目标轮廓参考线覆盖层", true},

        // ---- 112..113：批次 34 追加（撤回 / 前进） ----
        {kActUndo, u8"编辑：撤回", u8"撤回上一步 UV 编辑（独立宿主走本地历史，3ds Max 内调用原生撤销）", false},
        {kActRedo, u8"编辑：前进", u8"重新执行被撤回的 UV 编辑（独立宿主走本地历史，3ds Max 内调用原生重做）", false},

        // ---- 114：批次 35 追加（右键热盒） ----
        {kActHotboxToggle, u8"视图：右键热盒", u8"开启或关闭 UV 视口右键放射标记菜单（热盒）", true},

        // ---- 115..116：批次 55 追加（手动接缝切换 / 清除） ----
        {kActToggleSeam, u8"切缝：切换接缝", u8"将选中边在接缝与非接缝之间切换（不拆开 UV 顶点）", false},
        {kActClearSeams, u8"切缝：清除接缝", u8"清除选中边（无选区时清除全部）的接缝标记", false},

        // ---- 117：批次 61 追加（按选中边对齐孤岛） ----
        {kActOrientToEdge, u8"展开：按边摆正", u8"在边模式下按选中参考边将所属 UV 孤岛刚体旋转对齐到最近坐标轴", false},

        // ---- 118：批次 63 追加（选择重叠面） ----
        {kActSelectOverlap, u8"选择重叠面", u8"检测并选择 UV 空间中存在 2D 重叠的面", false},
        {kActToggleTdHeatmap, u8"TD 偏差着色", u8"切换纹素密度偏差热力图（蓝 = 偏糊需放大 / 绿 = 达标 / 红 = 偏密需缩小）", false},
        {kActMultiStitch, u8"批量缝合", u8"边模式下一次框选多组接缝边，按孤岛分组刚体对齐后批量焊合并清除接缝", false},
        {kActRevertAllEdits, u8"编辑：还原初始 UV", u8"一键将当前对象及通道的 UV 还原到加载时的初始基线（单次可撤销提交）", false},

        // ---- 122..127：批次 74 追加（边约束 H/V/清除、锁定 UV、清空通道、拾取模型贴图到背景） ----
        {kActConstrainEdgeH, u8"约束：水平约束边 (H)", u8"对选中 UV 边设置水平约束（青色高亮），自动展开与优化松弛时保持水平对齐", false},
        {kActConstrainEdgeV, u8"约束：垂直约束边 (V)", u8"对选中 UV 边设置垂直约束（蓝色高亮），自动展开与优化松弛时保持垂直对齐", false},
        {kActClearEdgeConstraints, u8"约束：清除边约束", u8"清除选中边的 H/V 约束（未选约束边时清除全部边约束）", false},
        {kActLockUvToggle, u8"锁定模型 UV", u8"锁定当前已载入对象的 UV 显示与编辑快照，取消 Max 选择时不清空视口", true},
        {kActChannelClear, u8"通道：删除 / 清空通道", u8"删除指定 UV 通道（Channel 2+）或经二次确认清空 Channel 1 UV 坐标", false},
        {kActBgImagePickModel, u8"视图：拾取模型贴图到背景", u8"从当前模型材质的 Diffuse/BaseColor 槽位提取贴图并加载为 UV 视口背景", false},

        // ---- 128..133：批次 87 追加（Maya 热盒第 1 批 6 项轻量实用功能） ----
        {kActInvertPin, u8"钉住：反转固定", u8"对当前选区 UV（无选区时对全部 UV）将固定/钉住状态取反", false},
        {kActResetUi, u8"面板：重置 UV 编辑器 UI", u8"经确认后将 prefs.json 各项 UI 偏好恢复默认、窗口重置为 1104x780 并居中（不修改 UV 数据）", false},
        {kActGatherShells, u8"排布：聚集壳", u8"将选中的多个 UV 壳（无选区时对全部壳）纯平移靠拢到整体中心附近（保留旋转与比例）", false},
        {kActStackOrientShells, u8"排布：堆叠并定向壳", u8"先对选中 UV 壳执行朝向摆正，再堆叠对齐中心与边界（单条撤销）", false},
        {kActUnstackShells, u8"排布：取消堆叠壳", u8"将中心重叠或包围盒高度重合的选中 UV 壳按小间距水平/网格摊开（不改变壳内形状与比例）", false},
        {kActRandomizeShells, u8"排布：随机化壳", u8"对选中 UV 壳（无选区时对全部壳）施加小幅度可复现平移偏移与微旋转", false},

        // ---- 134..137：批次 88 追加（Maya 热盒第 2 批 4 项中等复杂度实用功能） ----
        {kActStraightenBorder, u8"展开：拉直边界", u8"识别选中 UV 壳外边界边环并按水平/垂直主方向拉直，内部点轻微松弛过渡（单条撤销）", false},
        {kActStackSimilarShells, u8"排布：堆叠相似壳", u8"按拓扑相似度与 3D 面积/长宽比容差分组，将相似 UV 壳刚体对齐叠放，异形壳保持不动（单条撤销）", false},
        {kActCycleUvs, u8"修改：循环 UV", u8"在面模式下将选中多边形面的 UV 顶点索引整体轮转一格（不改变几何顶点顺序，单条撤销）", false},
        {kActMeasurePixelDistance, u8"测量：测量像素距离", u8"在点模式选中 2 个 UV 顶点或边模式选中 1 条边，按当前贴图/TD 分辨率显示 ΔU/ΔV/总像素距离（只读）", false},

        // ---- 138..140：批次 90 追加（Maya 热盒第 3 批：匹配 UV / 对称 / 映射边界） ----
        {kActMatchUvs, u8"对齐：匹配 UV", u8"在选中 UV 点/面/壳中将距离在容差内的 UV 顶点成对对齐到同一平均坐标或固定参考点（单条撤销）", false},
        {kActSymmetrizeUvs, u8"修改：对称 UV", u8"基于选中 UV 的中心 U 轴镜像配对并对称化对应 UV 坐标，支持点/面模式与单侧/双侧选区（单条撤销）", false},
        {kActMapBorder, u8"展开：映射边界", u8"将选中 UV 壳（无选区时全部壳）的外边界环按弧长比例映射到 [0,1] 方形边界并对内部点做松弛过渡（单条撤销）", false},

        // ---- 141..162：批次 99 追加（Maya 热盒零散实用项补齐） ----
        {kActSnapAndStackShells, u8"排布：捕捉和堆叠壳", u8"以选中参考壳中心为锚点将多个选中 UV 壳刚体平移叠合对齐（单条撤销，幂等）", false},
        {kActSnapTogether, u8"对齐：捕捉到一起", u8"将选中的多个 UV 壳按最近顶点对纯刚体平移捕捉贴合在一起（单条撤销，幂等）", false},
        {kActDeleteUvs, u8"修改：删除 UV", u8"在 UV 点/面模式下安全分离共享 UV 或清理选中面 UV 并压缩悬空索引（不破坏 3D 几何）", false},
        {kActOrientToTarget, u8"排布：朝向目标", u8"使选中 UV 壳朝向当前参考边目标轴或最大参考壳主方向对齐（单条撤销，幂等）", false},
        {kActLayoutU, u8"排布：沿 U 方向排布", u8"仅沿 U 轴紧致排列选中 UV 壳，V 坐标严格保持不变（单条撤销）", false},
        {kActLayoutV, u8"排布：沿 V 方向排布", u8"仅沿 V 轴紧致排列选中 UV 壳，U 坐标严格保持不变（单条撤销）", false},
        {kActUnfoldU, u8"展开：沿 U 方向展开", u8"单轴约束展开（仅更新 U 坐标，锁定 V 不变并保留钉住与边约束保护）", false},
        {kActUnfoldV, u8"展开：沿 V 方向展开", u8"单轴约束展开（仅更新 V 坐标，锁定 U 不变并保留钉住与边约束保护）", false},
        {kActProjNormal, u8"投影：基于法线的映射", u8"按选中面平均 3D 法线建立正交基底执行平面投影（自动规避退化零法线）", false},
        {kActSelectContainedEdges, u8"选择：到包含的边", u8"切换到边模式并仅选中完全包含在当前选区内的 UV 边", false},
        {kActSelectEdgeRing, u8"选择：到环形边", u8"切换到边模式并沿当前选区关联边扩展平行环形边（Edge Ring）", false},
        {kActSelectEdgePerimeter, u8"选择：到边周长", u8"切换到边模式并选中当前选区的外周长边界边", false},
        {kActGrowLoop, u8"选择：沿循环方向扩大", u8"沿当前选区的循环边/面带方向单步向外扩大选区", false},
        {kActShrinkLoop, u8"选择：沿循环方向收缩", u8"沿当前选区的循环边/面带两端单步向内收缩选区", false},
        {kActSelectUvPerimeter, u8"选择：到 UV 周长", u8"切换到点模式并选中当前选区外周长上的 UV 顶点", false},
        {kActSelectUvEdgeLoop, u8"选择：到 UV 循环边", u8"切换到点模式并选中当前选区所在循环边的全部 UV 顶点", false},
        {kActSelectFacePath, u8"选择：到面路径", u8"切换到面模式并在选中面之间沿共享 UV 边最短路径选中面带", false},
        {kActSelectContainedFaces, u8"选择：到包含的面", u8"切换到面模式并仅选中所有角点/边均在当前选区内的面", false},
        {kActSelectConnectedFaces, u8"选择：到连接面", u8"切换到面模式并选中与当前选区共享 UV 顶点的所有连接面", false},
        {kActSelectFacePerimeter, u8"选择：到面周长", u8"切换到面模式并选中当前选区覆盖面集中外围一圈的面", false},
        {kActSelectVertexPerimeter, u8"选择：到顶点周长", u8"切换到点模式并选中当前选区外周长上的顶点", false},
        {kActCreateUvShell, u8"切缝：创建 UV 壳", u8"按当前选中顶点、边或面的关联面外边界切开独立为新 UV 壳（单条撤销）", false},
    };
    return kDefs;
}

const char* editorActionToolkitId(int actionId)
{
    struct Mapping {
        int id;
        const char* toolkitId;
    };
    static const Mapping kMappings[] = {
        {kActPushToMax, "push_to_max"},
        {kActModeVertex, "mode_vertex"},
        {kActModeEdge, "mode_edge"},
        {kActModeFace, "mode_face"},
        {kActModeIsland, "mode_island"},

        {kActSelectAll, "select_all"},
        {kActInvert, "invert"},
        {kActSelectClear, "select_clear"},
        {kActGrow, "grow"},
        {kActShrink, "shrink"},
        {kActSimilarFaces, "similar_faces"},
        {kActSelectBoundary, "select_boundary"},
        {kActSelectFlipped, "select_flipped"},
        {kActSelectEdgeLoop, "select_edge_loop"},
        {kActSelectShortestPath, "select_shortest_path"},
        {kActSelectHardEdges, "select_hard_edges"},

        {kActUnfold, "unfold"},
        {kActPack, "pack"},
        {kActCut, "cut"},
        {kActSew, "sew"},
        {kActMoveSew, "move_sew"},
        {kActSplitUvs, "split_uvs"},
        {kActMergeUvs, "merge_uvs"},
        {kActAutoSeams, "auto_seams"},
        {kActProjPlanarAuto, "proj_planar_auto"},
        {kActProjBox, "proj_box"},

        {kActFrameAll, "frame"},
        {kActViewGrid, "view_grid"},
        {kActViewFaces, "view_faces"},
        {kActViewWire, "view_wire"},
        {kActViewBorders, "view_borders"},
        {kActViewIsolate, "view_isolate"},
        {kActViewChecker, "view_checker"},
        {kActCheckerNextStyle, "checker_next_style"},
        {kActViewDim, "view_dim"},

        {kActSmartSewSmall, "smart_sew_small"},
        {kActCutByAngle, "cut_by_angle"},
        {kActCutBySmoothGroup, "cut_by_sg"},
        {kActCutByMaterial, "cut_by_mat"},

        {kActRelax, "optimize"},
        {kActStraightenEdges, "straighten_uvs"},
        {kActStraightenShell, "straighten_shell"},
        {kActOrientAuto, "orient_auto"},
        {kActOrientU, "orient_u"},
        {kActOrientV, "orient_v"},
        {kActUnitize, "unitize"},
        {kActPin, "pin_uvs"},
        {kActUnpin, "unpin_uvs"},
        {kActUnpinAll, "unpin_all"},

        {kActAlignMinU, "align_min_u"},
        {kActAlignCenterU, "align_center_u"},
        {kActAlignMaxU, "align_max_u"},
        {kActAlignMinV, "align_min_v"},
        {kActAlignCenterV, "align_center_v"},
        {kActAlignMaxV, "align_max_v"},
        {kActLinearAlign, "linear_align"},
        {kActDistributeU, "distribute_u"},
        {kActDistributeV, "distribute_v"},
        {kActAlignShellsToShell, "align_shells_to_shell"},
        {kActSnapShellsAdjacent, "snap_shells_adjacent"},
        {kActSnapGrid, "snap_grid"},
        {kActSnapPixel, "snap_pixel"},

        {kActRot90Ccw, "rot90_ccw"},
        {kActRot90Cw, "rot90"},
        {kActRot180, "rot180"},
        {kActRotateCustom, "rot_custom"},
        {kActFlipU, "flip_u"},
        {kActFlipV, "flip_v"},

        {kActUdimLeft, "udim_left"},
        {kActUdimRight, "udim_right"},
        {kActUdimUp, "udim_up"},
        {kActUdimDown, "udim_down"},
        {kActDistributeUdim, "distribute_udim"},
        {kActUdimCopy, "udim_copy"},

        {kActGetDensity, "get_density"},
        {kActSetDensity, "set_density"},
        {kActStack, "stack"},
        {kActNormalize, "normalize"},

        {kActProjPlanarX, "proj_planar_x"},
        {kActProjPlanarY, "proj_planar_y"},
        {kActProjPlanarZ, "proj_planar_z"},
        {kActProjCylindrical, "proj_cyl_auto"},
        {kActProjSpherical, "proj_sphere"},

        {kActPullFromMax, "pull_from_max"},
        {kActChannelNew, "channel_new"},
        {kActChannelCopy, "channel_copy"},
        {kActOpenNativeUVWs, "open_native_max"},

        {kActCheckerSettings, "checker_settings"},
        {kActBgImageOpen, "bg_image_open"},
        {kActBgImageRepeat, "bg_image_repeat"},
        {kActBgImageUdim, "bg_image_udim"},
        {kActBgImageClear, "bg_image_clear"},
        {kActExportSnapshot, "export_snapshot"},
        {kActExportWireSnapshot, "export_wire_snapshot"},
        {kActHelpHotkeys, "help_hotkeys"},
        {kActHelpAbout, "help_about"},
        {kActExitEditor, "exit_app"},

        {kActEdgeAlignPickTarget, "edge_align_pick_target"},
        {kActEdgeAlignClearTarget, "edge_align_clear_target"},
        {kActEdgeAlignTopBottom, "edge_align_top_bottom"},
        {kActEdgeAlignFour, "edge_align_four"},
        {kActEdgeAlignDialog, "edge_align_dialog"},
        {kActEdgeAlignToggleOverlay, "edge_align_toggle_overlay"},

        {kActUndo, "undo"},
        {kActRedo, "redo"},
        {kActHotboxToggle, "hotbox_toggle"},
        {kActToggleSeam, "toggle_seam"},
        {kActClearSeams, "clear_seams"},
        {kActOrientToEdge, "orient_to_edge"},
        {kActSelectOverlap, "select_overlap"},
        {kActToggleTdHeatmap, "toggle_td_heatmap"},
        {kActMultiStitch, "multi_stitch"},
        {kActRevertAllEdits, "revert_all_edits"},
        {kActConstrainEdgeH, "constrain_edge_h"},
        {kActConstrainEdgeV, "constrain_edge_v"},
        {kActClearEdgeConstraints, "clear_edge_constraints"},
        {kActLockUvToggle, "lock_uv_toggle"},
        {kActChannelClear, "channel_clear"},
        {kActBgImagePickModel, "bg_image_pick_model"},
        {kActInvertPin, "invert_pin"},
        {kActResetUi, "reset_ui"},
        {kActGatherShells, "gather_shells"},
        {kActStackOrientShells, "stack_orient_shells"},
        {kActUnstackShells, "unstack_shells"},
        {kActRandomizeShells, "randomize_shells"},
        {kActStraightenBorder, "straighten_border"},
        {kActStackSimilarShells, "stack_similar_shells"},
        {kActCycleUvs, "cycle_uvs"},
        {kActMeasurePixelDistance, "measure_pixel_distance"},
        {kActMatchUvs, "match_uvs"},
        {kActSymmetrizeUvs, "symmetrize_uvs"},
        {kActMapBorder, "map_border"},
        {kActSnapAndStackShells, "snap_and_stack_shells"},
        {kActSnapTogether, "snap_together"},
        {kActDeleteUvs, "delete_uvs"},
        {kActOrientToTarget, "orient_to_target"},
        {kActLayoutU, "layout_u"},
        {kActLayoutV, "layout_v"},
        {kActUnfoldU, "unfold_u"},
        {kActUnfoldV, "unfold_v"},
        {kActProjNormal, "proj_normal"},
        {kActSelectContainedEdges, "select_contained_edges"},
        {kActSelectEdgeRing, "select_edge_ring"},
        {kActSelectEdgePerimeter, "select_edge_perimeter"},
        {kActGrowLoop, "grow_loop"},
        {kActShrinkLoop, "shrink_loop"},
        {kActSelectUvPerimeter, "select_uv_perimeter"},
        {kActSelectUvEdgeLoop, "select_uv_edge_loop"},
        {kActSelectFacePath, "select_face_path"},
        {kActSelectContainedFaces, "select_contained_faces"},
        {kActSelectConnectedFaces, "select_connected_faces"},
        {kActSelectFacePerimeter, "select_face_perimeter"},
        {kActSelectVertexPerimeter, "select_vertex_perimeter"},
        {kActCreateUvShell, "create_uv_shell"},
    };
    for (const Mapping& m : kMappings) {
        if (m.id == actionId) {
            return m.toolkitId;
        }
    }
    return nullptr;
}

} // namespace muvmax
