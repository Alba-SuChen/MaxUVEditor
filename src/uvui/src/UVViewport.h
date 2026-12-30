#pragma once

#include <QElapsedTimer>
#include <QImage>
#include <QOpenGLFunctions_3_3_Core>
#include <QOpenGLWidget>
#include <QPoint>
#include <QPointF>
#include <QString>
#include <QTimer>
#include <QVector4D>

#include <cstdint>
#include <functional>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

#include "CheckerTexture.h"
#include "HotboxCustomConfig.h"
#include "HotboxPolicy.h"
#include "ViewCamera2D.h"
#include "muv/EdgeAlign.h"
#include "muv/Mesh.h"
#include "muv/Packing.h"
#include "muv/Picking.h"
#include "muv/RenderData.h"
#include "muv/Seams.h"
#include "muv/Selection.h"
#include "muv/SubObjectMap.h"
#include "muv/TexelDensity.h"
#include "muv/Topology.h"
#include "muv/Unwrap.h"
#include "muv/UvEdit.h"
#include "muv/UvOps.h"
#include "muv/UvTools.h"

class QContextMenuEvent;
class QFocusEvent;
class QHideEvent;
class QOpenGLShaderProgram;
class QPainter;

/// UV 视口：OpenGL 3.3 Core 硬件渲染的 2D UV 画布 + Phase 4 交互系统。
/// 渲染（Phase 3）：位置 / 选区状态 / 热力 VBO + 面填充 / 普通边 / 接缝边 EBO + 4 种着色模式。
/// 交互（Phase 4）：
///  - 可编辑工作副本 shared_ptr<muv::Mesh>；拖拽直接改 uvs 后走 updateUvVertices 局部上传；
///  - 拓扑 / 均匀网格拾取（点选、框选、孤立岛、边 Loop/Ring）；
///  - 选区状态缓冲用于面高亮，覆盖层（VBO 动态三角形）绘制粗选中边、顶点圆点、拉框与 2D 移动操纵器；
///  - 操纵器：中心自由移动 / U 轴约束 / V 轴约束，吸附步长可开关（按住 Ctrl 临时反转吸附状态）；
///  - 拖拽结束调用 EditHandler(before, after) 提交编辑（Max 侧写入撤销栈），选区变化调用 SelectionHandler。
class UVViewport : public QOpenGLWidget, protected QOpenGLFunctions_3_3_Core {
    Q_OBJECT

public:
    /// 面填充着色模式（数值与工具栏下拉框索引一致）。
    enum class ShadeMode {
        Flat = 0,     ///< 半透明纯色
        Texture = 1,  ///< 材质漫反射贴图（程序化棋盘格）
        HeatArea = 2, ///< 面积拉伸热力图（蓝压缩 / 绿正常 / 红拉伸）
        HeatAngle = 3, ///< 角度变形热力图（绿保角 / 红扭曲）
        HeatTd = 4    ///< 纹素密度偏差热力图（蓝偏糊需放大 / 绿达标 / 红偏密需缩小）
    };

    /// 2D 变换操纵器模式：选择（不显示操纵器） / 移动 / 缩放 / 旋转 / 统一多功能变换框。
    enum class TransformMode {
        Move = 0,    ///< 中心自由移动 + U / V 轴移动
        Scale = 1,   ///< 中心等比缩放 + U / V 轴单向缩放
        Rotate = 2,  ///< 绕枢轴旋转圆环
        Select = 3,  ///< 仅选择（无操纵器，左键仅点选 / 框选）
        Unified = 4  ///< 统一多功能变换框（同时集成移动 / 旋转 / 缩放手柄）
    };

    /// 2D 操纵器手柄。
    enum class GizmoHandle {
        None = 0,
        Center = 1,         ///< 移动：自由移动（缩放模式见 ScaleUniform）
        AxisU = 2,          ///< 移动：仅 U 方向
        AxisV = 3,          ///< 移动：仅 V 方向
        ScaleUniform = 4,   ///< 缩放：中心等比
        ScaleU = 5,         ///< 缩放：U 方向
        ScaleV = 6,         ///< 缩放：V 方向
        Rotate = 7,         ///< 旋转：绕枢轴圆环 / 旋转角柄
        ScaleCornerTL = 8,  ///< 统一变换框：左上角缩放
        ScaleCornerTR = 9,  ///< 统一变换框：右上角缩放
        ScaleCornerBR = 10, ///< 统一变换框：右下角缩放
        ScaleCornerBL = 11, ///< 统一变换框：左下角缩放
        ScaleLeft = 12,     ///< 统一变换框：左边中点 U 向缩放
        ScaleRight = 13,    ///< 统一变换框：右边中点 U 向缩放
        ScaleTop = 14,      ///< 统一变换框：上边中点 V 向缩放
        ScaleBottom = 15    ///< 统一变换框：下边中点 V 向缩放
    };

    /// 交互修饰键位掩码（鼠标事件与脚本 API 共用）。
    enum ModifierBits {
        ModNone = 0,
        ModCtrl = 1,  ///< 点选：切换；边循环：Ring（与 Alt 组合）
        ModShift = 2, ///< 累加
        ModAlt = 4    ///< 边模式：Loop
    };

    using EditHandler =
        std::function<void(const std::vector<muv::Vec2>& before, const std::vector<muv::Vec2>& after)>;
    using LivePreviewHandler = std::function<void(const std::vector<muv::Vec2>& current)>;
    using SelectionHandler = std::function<void(muv::SelMode mode, const muv::Selection& selection)>;
    using SelectionUndoHandler =
        std::function<void(const muv::Selection& before, const muv::Selection& after)>;

    explicit UVViewport(QWidget* parent = nullptr);
    ~UVViewport() override;

    /// 设置工作副本；preserveView=true 时保留相机与（尺寸兼容的）选区（场景刷新 / 撤销回读用）。
    void setMesh(std::shared_ptr<muv::Mesh> mesh, bool preserveView = false);
    std::shared_ptr<const muv::Mesh> mesh() const { return mesh_; }
    std::shared_ptr<muv::Mesh> editableMesh() const { return mesh_; }

    bool showGrid() const { return showGrid_; }
    int gridSubdivisions() const { return gridSubdivisions_; }
    bool showUdim() const { return showUdim_; }
    bool showTransformBox() const { return showTransformBox_; }
    bool showGizmo() const { return showGizmo_; }
    float gizmoScale() const { return gizmoScale_; }
    bool showMultiTileBg() const { return showMultiTileBg_; }
    bool showBorders() const { return showBorders_; }
    bool isolateSelection() const { return isolate_; }
    bool showChecker() const { return showChecker_; }
    /// 棋盘格背景：每 0-1 象限的基础格数（默认 8）与对比强度 [0,1]。
    int checkerCells() const { return checkerCells_; }
    float checkerStrength() const { return checkerStrength_; }
    void setCheckerCells(int cells);
    void setCheckerStrength(float strength);
    /// 参考棋盘格测试图样式（5 种）：切换后重新生成基础贴图并重绘。
    CheckerStyle checkerStyle() const { return checkerStyle_; }
    void setCheckerStyle(CheckerStyle style);
    /// 棋盘格平铺倍率（U/V 方向，0.1..64，默认 1）；与基础格数相乘决定实际格数。
    float checkerTilingU() const { return checkerTilingU_; }
    float checkerTilingV() const { return checkerTilingV_; }
    void setCheckerTiling(float u, float v);
    /// 暗化背景贴图 / 棋盘格（与参考实现的深色半透明遮罩等价）。
    bool checkerDim() const { return dimBackground_; }
    void setCheckerDim(bool on);
    /// 背景贴图：加载图片并在 0-1 象限内（按象限重复平铺）显示；clear 后恢复纯色底。
    bool hasBackgroundImage() const { return !bgImage_.isNull() || bgTexture_ != 0; }
    bool backgroundImageEnabled() const { return bgEnabled_ && (bgTexture_ != 0 || !bgImage_.isNull()); }
    QSize backgroundImageSize() const { return bgImage_.size(); }
    void setBackgroundImageEnabled(bool on);
    bool setBackgroundImage(const QString& path);
    /// 背景贴图模式：单象限（0-1）/ 所有 UDIM 象限重复同一张图 / 按 UDIM 编号文件逐象限加载。
    enum class BackgroundMode { Single = 0, RepeatAll = 1, UdimFiles = 2 };
    /// 所有 UDIM 象限重复显示同一张图。
    bool setBackgroundRepeat(const QString& path);
    /// 按 UDIM 命名约定逐象限加载：<base>.<1001+iu+iv*10>.<ext>（从所选文件名推断 base / 扩展名）。
    /// loadedTiles 返回实际找到的象限贴图数量；一个都没找到时返回 false。
    bool setBackgroundUdimFiles(const QString& path, int* loadedTiles = nullptr);
    BackgroundMode backgroundMode() const { return bgMode_; }
    int backgroundTilesU() const { return bgTilesU_; }
    int backgroundTilesV() const { return bgTilesV_; }
    QString backgroundPath() const { return bgPath_; }
    void clearBackgroundImage();
    /// 导出当前视口帧缓冲（含网格 / 线框 / 覆盖层与操纵器）为 PNG。
    bool saveSnapshot(const QString& path);
    bool showFaces() const { return showFaces_; }
    bool showWireframe() const { return showWire_; }
    ShadeMode shadeMode() const { return shadeMode_; }
    const muv::ViewCamera2D& camera() const { return camera_; }

    /// 选区状态缓冲（每 UV 顶点一个 float；面 / 孤岛模式下选中面的 UV 顶点为 1）。
    const std::vector<float>& vertexStates() const { return vertexStates_; }
    /// 当前渲染缓冲的 CPU 镜像（诊断 / 单元测试用）。
    const muv::RenderBuffers& renderBuffers() const { return buffers_; }

    // ---- Phase 4 选择 / 交互状态查询 ----
    muv::SelMode selMode() const { return selection_.mode; }
    const muv::Selection& selection() const { return selection_; }
    const muv::UvTopology& topology() const { return topology_; }
    bool hasSelection() const { return !selection_.empty(); }
    std::size_t selectionCount() const { return selection_.count(); }
    /// 选区枢轴（所选 UV 顶点平均坐标；无选区返回 (0,0)）。
    muv::Vec2 selectionPivot() const;
    bool editable() const { return editable_; }
    /// 钉住的 UV 顶点（变换 / 拖拽不移动它们）；返回本次操作影响的顶点数。
    int pinSelectedUvs();
    int unpinSelectedUvs();
    int unpinAllUvs();
    int invertPinnedUvs();
    int pinnedCount() const;
    bool isPinned(std::uint32_t uv) const;
    /// 钉住掩码（每 UV 顶点 0/1），供边线对齐等核心工具读取。
    const std::vector<std::uint8_t>& pinnedMask() const { return pinned_; }
    /// 追加钉住指定 UV 顶点（越界忽略），返回新增数量。
    int addPinnedUvs(const std::vector<std::uint32_t>& uvs);

    // ---- RizomUV 风格边约束（水平 H / 垂直 V） ----
    /// 对当前选中 UV 边（边模式选中的边，或点模式下两端点均被选中的边）设置 H/V 约束；返回受影响边数。
    int setSelectedEdgeConstraint(muv::EdgeConstraintAxis axis);
    /// 清除选中边的约束；若无选中边带约束（或无选区）则清除全部边约束。clearedAll 输出是否为全清。
    int clearEdgeConstraints(bool* clearedAll = nullptr);
    int edgeConstraintCount() const { return static_cast<int>(edgeConstraints_.size()); }
    muv::EdgeConstraintAxis edgeConstraintFor(std::uint32_t uvA, std::uint32_t uvB) const;
    /// 导出当前 UV 边约束列表（供 optimizeRelaxUv 使用）。
    std::vector<muv::EdgeConstraint> collectEdgeConstraintsUv() const;
    /// 将当前 UV 边约束映射为 3D 顶点对列表（供 unwrapUv 使用及展平后回映）。
    std::vector<muv::EdgeConstraint> collectEdgeConstraints3d() const;
    /// 根据 3D 顶点对约束列表回映到当前 mesh_ 的 UV 边。
    void restoreEdgeConstraintsFrom3d(const std::vector<muv::EdgeConstraint>& constraints3d);
    /// 导出当前 seam + 钉住标记为可持久化 ASCII 串（写入场景对象用户属性 / 偏好）。
    std::string exportUvMarkers() const;
    /// 从持久化串恢复 seam + 钉住标记（换对象 / 重开面板时调用）；非法串或越界项静默忽略。
    void restoreUvMarkers(const std::string& encoded);

    // ---- 撤回 / 前进（独立宿主本地历史；Max 场景模式使用原生撤销，禁用本地栈） ----
    /// 开启 / 关闭本地历史栈（关闭时清空）。场景模式下由面板关闭，避免与 Max 原生撤销双栈。
    void setHistoryEnabled(bool enabled);
    bool historyEnabled() const { return historyEnabled_; }
    bool canUndo() const { return historyEnabled_ && historyPos_ > 0; }
    bool canRedo() const { return historyEnabled_ && historyPos_ + 1 < history_.size(); }
    /// 撤回 / 前进到上一步 / 下一步完整状态（UV、拓扑、接缝、钉住、选区）；成功返回 true。
    bool undo();
    bool redo();
    /// 清空历史并以当前网格作为唯一状态。
    void clearHistory();
    std::size_t historySize() const { return history_.size(); }
    std::size_t historyPosition() const { return historyPos_; }

    // ---- 右键热盒（放射标记菜单，支持方案 1 原版与方案 2 Maya 2020 版） ----
    /// 热盒总开关（默认开启；关闭后右键恢复普通行为）。
    bool hotboxEnabled() const { return hotboxEnabled_; }
    void setHotboxEnabled(bool on);
    muv::HotboxScheme hotboxScheme() const { return hotboxScheme_; }
    void setHotboxScheme(muv::HotboxScheme scheme);
    void setOriginalHotboxConfig(const muvui::CustomHotboxConfig& config);
    const muvui::CustomHotboxConfig& originalHotboxConfig() const { return originalHotboxConfig_; }
    bool hotboxActive() const { return hotboxActive_; }
    bool hotboxSubmenuActive() const { return hotboxActive_ && hotboxSubParent_ >= 0; }
    /// 当前热盒标题 / 高亮项动作 ID / 项数（诊断与脚本验收用；未打开时标题与动作返回空、项数为 0）。
    QString hotboxTitle() const;
    QString hotboxSubmenuTitle() const;
    QString hotboxHoveredAction() const;
    int hotboxHoveredIndex() const { return hotboxActive_ ? hotboxHovered_ : -1; }
    int hotboxSubHoveredIndex() const { return hotboxSubmenuActive() ? hotboxSubHovered_ : -1; }
    int hotboxItemCount() const { return hotboxActive_ ? static_cast<int>(hotboxItems_.size()) : 0; }
    int hotboxLowerItemCount() const { return hotboxActive_ ? static_cast<int>(hotboxLowerItems_.size()) : 0; }
    int hotboxLowerHoveredIndex() const { return hotboxActive_ ? hotboxLowerHovered_ : -1; }
    int hotboxLowerSubHoveredIndex() const { return (hotboxActive_ && hotboxLowerSubParent_ >= 0) ? hotboxLowerSubHovered_ : -1; }
    muv::HotboxToggleState hotboxToggleState() const;
    QPointF hotboxCenter() const { return hotboxCenter_; }
    QPointF hotboxSubCenter() const { return hotboxSubCenter_; }
    QPointF hotboxCursor() const { return hotboxCursor_; }
    /// 取消当前热盒（不触发任何菜单项）；工具栏 / 菜单关闭热盒时调用。
    void cancelHotbox();
    /// 边线对齐参考轮廓覆盖层：设置 / 清除目标轮廓与显示开关（不改变 UV 数据）。
    void setTargetOverlay(const muv::TargetUvProfile& profile, bool visible = true);
    void clearTargetOverlay();
    void setTargetOverlayVisible(bool on);
    bool hasTargetOverlay() const { return !targetOverlay_.empty(); }
    bool targetOverlayVisible() const { return targetOverlayVisible_; }
    const muv::TargetUvProfile& targetOverlay() const { return targetOverlay_; }
    /// 软选择：选区周边按半径衰减参与变换（权重平方衰减）。
    void setSoftSelection(bool on, float radius);
    bool softSelection() const { return softEnabled_; }
    float softRadius() const { return softRadius_; }
    bool snapEnabled() const { return snapEnabled_; }
    float snapStep() const { return snapStep_; }
    bool snapUseGridSubdivisions() const { return snapUseGridSubdiv_; }
    float effectiveGridSnapStep() const;
    std::uint32_t snapTargets() const { return snapTargets_; }
    int snapPixelResolution() const { return snapPixelRes_; }
    bool draggingGizmo() const { return dragHandle_ != GizmoHandle::None; }
    bool isInteracting() const { return dragHandle_ != GizmoHandle::None || pressPending_ || rubberActive_; }
    GizmoHandle activeGizmoHandle() const { return dragHandle_; }
    GizmoHandle hoverGizmoHandle() const { return hoverHandle_; }
    TransformMode transformMode() const { return transformMode_; }
    /// 切换变换操纵器（选择 / 移动 / 缩放 / 旋转），触发重绘。
    void setTransformMode(TransformMode mode);
    void setTransformModeIndex(int index);
    bool rubberBandActive() const { return rubberActive_; }
    float pickToleranceWorld() const;
    /// 最近一次绘制的覆盖层三角形（x,y,r,g,b,a 交错；诊断 / 测试用）。
    const std::vector<float>& overlayVertices() const { return overlayData_; }
    const std::vector<muv::Vec2>& lastEditBefore() const { return lastEditBefore_; }
    const std::vector<muv::Vec2>& lastEditAfter() const { return lastEditAfter_; }

public slots:
    void setShowGrid(bool on);
    void setGridSubdivisions(int subdivisions);
    void setShowChecker(bool on);
    void setShowFaces(bool on);
    void setShowWireframe(bool on);
    /// 加粗高亮 UV 壳边界边（UV 空间只被一个面使用的边）。
    void setShowBorders(bool on);
    /// 显示 / 隐藏 UDIM 象限边界线与 1001+ 编号。
    void setShowUdim(bool on);
    /// 显示 / 隐藏统一变换框（独立于 U/V 坐标轴）。
    void setShowTransformBox(bool on);
    /// 显示 / 隐藏移动 / 旋转 / 缩放坐标轴。
    void setShowGizmo(bool on);
    /// 动态设置操纵器 / 坐标轴视觉缩放倍率（0.5x..2.5x）。
    void setGizmoScale(float scale);
    /// 步进调整操纵器视觉缩放倍率（direction = +1 放大 / -1 缩小）。
    void stepGizmoScale(int direction);
    /// 仅在有 UV 分布的整数象限显示背景贴图（Show Multi-Tile，不常驻）。
    void setShowMultiTileBg(bool on);
    /// 仅显示选中的 UV 孤岛（无选区时显示全部）。
    void setIsolateSelection(bool on);
    void setShadeMode(UVViewport::ShadeMode mode);
    void setShadeModeIndex(int index);
    /// TD 偏差着色参数：目标纹素密度（<= 0 时核心层回退为全局平均密度）与贴图分辨率。
    /// 只更新 CPU 侧参数并置脏标记，VBO 上传留给 paintGL()（当前 GL 上下文）完成。
    void setTexelDensityHeatParams(double targetDensity, float textureSize);
    double texelDensityHeatTarget() const { return tdTargetDensity_; }
    float texelDensityHeatTextureSize() const { return tdTextureSize_; }
    /// 当前 TD 偏差着色实际使用的参考密度（0 表示尚未计算或无有效参考）。
    double texelDensityHeatReference() const { return tdReferenceDensity_; }
    /// 最近一次 TD 热力计算回退到全局平均密度时为 true。
    bool texelDensityHeatUsedAverage() const { return tdUsedGlobalAverage_; }
    void frameAll();
    /// 有选区时聚焦选区包围盒，否则等价 frameAll（热盒「聚焦选中」）。
    void frameSelectionOrAll();
    /// 验收用：直接设置视图中心（UV）与缩放（像素 / UV 单位），用于多象限截图检查。
    void setViewForTest(float centerU, float centerV, float pixelsPerUnit);

    /// 拖拽局部更新入口：mesh_->uvs 已被修改后调用，只上传发生变化的连续区间。
    void updateUvVertices(const std::vector<std::uint32_t>& uvIndices);
    /// 全量替换 / 局部更新选区状态缓冲（尺寸自动对齐当前 UV 顶点数）。
    void setVertexStates(const std::vector<float>& states);
    void updateVertexStates(const std::vector<std::uint32_t>& uvIndices, const std::vector<float>& states);

    /// 切换选择模式（转换现有选区并同步其余掩码，触发 SelectionHandler）。
    void setSelMode(muv::SelMode mode);
    void setSelModeIndex(int index);
    void setEditable(bool editable);
    void setSnapEnabled(bool on);
    void setSnapStep(float step);
    void setSnapUseGridSubdivisions(bool useGrid);
    void setSnapTargets(std::uint32_t mask);
    void setSnapPixelResolution(int resolution);

    void selectAll();
    void invertSelection();
    void clearSelection();

public:
    // ---- 交互入口：鼠标事件与独立宿主脚本 / 自动化验收共用 ----
    /// 单击选择（返回是否命中分量；未命中且无 Ctrl/Shift 时清空选区）。
    bool selectAt(const muv::Vec2& world, int modifiers = ModNone);
    /// Alt+点击边：Loop（ring=false）/ Ring（ring=true）；add 为累加。
    bool loopOrRingAt(const muv::Vec2& world, bool ring, bool add = false);
    /// 边模式下左键双击：选中命中 UV 边的循环边（无修饰键替换、Shift 追加、Ctrl 减选）。
    bool selectEdgeLoopAt(const muv::Vec2& world, int modifiers = ModNone);
    /// 双击：选择包含命中分量（顶点 / 边 / 面）的整座 UV 孤岛。
    bool selectIslandAt(const muv::Vec2& world, bool add = false);
    /// 框选（世界坐标矩形）：返回操作后活动模式的选中数。
    int boxSelect(const muv::Rect2& region, int modifiers = ModNone);
    /// 程序化平移当前选区（含吸附），走与拖拽相同的局部更新 + 提交回调。
    bool moveSelectionBy(const muv::Vec2& rawDelta, bool snap = true);
    /// 程序化缩放当前选区（以选区枢轴为中心，绕 UV 坐标轴按 factorU / factorV 缩放）。
    bool scaleSelectionBy(float factorU, float factorV);
    /// 程序化旋转当前选区（以选区枢轴为中心，angleDeg 逆时针为正）。
    bool rotateSelectionBy(float angleDeg);
    /// 操纵器拖拽：在 world 处按下（需命中手柄）→ 拖到 world → 结束并提交。
    /// constrain=true（按住 Shift）时：移动锁单轴、旋转按 15° 步进、缩放锁单向（左右或上下）。
    bool beginGizmoDrag(const muv::Vec2& world, int modifiers = ModNone);
    bool dragGizmoTo(const muv::Vec2& world, bool snap, bool constrain = false, bool emitLivePreview = true,
                     bool ctrlUniform = false);
    bool endGizmoDrag(const muv::Vec2& world, bool snap, bool constrain = false, bool ctrlUniform = false);
    /// 场景 → UV 选区同步（不触发 SelectionHandler，避免回环）。
    void applySceneSelection(muv::SelMode mode, const muv::Selection& selection);
    /// 撤销 / 重做选区恢复（不产生新的选区撤销记录，避免回环）。
    void applyUndoSelection(const muv::Selection& selection);

    void setEditHandler(EditHandler handler) { editHandler_ = std::move(handler); }
    void setLivePreviewHandler(LivePreviewHandler handler) { livePreviewHandler_ = std::move(handler); }
    void setSelectionHandler(SelectionHandler handler) { selectionHandler_ = std::move(handler); }
    void setSelectionUndoHandler(SelectionUndoHandler handler) { selectionUndoHandler_ = std::move(handler); }

    // ---- Phase 5：Seam / Split / Weld / Stitch / 展平松弛 / 打包 / 纹素密度 ----
    using TopologyEditHandler = std::function<void(const muv::UvTopologyEdit& edit)>;

    const muv::SeamSet& seams() const { return seams_; }
    bool seamsBuilt() const { return seams_.built(); }
    std::size_t seamCount() const { return seams_.seamCount(); }
    /// 锐边（二面角大于 angleDeg）标 seam，返回新增数量。
    std::size_t markSharpSeams(float angleDeg = 45.0f);
    /// 面材质 ID 分界（相邻面 material 不同）标 seam，返回新增数量。
    std::size_t markMaterialSeams();
    /// 现有 UV 断裂处标 seam，返回新增数量。
    std::size_t markSeamUvBreaks();
    /// 清除全部 seam 标记。
    void clearSeams();
    /// 边模式下切换所选 UV 边对应 3D 边的 seam 标记，返回切换的边数。
    std::size_t toggleSeamAtSelectedEdges();
    /// 当前 seam 标记映射到的 UV 边索引（去重升序）。
    std::vector<std::uint32_t> seamAsUvEdges() const;
    /// 沿指定内部 UV 拓扑边集合执行切缝切开（标记 seam + 物理分离 UV 边）；走拓扑编辑提交。
    muv::SplitResult splitUvAlongUvEdges(const std::vector<std::uint32_t>& cuts);
    /// 沿 3ds Max 主视口 3D 子对象选择（边级别或面级别外边界）映射为 UV 边并切开；走拓扑编辑提交。
    muv::SplitResult splitUvAlongSubObject(const muv::SubObjectSelection& sub, bool* matchedAny = nullptr);
    /// 切割：边模式且有选中边时沿选中 UV 边，否则沿全部 seam；走拓扑编辑提交。
    muv::SplitResult splitUvAlongSelectionOrSeams();
    muv::SplitResult createUvShellFromSelection();
    /// 只沿当前 seam 标记切割（忽略边选区），供“一键智能切缝 / 按角度切”使用；走拓扑编辑提交。
    muv::SplitResult splitUvAlongSeams();
    /// 一键智能切缝阶段 2：拓扑开缝（封闭壳极点隐蔽缝 / 筒状壳最短纵向缝）；走拓扑编辑提交。
    muv::SmartSeamOpenStats openClosedTubularShellSeams(int maxPasses = 4);
    /// 焊合：选区为空时焊全部 UV 顶点；否则焊选中 UV 顶点（按 tolerance 精确 / 容差吸附）。
    muv::WeldResult weldSelectedUvs(float tolerance = 0.0f);
    /// 原地拓扑缝合（Sew）：先按共享 3D 顶点索引配对合并到中点并清除 seam，无配对时回退容差焊接。
    muv::SewResult sewSelectedUvs(float fallbackTolerance = 1e-4f);
    /// 将当前网格 UV 还原到目标快照（如加载时的初始基线），走拓扑编辑单次可撤销提交（或压入本地历史）。
    bool restoreUvState(const muv::UvState& target);
    /// 缝合两条指定 UV 边界边（source 孤岛刚体移动到 target 边后焊合）。
    muv::StitchResult stitchEdges(std::uint32_t sourceEdge, std::uint32_t targetEdge);
    /// 边模式下选中的两条 UV 边界边（升序：第一条源、第二条目标）。
    muv::StitchResult stitchSelectedEdges();
    /// 批量移动并缝合（Multi-Stitch）：边模式下一次框选的多条接缝边，按孤岛分组刚体对齐后焊合；
    /// 走拓扑编辑提交（支持原生 Ctrl+Z 撤销）。
    muv::MultiStitchResult multiStitchSelectedEdges();
    /// 一键展平（LSCM / ARAP / SLIM，可自动打包）；走拓扑编辑提交。
    muv::UnwrapResult flattenSelected(muv::UnwrapMethod method = muv::UnwrapMethod::LSCM,
                                      int iterations = 30, bool normalizeDensity = true,
                                      bool packCharts = true, const muv::PackOptions& pack = muv::PackOptions{});
    /// 松弛（ARAP / SLIM，坐标级）；走坐标编辑提交。
    muv::UnwrapResult relaxSelected(muv::UnwrapMethod method = muv::UnwrapMethod::ARAP,
                                    int iterations = 150, float strength = 0.85f);
    /// 自动打包现有 UV 孤岛（xatlas）；走坐标编辑提交。
    muv::PackResult packIslands(const muv::PackOptions& options = muv::PackOptions{});

    // ---- 后台执行（自动展开 / 自动打包）：核心算法在工作线程跑数据副本，UI 不冻结 ----
    /// 是否有后台核心计算正在运行（运行期间面板会拒绝再次触发展平 / 打包 / 松弛）。
    bool busyComputing() const { return busyComputing_; }
    /// 网格内容版本号：每次 UV / 拓扑 / 位置改动、历史恢复或整体替换后递增（后台任务过期判定）。
    std::uint64_t meshRevision() const { return meshRevision_; }
    /// 后台自动打包：准备快照后立即返回 true；结果经 asyncOpFinished 回 UI 线程提交。
    /// 网格为空或已有任务在跑时返回 false（不发信号）。
    bool startAsyncPack(const muv::PackOptions& options = muv::PackOptions{});
    /// 后台一键展平（可自动打包）：同上。
    bool startAsyncUnwrap(muv::UnwrapMethod method = muv::UnwrapMethod::ARAP,
                          int iterations = 30, bool normalizeDensity = true,
                          bool packCharts = true, const muv::PackOptions& pack = muv::PackOptions{});
    /// 后台优化松弛：准备快照后立即返回 true；结果经 asyncOpFinished 回 UI 线程提交。
    bool startAsyncRelax(muv::UnwrapMethod method = muv::UnwrapMethod::ARAP,
                         int iterations = 150, float strength = 0.85f);
    /// 吸取纹素密度：选区包含面时按选中面统计，否则全局统计。
    muv::TexelDensityStats selectedDensity(float textureSize = 1024.0f) const;
    /// 统一纹素密度到 targetDensity（选中面所在孤岛，或全部孤岛）；走坐标编辑提交。
    muv::DensityScaleResult unifySelectedDensity(double targetDensity, float textureSize = 1024.0f);
    /// 拓扑级编辑提交回调（拆分 / 焊接 / 缝合 / 展平后触发，Max 侧写回并进入撤销栈）。
    void setTopologyEditHandler(TopologyEditHandler handler) { topologyEditHandler_ = std::move(handler); }

    // ---- 参考 UV 工具集（UvTools）：翻转 / 对齐 / 分布 / 拉直 / 摆正 / 归一化 / 堆叠 / 吸附 / UDIM / 投影 ----
    using UvToolFn = std::function<muv::ToolResult(muv::Mesh&, const muv::UvTopology&, const muv::Selection&)>;
    /// 在选区（空选区时为全部 UV）上执行一个坐标或拓扑级 UV 工具并自动提交撤销 / 写回。
    muv::ToolResult runUvTool(const UvToolFn& fn);
    /// 选区级工具（修改 Selection 并通知选择变化，不修改 UV 坐标 / 拓扑）。
    using SelectionToolFn = std::function<muv::ToolResult(const muv::Mesh&, const muv::UvTopology&, muv::Selection&)>;
    muv::ToolResult runSelectionTool(const SelectionToolFn& fn);

signals:
    /// 光标所在 UV 坐标；光标离开视口时发送 NaN。
    void cursorUvChanged(float u, float v);
    /// 相机发生变化（平移 / 缩放 / 适配视图）。
    void viewChanged();
    /// 选区或选择模式发生变化（含场景→UV 同步）。
    void selectionChanged();
    /// 一次拖动 / 平移编辑结束；changed=false 表示没有实际变化。
    void editFinished(bool changed);
    /// 一次鼠标交互（拖拽 / 框选 / 点选或强制取消）结束。
    void interactionEnded();
    /// seam 标记集合发生变化（重绘接缝高亮）。
    void seamChanged();
    /// 钉住集合发生变化（场景持久化 / 面板刷新钉住计数）。
    void pinnedChanged();
    /// Phase 5 算法 / 工具改动了工作网格；topologyChanged=true 表示 UV 表 / 角引用 / 拓扑已变化。
    void meshEdited(bool topologyChanged);
    /// 撤回 / 前进栈可用状态变化（刷新按钮 / 菜单启用态）。
    void historyChanged();
    /// 右键热盒选中某项（松手触发）：actionId 为面板 / 工具箱动作 ID（如 mode_vertex / unfold / flip_u）。
    void hotboxActionRequested(const QString& actionId);
    /// 视口获得焦点时捕获 Ctrl+Z / Ctrl+Y（由面板统一执行撤回 / 前进）。
    void undoRequested();
    void redoRequested();
    /// 后台核心计算开始（label 如“自动展开 / 自动打包”）；面板据此显示提示并锁住重操作入口。
    void asyncOpStarted(const QString& label);
    /// 后台核心计算结束并已提交（ok=false 时 message 为失败原因）。
    void asyncOpFinished(const QString& label, bool ok, const QString& message);

protected:
    void initializeGL() override;
    void paintGL() override;
    void resizeGL(int w, int h) override;
    void mousePressEvent(QMouseEvent* e) override;
    void mouseMoveEvent(QMouseEvent* e) override;
    void mouseReleaseEvent(QMouseEvent* e) override;
    void mouseDoubleClickEvent(QMouseEvent* e) override;
    void wheelEvent(QWheelEvent* e) override;
    void keyPressEvent(QKeyEvent* e) override;
    void keyReleaseEvent(QKeyEvent* e) override;
    void leaveEvent(QEvent* e) override;
    void contextMenuEvent(QContextMenuEvent* e) override;
    void focusOutEvent(QFocusEvent* e) override;
    void hideEvent(QHideEvent* e) override;

private:
    bool isHeatMode() const
    {
        return shadeMode_ == ShadeMode::HeatArea || shadeMode_ == ShadeMode::HeatAngle
               || shadeMode_ == ShadeMode::HeatTd;
    }
    void releaseGLResources();
    void setupVertexArrayObjects();
    void rebuildTopology();
    void rebuildRenderData();
    /// 按当前选区将面/边/接缝索引拆分为未选中与选中两段并上传 EBO（必须在 paintGL 当前 GL 上下文中调用）。
    void rebuildSelectionBatches();
    /// 在 paintGL 当前 GL 上下文中全量上传逐顶点状态 VBO。
    void uploadStateVbo();
    /// 孤立模式：按当前选区过滤渲染索引（只保留选中孤岛的面 / 边 / 接缝）。
    void applyIsolateFilter();
    void ensureHeatData();
    void uploadHeatData();
    bool flushVertexRange(std::uint32_t first, std::uint32_t last);
    void flushStateRange(std::uint32_t first, std::uint32_t last);
    void drawGrid(const QVector4D& view);
    void uploadBackgroundTexture();
    void uploadBackgroundOccupancyTexture();
    void uploadCheckerTexture();
    void drawFaces(const QVector4D& view);
    void drawWire(const QVector4D& view);
    void buildOverlay();
    void drawOverlay(const QVector4D& view);

    // ---- 右键热盒（放射标记菜单） ----
    struct HotboxSubItem {
        float angleDeg = 0.0f; ///< 二级扇区方向：-90=上，0=右，90=下，180=左
        QString label;         ///< 按钮文本
        QString actionId;      ///< 叶子动作 ID（空表示 disabled）
        bool enabled = true;   ///< false 时灰显不可触发
        QString hint;          ///< 可选提示文本
    };
    struct HotboxItem {
        float angleDeg = 0.0f; ///< 屏幕坐标系方向：-90=上，0=右，90=下，180=左
        QString label;         ///< 按钮文本
        QString actionId;      ///< 触发时通过 hotboxActionRequested 发出的动作 ID
        bool enabled = true;   ///< false 时灰显不可触发
        QString hint;          ///< 可选提示文本
        std::vector<HotboxSubItem> subItems; ///< 非空表示包含二级径向子菜单
    };
    muv::MayaHotboxMode currentMayaHotboxMode() const;
    void openHotbox(const QPointF& pos, Qt::KeyboardModifiers mods);
    void updateHotboxHover(const QPointF& pos);
    void expandHotboxSubmenu(int parentIndex, const QPointF* customOrigin = nullptr);
    void collapseHotboxSubmenu();
    void finishHotbox();
    void drawHotbox(QPainter& painter) const;
    float minorGridSpacing() const;
    void emitCursorAt(const QPoint& pos);

    // 交互辅助
    std::vector<float> computeStateArray() const;
    void refreshSelectionStates();
    void notifySelectionChanged(bool fromUser);
    float pxToWorld(float px) const;
    muv::Vec2 screenToWorld(const QPoint& pos) const;
    int modifiersFromQt(Qt::KeyboardModifiers m) const;
    bool effectiveSnap(Qt::KeyboardModifiers m) const;
    struct UnifiedBoxScreen {
        float left = 0.0f;
        float right = 0.0f;
        float top = 0.0f;
        float bottom = 0.0f;
        float cx = 0.0f;
        float cy = 0.0f;
    };
    bool selectionBounds(muv::Vec2& outMin, muv::Vec2& outMax) const;
    bool unifiedBoxScreen(UnifiedBoxScreen& out) const;
    bool effectiveDragSnap(Qt::KeyboardModifiers m, GizmoHandle handle) const;
    void refreshDragCurrentBounds();
    void flushLivePreviewNow();

    GizmoHandle gizmoHandleAtScreen(const QPoint& pos) const;
    void updateHover(const QPoint& pos);
    GizmoHandle gizmoHandleAtWorld(const muv::Vec2& world) const;
    /// 选中后免点轴直接拖拽：世界坐标落在选区内时返回当前模式的默认手柄
    /// （Move→Center / Scale→ScaleUniform / Rotate→Rotate）；未落在选区或选区全部被钉住返回 None。
    GizmoHandle directTransformHandleAt(const muv::Vec2& world);
    /// 当前变换模式对应的默认手柄（Move→Center / Scale→ScaleUniform / Rotate→Rotate；Select→None）。
    GizmoHandle defaultTransformHandle() const;
    /// 光标下的隐式变换目标（未选中 UV 也可直接拖拽）：命中当前模式分量返回 true。
    /// 顶点模式：顶点→该顶点（旋转/缩放时提升为其所在孤岛），面内→所在孤岛；
    /// 边模式：边→该边，面内→所在孤岛；面模式→该面；孤岛模式→所在孤岛。
    /// outTarget 非空时写入按当前选择模式构建并同步掩码的目标选区；无目标或目标全被钉住返回 false。
    bool resolveImplicitTransformTarget(const muv::Vec2& world, muv::Selection* outTarget);
    /// 把隐式目标并入当前选区（无修饰键替换 / Shift 累加 / Ctrl 切换），同步掩码并通知选择变化。
    void applyImplicitTransformTarget(const muv::Selection& target, int modifiers);
    /// UV 坐标 / 拓扑变化后惰性重建拾取网格加速结构（拾取与框选前调用）。
    void ensurePickIndex();
    void cancelInteraction();
    /// 递增网格内容版本号（任何会改变网格内容的路径都必须调用）。
    void bumpMeshRevision() { ++meshRevision_; }
    /// 接缝标记指纹：后台展开校验时与网格内容指纹一起判定结果是否过期。
    std::uint64_t seamFingerprint() const;
    /// 参与变换的 UV 顶点与权重（过滤钉住、叠加软选择衰减）。
    std::pair<std::vector<std::uint32_t>, std::vector<float>> transformTargets() const;
    // Phase 5 辅助
    void rebuildSeams();
    void appendMarkedSeamEdges();
    std::vector<std::uint32_t> selectedFaceIndices() const;
    /// 收集当前选区涉及的全部面索引（兼容点 / 边 / 面 / 孤岛四种层级；空选区返回空数组表示全量）。
    std::vector<std::uint32_t> selectedPackFaces() const;
    void refreshAfterMeshEdit(bool topologyChanged);
    void commitCoordinateChange(const std::vector<muv::Vec2>& before);
    void commitTopologyChange(const muv::UvState& before,
                              const std::vector<std::uint32_t>& appendedFaceSources = {});

    // ---- 撤回 / 前进历史（完整网格 + 接缝 + 钉住 + 边约束 + 选区快照；选区变更走轻量 selectionOnly 条目） ----
    struct HistoryState {
        bool selectionOnly = false;
        muv::Mesh mesh;
        muv::SeamSet seams;
        std::vector<std::uint8_t> pinned;
        std::unordered_map<std::uint64_t, muv::EdgeConstraintAxis> edgeConstraints;
        muv::Selection selection;
    };
    HistoryState captureHistoryState() const;
    /// 一次编辑提交后压入新状态（截断旧的 redo 分支；超出上限丢弃最旧状态）。
    void pushHistoryState();
    /// 一次完整选区操作提交且选区确实变化时压入轻量选区历史条目。
    void pushSelectionHistoryState();
    /// 仅把当前状态写回 history_[pos]（不改步数；用于不单独计步的状态变化，如接缝标记）。
    void syncCurrentHistoryState();
    void applyHistoryState(const HistoryState& state);
    void applySelectionFromHistory(const muv::Selection& selection);
    void compactHistoryIfFull();
    void resetHistory();

    std::vector<HistoryState> history_;
    std::size_t historyPos_ = 0;
    bool historyEnabled_ = true;
    static constexpr std::size_t kMaxHistoryStates = 64;
    muv::Selection lastCommittedSelection_;

    std::shared_ptr<muv::Mesh> mesh_;
    bool meshDirty_ = true;
    bool buffersBuilt_ = false;
    bool selectionBatchesDirty_ = true; ///< 选区变化后置脏，在 paintGL（持有当前 GL 上下文）内重排并上传 EBO
    bool stateVboDirty_ = false;        ///< 逐顶点状态变化后置脏，在 paintGL（持有当前 GL 上下文）内上传 stateVbo_
    bool posVboDirty_ = false;          ///< 顶点位置局部更新置脏，在 paintGL（持有当前 GL 上下文）内上传 posVbo_
    std::uint32_t posDirtyFirst_ = (std::numeric_limits<std::uint32_t>::max)();
    std::uint32_t posDirtyLast_ = 0;
    bool heatDirty_ = true;
    bool heatVboDirty_ = false;         ///< 热力数据计算后置脏，在 paintGL（持有当前 GL 上下文）内上传 heatVbo_
    bool showGrid_ = true;
    int gridSubdivisions_ = 64;       ///< 0-1 象限网格细分密度（16/32/64/128/256/512/1024）
    bool showUdim_ = false;           ///< 显示 UDIM 象限边界与 1001+ 编号
    bool showTransformBox_ = true;    ///< 显示统一变换框（独立于 U/V 坐标轴，默认开启）
    bool showGizmo_ = true;           ///< 显示 U/V 坐标轴与 W/E/R 操控件（默认开启）
    float gizmoScale_ = 1.0f;         ///< 操纵器视觉长度缩放倍率（0.5..2.5）
    bool showMultiTileBg_ = false;    ///< 仅在有 UV 分布的象限显示背景贴图（Show Multi-Tile）
    bool showBorders_ = true;         ///< 加粗高亮 UV 壳边界边
    bool isolate_ = false;            ///< 仅显示选中的 UV 孤岛
    bool showChecker_ = true;
    int checkerCells_ = 8;
    float checkerStrength_ = 1.0f;
    float checkerTilingU_ = 1.0f;
    float checkerTilingV_ = 1.0f;
    CheckerStyle checkerStyle_ = CheckerStyle::NumberedColor;
    QImage checkerImage_;             ///< 棋盘格基础贴图 CPU 副本（GL 未就绪 / 重新生成时上传）
    GLuint checkerTexture_ = 0;       ///< 棋盘格基础贴图 GL 纹理
    bool checkerUploadPending_ = false;
    bool dimBackground_ = false;
    QImage bgImage_;              ///< 背景贴图 CPU 副本（GL 未就绪 / 上下文重建时重新上传）
    GLuint bgTexture_ = 0;        ///< 背景贴图 GL 纹理
    GLuint bgOccupiedTex_ = 0;    ///< 有 UV 分布的 UDIM 象限遮罩纹理（GL_R8）
    bool bgOccupiedDirty_ = true; ///< 网格或开关变化时重建象限遮罩
    int bgOccMinU_ = 0;
    int bgOccMinV_ = 0;
    int bgOccW_ = 1;
    int bgOccH_ = 1;
    bool bgUploadPending_ = false;
    bool bgClearPending_ = false;
    bool bgEnabled_ = false;
    BackgroundMode bgMode_ = BackgroundMode::Single;
    int bgTilesU_ = 1;            ///< 图集覆盖的 UDIM 象限数（U 方向）
    int bgTilesV_ = 1;            ///< 图集覆盖的 UDIM 象限数（V 方向）
    float bgInset_ = 0.0f;        ///< 象限内采样内缩（半个纹素，避免图集相邻象限串色）
    QString bgPath_;              ///< 当前背景贴图来源路径（单张图或 UDIM 基准文件）
    bool showFaces_ = true;
    bool showWire_ = true;
    ShadeMode shadeMode_ = ShadeMode::Flat;
    bool glReady_ = false;
    bool needsInitialFrame_ = true; ///< 首次获得有效尺寸后自动适配视图
    bool panning_ = false;
    QPoint lastMouse_;
    muv::ViewCamera2D camera_;

    // ---- Phase 4：拓扑 / 拾取 / 选区 ----
    muv::UvTopology topology_;
    std::vector<std::uint32_t> borderEdges_; ///< 拓扑重建时缓存的 UV 壳边界边索引（避免 paintGL 每帧扫描全网边）
    muv::PickIndex pickIndex_;
    muv::Selection selection_;
    bool editable_ = true;
    bool snapEnabled_ = false;
    float snapStep_ = 0.05f;
    bool snapUseGridSubdiv_ = true;
    std::uint32_t snapTargets_ = muv::SnapGrid;
    int snapPixelRes_ = 2048;
    // 右键热盒状态（默认开启，支持方案 1 原版与方案 2 Maya 2020 二级径向菜单）
    bool hotboxEnabled_ = true;
    muv::HotboxScheme hotboxScheme_ = muv::HotboxScheme::Original;
    muvui::CustomHotboxConfig originalHotboxConfig_ = muvui::defaultOriginalHotboxConfig();
    bool mayaPreferVertexContext_ = false;
    bool hotboxActive_ = false;
    QPointF hotboxCenter_{};
    QPointF hotboxSubCenter_{};
    QPointF hotboxCursor_{};
    QString hotboxTitle_;
    std::vector<HotboxItem> hotboxItems_;
    int hotboxHovered_ = -1;
    int hotboxSubParent_ = -1;
    int hotboxSubHovered_ = -1;
    int hotboxPendingSubParent_ = -1;
    int hotboxTurnArmedParent_ = -1;
    QPointF hotboxTurnPeak_{};
    double hotboxTurnPeakProj_ = 0.0;
    QPointF hotboxLastMovePos_{};
    QElapsedTimer hotboxMoveTimer_;
    QTimer hotboxSubmenuTimer_;
    // Maya 2020 Shift+右键 径向圆盘下方常规列表菜单状态（方案 1 保持为空）
    std::vector<muv::ListMenuItemSpec> hotboxLowerItems_;
    muv::HotboxRect hotboxLowerRect_{};
    int hotboxLowerHovered_ = -1;
    int hotboxLowerSubParent_ = -1;
    int hotboxLowerSubHovered_ = -1;
    muv::HotboxRect hotboxLowerSubRect_{};
    double hotboxLowerScrollY_ = 0.0;
    std::vector<std::uint8_t> pinned_; ///< 每 UV 顶点一个钉住标记
    std::unordered_map<std::uint64_t, muv::EdgeConstraintAxis> edgeConstraints_; ///< UV 顶点对 key -> H/V 边约束
    muv::TargetUvProfile targetOverlay_;       ///< 边线对齐目标参考轮廓快照
    bool targetOverlayVisible_ = false;        ///< 是否绘制参考轮廓覆盖层
    bool softEnabled_ = false;
    float softRadius_ = 0.15f;
    EditHandler editHandler_;
    LivePreviewHandler livePreviewHandler_;
    SelectionHandler selectionHandler_;
    SelectionUndoHandler selectionUndoHandler_;
    // Phase 5：3D 边级 seam 标记与拓扑编辑回调
    muv::SeamSet seams_;
    TopologyEditHandler topologyEditHandler_;

    // 后台核心计算（自动展开 / 自动打包）：运行期间锁住重操作入口
    bool busyComputing_ = false;
    std::uint64_t meshRevision_ = 0; ///< 网格内容版本号（后台任务完成时比对，过期结果丢弃）

    // 操纵器拖拽状态
    TransformMode transformMode_ = TransformMode::Unified;
    GizmoHandle dragHandle_ = GizmoHandle::None;
    GizmoHandle hoverHandle_ = GizmoHandle::None;
    muv::Vec2 dragStartWorld_{};
    muv::Vec2 dragPivot_{};
    muv::Vec2 dragBoxMin_{};
    muv::Vec2 dragBoxMax_{};
    muv::Vec2 dragCurBoxMin_{};
    muv::Vec2 dragCurBoxMax_{};
    bool dragCurBoxValid_ = false;
    bool dragWholeShell_ = false;
    std::vector<std::uint32_t> dragIndices_;
    std::vector<float> dragWeights_;           ///< 与 dragIndices_ 平行：软选择衰减权重（1 = 完全选中）
    std::vector<muv::Vec2> dragBaseSelectedUvs_; ///< 与 dragIndices_ 平行的紧凑基准 UV（顺序读取、免双份全网拷贝）
    std::vector<std::uint32_t> dragSelectedUvs_; ///< 拖拽开始时缓存的选区 UV 顶点索引（O(|sel|) 零分配更新包围盒）
    bool suppressHeat_ = false;          ///< 拖拽期间延迟热力重算
    QElapsedTimer livePreviewTimer_;     ///< 拖拽实时预览节流计时器（40–250 ms 自适应）
    QTimer livePreviewCoalesceTimer_;    ///< 拖拽 3D 实时同步合并定时器（不阻塞 2D paintGL）
    bool livePreviewPending_ = false;
    qint64 lastLivePreviewCostMs_ = 0;
    bool dragLivePreviewSent_ = false;   ///< 本次拖拽是否已向宿主推送过实时预览
    void emitLivePreviewIfDue();
    std::vector<muv::Vec2> lastEditBefore_;
    std::vector<muv::Vec2> lastEditAfter_;

    // 拉框选择状态
    bool pickDirty_ = false;      ///< UV 坐标变化后 PickIndex 失效，拾取 / 框选前需重建
    bool pressPending_ = false;   ///< 左键按下未松开：拖动超阈值进入拉框 / 操纵器拖拽，否则松开时点选
    GizmoHandle pressHandle_ = GizmoHandle::None; ///< 按下时命中的操纵器手柄（移动超阈值才真正进入拖拽）
    int pressMods_ = 0;           ///< 按下时的修饰键快照（框选 / 点选共用）
    muv::Vec2 pressWorld_{};      ///< 按下时的世界坐标（未拖动时点选位置）
    bool pressImplicit_ = false;  ///< 按下点未命中选区但落在可变换 UV 上：拖拽超阈值后隐式选中并拖拽
    bool hoverImplicit_ = false;  ///< 悬停在未选中但可直接拖拽的 UV 上（仅光标提示，不高亮操纵器）
    bool rubberPending_ = false;
    bool rubberActive_ = false;
    QPoint pressPos_;
    muv::Vec2 rubberStartWorld_{};
    muv::Vec2 rubberCurrentWorld_{};

    // CPU 镜像：与 GPU 缓冲保持同步，局部更新时用于计算脏区间 / 差值。
    muv::RenderBuffers buffers_;
    std::vector<float> vertexStates_;
    std::vector<float> heatData_; ///< 每 UV 顶点 2 个 float：x = areaHeat / TD 偏差 log2，y = angleHeat
    double tdTargetDensity_ = 0.0;  ///< TD 偏差着色目标密度（<= 0 时核心层回退全局平均）
    float tdTextureSize_ = 1024.0f; ///< TD 偏差着色贴图分辨率
    double tdReferenceDensity_ = 0.0; ///< 最近一次 TD 热力实际使用的参考密度
    bool tdUsedGlobalAverage_ = false; ///< 最近一次 TD 热力是否回退到全局平均密度
    std::vector<float> overlayData_; ///< 覆盖层三角形：每顶点 x,y,r,g,b,a

    std::unique_ptr<QOpenGLShaderProgram> gridProgram_;
    std::unique_ptr<QOpenGLShaderProgram> fillProgram_;
    std::unique_ptr<QOpenGLShaderProgram> wireProgram_;
    std::unique_ptr<QOpenGLShaderProgram> overlayProgram_;

    // 共享 VBO
    GLuint posVbo_ = 0;
    GLuint stateVbo_ = 0;
    GLuint heatVbo_ = 0;
    // 分离 EBO
    GLuint fillEbo_ = 0;
    GLuint edgeEbo_ = 0;
    GLuint seamEbo_ = 0;
    // VAO：面填充 / 普通边 / 接缝边 / 背景全屏三角形 / 覆盖层
    GLuint fillVao_ = 0;
    GLuint edgeVao_ = 0;
    GLuint seamVao_ = 0;
    GLuint gridVao_ = 0;
    GLuint overlayVao_ = 0;
    GLuint overlayVbo_ = 0;
    // 材质贴图
    GLuint texture_ = 0;

    int fillUnselectedCount_ = 0;
    int fillSelectedCount_ = 0;
    int edgeUnselectedCount_ = 0;
    int edgeSelectedCount_ = 0;
    int seamUnselectedCount_ = 0;
    int seamSelectedCount_ = 0;
    int overlayVertexCount_ = 0;
};
