#pragma once

#include <QStringList>
#include <QWidget>

#include <functional>
#include <memory>
#include <vector>

#include "muv/EdgeAlign.h"
#include "muv/Mesh.h"
#include "muv/Selection.h"
#include "muv/SubObjectMap.h"
#include "muv/UvEdit.h"
#include "HotboxPolicy.h"
#include "UiPrefs.h"

class QAction;
class QComboBox;
class QKeyEvent;
class QLabel;
class QMenu;
class QMenuBar;
class QTimer;
class QToolBar;
class QToolButton;
class EdgeAlignDialog;
class UVToolkit;
class UVViewport;

/// 棋盘格状态（2D 视口 + 3D 模型表面映射），面板在状态变化时推送给 3ds Max 插件。
struct CheckerMeshState {
    bool showChecker = false; ///< 2D 视口棋盘格是否开启
    bool onMesh = false;      ///< 是否同步映射到 3D 模型表面（无损还原原材质）
    int styleIndex = 0;       ///< CheckerStyle 索引（0..kCheckerStyleCount-1）
    int cells = 8;            ///< 基础密度（格 / 象限）
    float tilingU = 1.0f;
    float tilingV = 1.0f;
};

/// UV 编辑器面板：工具栏 + 选择工具栏 + Phase 5 UV 工具条 + UV 视口 + 状态栏。
/// 独立预览宿主（QMainWindow）与 3ds Max 停靠窗口（QDockWidget）共用同一个面板控件。
class UVEditorPanel : public QWidget {
    Q_OBJECT

public:
    /// 拖拽 / 平移编辑提交回调（before/after 为完整 UV 数组）。
    using EditHandler =
        std::function<void(const std::vector<muv::Vec2>& before, const std::vector<muv::Vec2>& after)>;
    /// 拖拽期间节流实时预览回调（不入撤销栈，仅刷新 3D 模型预览）。
    using LivePreviewHandler = std::function<void(const std::vector<muv::Vec2>& current)>;
    /// UV 选区变化回调（Max 侧据此同步 3D 子对象选择）。
    using SelectionHandler = std::function<void(muv::SelMode mode, const muv::Selection& selection)>;
    /// 批次 91：UV 选区撤销回调（before/after 完整选区快照，用于接入 3ds Max 原生撤销栈）。
    using SelectionUndoHandler =
        std::function<void(const muv::Selection& before, const muv::Selection& after)>;
    /// Phase 5：UV 拓扑级编辑（Split / Weld / Stitch / Flatten）提交回调。
    using TopologyEditHandler = std::function<void(const muv::UvTopologyEdit& edit)>;
    /// 场景命令回调（Max 插件集成）：command = set_channel / channel_new / channel_copy /
    /// push_to_max / open_native_max / checker_restore；arg0/arg1 含义随命令而定；返回是否成功并填写提示文本。
    using SceneCommandHandler = std::function<bool(const QString& command, int arg0, int arg1, QString* message)>;
    /// 棋盘格 → 3D 模型表面映射回调（Max 插件集成）：状态变化时推送，返回是否成功并填写提示文本。
    using CheckerMeshHandler = std::function<bool(const CheckerMeshState& state, QString* message)>;
    /// 3D 视口覆盖层回调（Max 插件集成）：「3D面亮」/「3D切线」开关变化时推送，
    /// 插件据此重建覆盖层数据并重绘视口（无插件时为空操作）。
    using Overlay3DHandler = std::function<void(bool faceFill, bool showSeams)>;
    /// 查询 3ds Max 主视口当前子对象选择（仅在 UV 编辑器无选区且触发「切开」时调用）。
    /// 返回 true 表示主视口正处于边或面编辑模式且存在非空选择；否则返回 false 并可选填写 reason。
    using SceneSubObjectQueryHandler = std::function<bool(muv::SubObjectSelection& outSub, QString* reason)>;

    explicit UVEditorPanel(QWidget* parent = nullptr);
    ~UVEditorPanel() override;

    UVViewport* viewport() const { return viewport_; }
    std::shared_ptr<const muv::Mesh> currentMesh() const { return current_; }
    bool isInteracting() const;

    /// 载入一张 UV 网格并刷新统计信息。
    /// preserveView=true 时保留相机与尺寸兼容的选区（场景刷新 / 撤销回读 / 写回后回读）。
    void setMesh(std::shared_ptr<muv::Mesh> mesh, const QString& label, bool preserveView = false);

    int demoCount() const;
    QString demoKey(int index) const;
    QString demoTitle(int index) const;
    int currentDemoIndex() const;
    /// 按索引切换内置演示模型（平面网格 / 立方体 / UV 球体 / 高密度 / 细分）。
    void setDemoIndex(int index);
    /// 按 key（grid / cube / sphere / dense）切换演示模型，成功返回 true。
    bool setDemoByKey(const QString& key);

    /// 场景驱动模式（3ds Max 停靠窗口）：禁用内置演示模型切换，由外部推送选中对象的 UV。
    void setSceneMode(bool enabled);
    bool sceneMode() const { return sceneMode_; }

    /// 只读 / 可编辑状态：只读时仍可点选与框选，但不能拖动操纵器修改 UV。
    void setEditable(bool editable);
    /// P2-10 / 批次 46：多物体合并选中态。合并模式下通道新建/复制对全部选中对象生效，原生 Edit UVWs 打开首个对象；
    /// 仅转为 Editable Poly 仍需先单选对象。
    void setMergedSelection(bool merged);
    bool mergedSelection() const { return mergedSelection_; }
    bool editable() const { return editable_; }
    /// P2-11：只读参数化对象自动转 Editable Poly 前是否弹确认框（默认 true，持久化到 UiPrefs）。
    bool confirmConvertEditable() const { return confirmConvertEditable_; }
    void setConfirmConvertEditable(bool on);

    /// 状态栏提示（只读 / 无 UV / 未选中对象等）；传空字符串清除。
    void setNotice(const QString& notice);
    QString notice() const { return notice_; }
    /// 场景处理器（3ds Max 插件）在工具执行期间报告的错误：工具自身的成功提示不会覆盖它。
    void reportHandlerError(const QString& text);

    /// 切换面填充着色模式（0 纯色 / 1 材质贴图 / 2 面积拉伸 / 3 角度拉伸），同步工具栏下拉框。
    void setShadeModeIndex(int index);
    int shadeModeIndex() const;
    /// 设置背景棋盘格开关并同步工具栏按钮。
    void setShowChecker(bool enabled);
    /// 棋盘格平铺倍率（U/V，0.1..64）与暗化背景开关（同步工具栏 Tiling 徽标）。
    void setCheckerTiling(float u, float v);
    void setCheckerDim(bool enabled);
    /// 棋盘格按钮左键：未开启时开启，已开启时循环切换到下一套样式。
    void checkerLeftClick();
    /// 棋盘格按钮右键：已开启时关闭（并还原 3D 模型原材质）；未开启时请求还原残留的临时棋盘格材质。
    void checkerRightClick();
    /// 循环切换到下一套棋盘格样式（保持开启）。
    void cycleCheckerStyle();
    /// 棋盘格映射到 3D 模型表面开关（仅 3ds Max 插件内生效；独立宿主下仅记录状态）。
    void setCheckerOnMesh(bool enabled);
    bool checkerOnMesh() const { return checkerOnMesh_; }
    /// 当前棋盘格状态快照（插件在场景刷新时据此重新同步材质）。
    CheckerMeshState checkerMeshState() const;
    /// 快捷设置工具栏开关（独立宿主命令行验收用）。
    void setShowGrid(bool enabled);
    void setGridSubdivisions(int subdivisions);
    void setShowFaces(bool enabled);
    void setShowWireframe(bool enabled);
    /// 导出当前视口快照（含网格 / 线框 / 覆盖层 / 操纵器）为 PNG。
    bool exportSnapshot(const QString& path);
    /// 参考样式 UV 线框快照：透明背景、白光普通边 / 绿色加粗边界边；支持分辨率、UDIM 象限与线宽。
    bool exportWireSnapshot(const QString& path, int size = 2048, int tileU = 0, int tileV = 0,
                            double lineWidth = 1.2);

    /// Phase 4：选择模式 / 吸附设置（独立宿主命令行验收用）。
    void setSelModeIndex(int index);
    int selModeIndex() const;
    /// 工具模式：0 选择 [Q] / 1 移动 [W] / 2 旋转 [E] / 3 缩放 [R]。
    void setToolMode(int tool);
    int toolMode() const;
    void setSnapEnabled(bool enabled);
    bool snapEnabled() const;
    void setSnapStep(float step);
    void setSnapTargets(std::uint32_t mask);
    std::uint32_t snapTargets() const;
    /// 右键热盒总开关（默认开启）；与帮助菜单勾选项同步。
    void setHotboxEnabled(bool enabled);
    bool hotboxEnabled() const;
    /// 右键热盒方案切换（方案 1 原版 ↔ 方案 2 Maya 2020 版）；与顶部工具栏「热盒」按钮同步并持久化到 prefs.json。
    void setHotboxScheme(muv::HotboxScheme scheme);
    muv::HotboxScheme hotboxScheme() const;
    void toggleHotboxScheme();
    /// 打开轻量「自定义原版热盒」编辑对话框。
    void openCustomizeHotboxDialog();

    /// 撤回 / 前进：独立宿主走视口本地历史；3ds Max 场景模式转发 Max 原生撤销栈。
    void undo();
    void redo();
    bool canUndo() const;
    bool canRedo() const;

    /// 场景 → UV 选区同步（不触发 SelectionHandler）。
    void applySceneSelection(muv::SelMode mode, const muv::Selection& selection);

    void setEditHandler(EditHandler handler);
    void setLivePreviewHandler(LivePreviewHandler handler);
    void setSelectionHandler(SelectionHandler handler);
    void setSelectionUndoHandler(SelectionUndoHandler handler);
    void setTopologyEditHandler(TopologyEditHandler handler);
    void setSceneCommandHandler(SceneCommandHandler handler);
    void setCheckerMeshHandler(CheckerMeshHandler handler);
    void setOverlay3DHandler(Overlay3DHandler handler);
    void setSceneSubObjectQueryHandler(SceneSubObjectQueryHandler handler);

    /// 3D面亮：开启时 3D 视口高亮填充整个选中面；关闭时仅显示线框高亮。
    bool highlight3dFaceFill() const { return highlight3dFaceFill_; }
    void setHighlight3dFaceFill(bool enabled);
    /// 3D切线：在 3D 模型表面高亮显示 UV 切线（接缝）。
    bool show3dSeams() const { return show3dSeams_; }
    void setShow3dSeams(bool enabled);
    /// 3D 切线颜色（#RRGGBB）与 3D 面亮强度（0..1，低值更稀疏）。
    QString seamColor() const { return seamColor_; }
    void setSeamColor(const QString& hexColor);
    float faceFillStrength() const { return faceFillStrength_; }
    void setFaceFillStrength(float strength);

    /// 偏好持久化：设置文件路径（空字符串 = 关闭持久化），随后调用 loadPrefs() 应用。
    void setPrefsPath(const QString& path);
    QString prefsPath() const { return prefsPath_; }
    /// 读取并应用偏好文件；文件不存在时保持默认值并返回 false。
    bool loadPrefs(QString* message = nullptr);
    /// 立即写入当前偏好（状态变化时已自动防抖保存，此处用于显式落盘）。
    bool savePrefs(QString* message = nullptr);
    /// 当前界面状态对应的偏好快照。
    UiPrefs currentPrefs() const;
    /// 将所有 UI 偏好恢复默认、将窗口尺寸重置为默认 1104x780 并居中刷新界面（不修改场景模型 UV 数据）。
    bool resetUiToDefaults(bool confirm = true);
    /// 更新并可选防抖保存浮窗尺寸偏好（供宿主浮窗在手动缩放或关闭时调用）。
    void setWindowSizePref(int width, int height, bool scheduleSave = true);
    /// 更新 UV 通道信息（可用通道列表 + 当前通道），同步工具箱子层级下方的通道下拉。
    void setAvailableChannels(const std::vector<int>& channels, int currentChannel);
    /// 锁定模型 UV（Lock UV）：开启后忽略 Max 取消选择/切换其他对象，保留当前对象 UV 显示与编辑。
    bool uvLocked() const { return uvLocked_; }
    void setUvLocked(bool locked, bool emitSignal = false);
    /// 直接从给定文件路径加载背景贴图（供“拾取模型贴图到背景”等功能调用）。
    bool loadBackgroundImageFromPath(const QString& path, QString* error = nullptr);
    /// 设置当前目标模型材质中采集到的全部贴图路径（更新顶部贴图选择下拉栏）。
    void setModelTexturePaths(const QStringList& paths);

    /// 参考 UV 工具集：按 actionId 触发工具箱 / 菜单动作（独立宿主脚本验收用）。
    void triggerToolkitAction(const QString& actionId);
    UVToolkit* toolkit() const { return toolkit_; }
    /// 最近一次工具执行结果提示。
    QString lastToolMessage() const { return lastToolMessage_; }

    /// 边线对齐：拾取当前模型 / 选中壳为目标参考轮廓、清除目标、显示或隐藏参考线。
    void pickEdgeAlignTarget();
    void clearEdgeAlignTarget();
    bool hasEdgeAlignTarget() const { return hasEdgeAlignTarget_; }
    QString edgeAlignTargetSummary() const;
    bool edgeAlignOverlayVisible() const;
    void setEdgeAlignOverlayVisible(bool on);
    void toggleEdgeAlignOverlay();
    /// 打开边线对齐与松弛对话框（非模态）。
    void showEdgeAlignDialog();
    /// 使用给定选项执行边线对齐（allFour=true 时强制四边全对齐）；目标为空时失败。
    muv::ToolResult runEdgeAlignWithOptions(const muv::EdgeAlignOptions& options, bool allFour);
    /// 使用对话框当前选项执行边线对齐（无对话框时用默认选项）。
    void executeEdgeAlign(bool allFour = false);
    EdgeAlignDialog* edgeAlignDialog() const { return edgeAlignDialog_; }

    /// Phase 5 诊断：展平 / 松弛算法下拉索引（0 LSCM / 1 ARAP / 2 SLIM）。
    int flattenMethodIndex() const;
    /// Phase 5 状态摘要文本（接缝数 / 纹素密度）。
    QString phase5InfoText() const;
    /// 最近一次“吸取密度”的结果（未吸取时为 0）。
    double lastDensity() const { return lastDensity_; }

signals:
    /// 网格已切换。
    void meshChanged(const QString& label, int faceCount);
    /// 「锁定 UV」开关切换。
    void uvLockToggled(bool locked);

protected:
    /// 面板级按键：1/2/3/4 切换点/边/面/壳层级（焦点在按钮等子控件上时也能生效；
    /// 正在编辑数值框 / 文本时按键先被编辑框消费，不会误触发）。
    void keyPressEvent(QKeyEvent* e) override;

private slots:
    void onDemoIndexChanged(int index);
    void onCursorUvChanged(float u, float v);
    void onViewChanged();
    void onViewportSelectionChanged();
    void onSelModeIndexChanged(int index);

private:
    void updateMeshInfo();
    void updateSelInfo();
    void updatePhase5Info();
    void handleToolkitAction(const QString& action);
    void updateOverlayBadge();
    /// 把工具箱当前「目标密度 + 贴图分辨率」推给视口（只置脏，不做 GL 上传）。
    void pushTexelDensityHeatParams();
    /// 已开启 TD 偏差着色时，随目标密度 / 分辨率变化刷新着色与 HUD。
    void refreshTexelDensityHeat();
    void showChannelNewDialog();
    void showChannelCopyDialog();
    void showChannelClearDialog();
    void showCheckerSettingsDialog();
    void showOverlay3dSettingsDialog();
    void showWireSnapshotDialog();
    void updateTilingBadge();
    /// 同步棋盘格按钮的选中态与提示（当前样式序号 / 左右键行为说明）。
    void updateCheckerButton();
    /// 把当前棋盘格状态推送给 3ds Max 插件（无插件时为空操作）。
    void pushCheckerMeshState();
    /// 把「3D面亮」/「3D切线」开关推送给 3ds Max 插件（无插件时为空操作）。
    void pushOverlay3D();
    /// 同步「3D面亮」/「3D切线」工具栏与菜单动作的勾选状态（不触发信号）。
    void syncOverlay3DActions();
    /// 同步「热盒」工具栏按钮与帮助菜单勾选状态（不触发信号）。
    void syncHotboxActions();
    /// 同步顶部「线框 / 着色 / 拉伸」互斥勾选态（不触发信号）。
    void syncShadeButtons();
    /// 同步网格细分/密度下拉与菜单勾选态（不触发信号）。
    void syncGridDensityControls();
    /// 偏好变化后防抖落盘（400 ms 单次定时器）。
    void schedulePrefsSave();
    void applyPrefs(const UiPrefs& prefs);
    void showHotkeysDialog();
    void showAboutDialog();
    void chooseBackgroundImage();
    /// 背景贴图：所有 UDIM 象限重复显示同一张图。
    void chooseBackgroundRepeat();
    /// 背景贴图：按 <base>.<1001..>.<ext> 约定逐象限加载 UDIM 贴图。
    void chooseBackgroundUdimFiles();
    void clearBackgroundImage();
    void pickModelTextureLeftClick();
    void syncModelTextureUi();
    void chooseSnapshotPath();
    void runSceneCommand(const QString& command, int arg0, int arg1, const QString& fallbackOk);
    void updateUndoRedoState();
    void requestChannel(int channel);
    void rebuildChannelMenu();
    void stepChannel(int delta);

    UVViewport* viewport_ = nullptr;
    UVToolkit* toolkit_ = nullptr;
    QMenuBar* menuBar_ = nullptr;
    QString lastToolMessage_;
    QString prefsPath_;                    ///< 偏好文件路径（空 = 不持久化）
    QString hotboxCustomPath_;             ///< 自定义原版热盒配置文件路径（hotbox_custom.json）
    QString backgroundImagePath_;          ///< 当前背景贴图路径（用于持久化）
    QString backgroundMode_ = QStringLiteral("single"); ///< single / repeat / udim
    int windowSizeVersion_ = muvui::kWindowSizeVersion;
    int windowWidth_ = 0;
    int windowHeight_ = 0;
    bool windowSizeMigrated_ = false;
    QTimer* prefsSaveTimer_ = nullptr;     ///< 偏好防抖保存定时器
    bool prefsDirty_ = false;              ///< 是否有待落盘的偏好变更
    bool handlerReportedError_ = false;    ///< 场景处理器在最近一次工具执行期间报告了错误
    QToolBar* phase5Bar_ = nullptr;
    QComboBox* demoCombo_ = nullptr;
    QComboBox* shadeCombo_ = nullptr;
    QComboBox* selModeCombo_ = nullptr;
    QComboBox* snapCombo_ = nullptr;
    QComboBox* gridDensityCombo_ = nullptr;
    QMenu* gridDensityMenu_ = nullptr;
    std::vector<QAction*> gridDensityActions_;
    QComboBox* transformCombo_ = nullptr;
    QComboBox* flattenCombo_ = nullptr;
    QToolButton* channelPrevBtn_ = nullptr;
    QToolButton* channelMenuBtn_ = nullptr;
    QToolButton* channelNextBtn_ = nullptr;
    QToolButton* lockUvBtn_ = nullptr;
    bool uvLocked_ = false;
    bool updatingLockBtn_ = false;
    QMenu* channelMenu_ = nullptr;
    QToolButton* tilingBtn_ = nullptr;
    QToolButton* checkerBtn_ = nullptr;     ///< 棋盘格主按钮（左键开启 / 循环样式，右键关闭）
    QToolButton* pickTexBtn_ = nullptr;     ///< 拾取模型贴图按钮（左键拾取 / 循环切换，右键关闭背景图）
    QComboBox* modelTexCombo_ = nullptr;    ///< 当前模型材质贴图下拉选择栏
    QStringList modelTexturePaths_;         ///< 当前目标模型材质中采集到的全部贴图路径
    bool updatingModelTexCombo_ = false;
    QAction* checkerOnMeshAction_ = nullptr; ///< 视图菜单「棋盘格映射到 3D 模型表面」
    QLabel* demoLabel_ = nullptr;
    QLabel* shadeLabel_ = nullptr;
    QLabel* noticeLabel_ = nullptr;
    QLabel* meshInfoLabel_ = nullptr;
    QLabel* cursorLabel_ = nullptr;
    QLabel* zoomLabel_ = nullptr;
    QLabel* selInfoLabel_ = nullptr;
    QAction* frameAction_ = nullptr;
    QAction* gridAction_ = nullptr;
    QAction* facesAction_ = nullptr;
    QAction* wireAction_ = nullptr;
    QAction* wireBtn_ = nullptr;
    QAction* shadeBtn_ = nullptr;
    QAction* distBtn_ = nullptr;
    QAction* checkerAction_ = nullptr;
    QAction* selAllAction_ = nullptr;
    QAction* selInvertAction_ = nullptr;
    QAction* selClearAction_ = nullptr;
    QAction* snapBtn_ = nullptr;   ///< 顶部工具栏「吸附」开关（默认关闭）
    QAction* snapTargetActions_[5] = {nullptr, nullptr, nullptr, nullptr, nullptr}; ///< 网格/像素/点/边/面吸附勾选项
    QAction* undoAction_ = nullptr;
    QAction* redoAction_ = nullptr;
    QAction* hotboxAction_ = nullptr;      ///< 顶部工具栏「热盒」方案切换按钮（方案 1 原版 ↔ 方案 2 Maya 2020 版）
    QAction* hotboxMenuAction_ = nullptr;  ///< 帮助菜单「启用鼠标右键标记菜单（热盒）」
    QLabel* phase5Label_ = nullptr;
    QLabel* overlayBadge_ = nullptr;
    QAction* toolSelectAction_ = nullptr;
    QAction* faceFillAction_ = nullptr;      ///< 工具栏「3D面亮」：3D 视口选中面高亮填充
    QAction* faceFillMenuAction_ = nullptr;  ///< 视图菜单「3D 视口选中面高亮填充」
    QAction* seams3dMenuAction_ = nullptr;   ///< 视图菜单「3D 模型表面显示 UV 切线」
    QAction* seams3dAction_ = nullptr;  ///< 工具栏「3D切线」：3D 模型表面显示 UV 切线
    bool highlight3dFaceFill_ = true;   ///< 3D面亮 开关状态
    bool show3dSeams_ = true;           ///< 3D切线 开关状态
    QString seamColor_ = QStringLiteral("#28F55F"); ///< 3D 切线颜色（#RRGGBB）
    float faceFillStrength_ = 1.0f;     ///< 3D 面亮强度（0..1）
    QAction* borderAction_ = nullptr;   ///< 工具栏「边界」：加粗高亮 UV 壳边界
    QAction* udimAction_ = nullptr;     ///< 工具栏「UDIM」：显示/隐藏 UDIM 象限网格与编号
    QAction* multiTileBgAction_ = nullptr; ///< 工具栏「多平铺」：仅在有 UV 的象限显示背景贴图（不常驻）
    QAction* transformBoxMenuAction_ = nullptr; ///< 视图菜单「显示统一变换框」（独立于 U/V 坐标轴）
    QAction* gizmoAction_ = nullptr;    ///< 工具栏「显示轴」：显示/隐藏 U/V 坐标轴与 W/E/R 操控件
    QAction* isolateAction_ = nullptr;  ///< 工具栏「孤立」：仅显示选中的 UV 孤岛
    QAction* toolUnifiedAction_ = nullptr;
    QAction* toolMoveAction_ = nullptr;
    QAction* toolRotateAction_ = nullptr;
    QAction* toolScaleAction_ = nullptr;
    std::shared_ptr<muv::Mesh> current_;
    QString currentLabel_;
    QString notice_;
    EditHandler editHandler_;
    LivePreviewHandler livePreviewHandler_;
    SelectionHandler selectionHandler_;
    SelectionUndoHandler selectionUndoHandler_;
    TopologyEditHandler topologyEditHandler_;
    SceneCommandHandler sceneCommandHandler_;
    CheckerMeshHandler checkerMeshHandler_;
    Overlay3DHandler overlay3dHandler_;
    SceneSubObjectQueryHandler sceneSubObjectQueryHandler_;
    bool checkerOnMesh_ = true; ///< 默认同步映射到 3D 模型表面（对齐参考实现）
    /// 用户显式操作过棋盘格（左键 / 设置对话框 / 映射开关）后才允许把材质映射到 3D 模型，
    /// 避免面板打开时因 2D 棋盘格默认开启就把模型原材质替换掉。
    bool checkerMeshArmed_ = false;
    std::vector<int> channels_{1};
    int currentChannel_ = 1;
    double lastDensity_ = 0.0;
    bool updatingCombo_ = false;
    bool updatingSelCombo_ = false;
    bool sceneMode_ = false;
    bool editable_ = true;
    bool mergedSelection_ = false;
    bool confirmConvertEditable_ = true; ///< P2-11：只读参数化对象转 Editable Poly 前确认框开关
    QString pendingEditAction_; ///< 只读对象转换成功后待自动继续执行的工具栏动作

    // ---- 初始基线快照：切换/加载新对象或新 UV 通道时保存，用于一键还原初始 UV ----
    muv::UvState initialBaseline_;
    bool hasInitialBaseline_ = false;
    QString baselineLabel_;
    int baselineChannel_ = 1;

    // ---- 边线对齐：参考目标轮廓快照与对话框 ----
    muv::TargetUvProfile edgeAlignTarget_;
    bool hasEdgeAlignTarget_ = false;
    QString edgeAlignTargetLabel_;
    EdgeAlignDialog* edgeAlignDialog_ = nullptr;
    /// 把目标状态 / 参考线开关同步给对话框（对话框未打开时为空操作）。
    void syncEdgeAlignDialog();
};
