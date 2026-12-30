#include "UVEditorPanel.h"
#include "GizmoScalePolicy.h"

#include <QAbstractSpinBox>
#include <QAction>
#include <QApplication>
#include <QCheckBox>
#include <QColor>
#include <QColorDialog>
#include <QComboBox>
#include <QContextMenuEvent>
#include <QDialog>
#include <QDialogButtonBox>
#include <QDir>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFileInfo>
#include <QFont>
#include <QFormLayout>
#include <QGuiApplication>
#include <QHBoxLayout>
#include <QHash>
#include <QIcon>
#include <QKeyEvent>
#include <QKeySequence>
#include <QLabel>
#include <QLineEdit>
#include <QMenu>
#include <QMenuBar>
#include <QMessageBox>
#include <QMouseEvent>
#include <QPainter>
#include <QPixmap>
#include <QPushButton>
#include <QScreen>
#include <QSet>
#include <QSignalBlocker>
#include <QSizePolicy>
#include <QSpinBox>
#include <QStatusBar>
#include <QTimer>
#include <QToolBar>
#include <QToolButton>
#include <QVBoxLayout>
#include <QWindow>

#include <algorithm>
#include <cmath>

#include "EdgeAlignDialog.h"
#include "HotboxCustomConfig.h"
#include "HotboxCustomizeDialog.h"
#include "PanelStyle.h"
#include "UiIcons.h"
#include "UvSnapshot.h"
#include "UVToolkit.h"
#include "UVViewport.h"
#include "muv/EdgeAlign.h"
#include "muv/ProceduralMesh.h"
#include "muv/UvTools.h"

namespace {

struct DemoEntry {
    const char* key;
    const char* title;
    muv::Mesh (*make)();
};

const DemoEntry kDemos[] = {
    {"grid", "平面网格 16×16", []() { return muv::procedural::makeGrid(16, 16); }},
    {"cube", "立方体（十字展开）", []() { return muv::procedural::makeCube(); }},
    {"welded", "共享顶点立方体（接缝 / 展平）", []() { return muv::procedural::makeWeldedCube(); }},
    {"stretchbox", "拉伸盒（模拟 Max Box 映射，验收打包矫正）", []() { return muv::procedural::makeStretchedBox(); }},
    {"closed", "闭合立方体（连续 UV / 标缝展平）", []() { return muv::procedural::makeClosedCube(); }},
    {"sphere", "UV 球体 24×12", []() { return muv::procedural::makeUVSphere(24, 12); }},
    {"dense", "高密度网格 400×400（16 万面）", []() { return muv::procedural::makeGrid(400, 400); }},
    {"smartsphere", "共享 UV 封闭光滑球（智能切缝封闭壳极点缝）", []() { return muv::procedural::makeSmartClosedSphere(16, 8); }},
    {"smarttube", "共享 UV 开口圆管（智能切缝筒状壳纵缝）", []() { return muv::procedural::makeSmartOpenTube(16, 2.0f); }},
};

constexpr int kDemoCount = static_cast<int>(sizeof(kDemos) / sizeof(kDemos[0]));

const char* const kSelModeNames[] = {"顶点", "边", "面", "孤岛"};

QString formatTilingNumber(float v)
{
    if (std::fabs(v - std::round(v)) < 1e-4f) {
        return QString::number(static_cast<int>(std::lround(v)));
    }
    if (std::fabs(v * 10.0f - std::round(v * 10.0f)) < 1e-3f) {
        return QString::number(v, 'f', 1);
    }
    return QString::number(v, 'f', 2);
}

/// 棋盘格主按钮：左键开启 / 循环切换样式，右键关闭（并还原 3D 模型原材质）。
/// 不使用信号 / 槽（避免 moc 依赖），通过 std::function 回调；右键菜单被吞掉，
/// 保证右键只承担「关闭」语义。
class CheckerToggleButton : public QToolButton {
public:
    explicit CheckerToggleButton(QWidget* parent = nullptr) : QToolButton(parent) {}

    std::function<void()> onLeftClick;
    std::function<void()> onRightClick;

protected:
    void mousePressEvent(QMouseEvent* e) override
    {
        const Qt::MouseButton button = e->button();
        if (button == Qt::LeftButton || button == Qt::RightButton) {
            pressed_ = button;
            setDown(true);
            e->accept();
            return;
        }
        QToolButton::mousePressEvent(e);
    }

    void mouseReleaseEvent(QMouseEvent* e) override
    {
        const Qt::MouseButton button = e->button();
        if (button == pressed_) {
            pressed_ = Qt::NoButton;
            setDown(false);
            if (rect().contains(e->pos())) {
                if (button == Qt::LeftButton) {
                    if (onLeftClick) onLeftClick();
                } else if (onRightClick) {
                    onRightClick();
                }
            }
            e->accept();
            return;
        }
        QToolButton::mouseReleaseEvent(e);
    }

    void contextMenuEvent(QContextMenuEvent* e) override { e->accept(); }

private:
    Qt::MouseButton pressed_ = Qt::NoButton;
};

} // namespace

UVEditorPanel::UVEditorPanel(QWidget* parent)
    : QWidget(parent)
{
    setObjectName(QStringLiteral("uvEditorPanel"));
    setStyleSheet(QString::fromLatin1(uvstyle::kPanelStyle));
    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(0, 0, 0, 0);
    root->setSpacing(0);

    menuBar_ = new QMenuBar(this);
    // 撤回 / 前进动作（菜单与顶部工具栏共用；快捷键在面板窗口内生效，文本输入框内优先执行文本撤销/重做，不抢占场景 UV 历史）。
    auto makeHistoryAction = [this](const QString& text, const QString& tip, const QKeySequence& seq, bool redo) {
        QAction* act = new QAction(text, this);
        act->setToolTip(tip);
        act->setShortcut(seq);
        act->setShortcutContext(Qt::WidgetWithChildrenShortcut);
        act->setEnabled(false);
        QObject::connect(act, &QAction::triggered, this, [this, redo]() {
            QWidget* fw = QApplication::focusWidget();
            if (fw && (qobject_cast<QLineEdit*>(fw) || qobject_cast<QAbstractSpinBox*>(fw))) {
                QLineEdit* le = qobject_cast<QLineEdit*>(fw);
                if (!le) {
                    if (auto* sb = qobject_cast<QAbstractSpinBox*>(fw)) {
                        le = sb->findChild<QLineEdit*>();
                    }
                }
                if (le) {
                    if (redo) {
                        le->redo();
                    } else {
                        le->undo();
                    }
                }
                return;
            }
            if (redo) {
                this->redo();
            } else {
                this->undo();
            }
        });
        addAction(act); // 确保焦点在视口 / 工具按钮时快捷键也生效
        return act;
    };
    undoAction_ = makeHistoryAction(QString::fromUtf8("撤回"), QString::fromUtf8("撤回上一步 UV 编辑 (Ctrl+Z)"),
                                    QKeySequence(Qt::CTRL | Qt::Key_Z), false);
    redoAction_ = makeHistoryAction(QString::fromUtf8("前进"), QString::fromUtf8("重新执行被撤回的 UV 编辑 (Ctrl+Y / Ctrl+Shift+Z)"),
                                    QKeySequence(Qt::CTRL | Qt::Key_Y), true);
    auto addActs = [this](QMenu* m, const char* const (*items)[2], int n) {
        for (int i = 0; i < n; ++i) {
            QAction* act = m->addAction(QString::fromUtf8(items[i][0]));
            const char* id = items[i][1];
            QObject::connect(act, &QAction::triggered, this, [this, id]() { triggerToolkitAction(QString::fromLatin1(id)); });
        }
    };
    {
        QMenu* m = menuBar_->addMenu(QString::fromUtf8("文件(F)"));
        static const char* const k[][2] = {
            {"从 Max 读取", "pull_from_max"}, {"写回到 Max", "push_to_max"}, {"刷新视图", "refresh"}, {"退出", "exit_app"}};
        addActs(m, k, 4);
    }
    {
        QMenu* m = menuBar_->addMenu(QString::fromUtf8("编辑(E)"));
        m->addAction(undoAction_);
        m->addAction(redoAction_);
        {
            QAction* rev = m->addAction(QString::fromUtf8("还原初始 UV"));
            QObject::connect(rev, &QAction::triggered, this,
                             [this]() { handleToolkitAction(QStringLiteral("revert_all_edits")); });
        }
        m->addSeparator();
        static const char* const k[][2] = {
            {"全选", "select_all"}, {"反选", "invert"}, {"清除选择", "select_clear"}, {"扩大选区", "grow"},
            {"缩小选区", "shrink"}, {"相似面", "similar_faces"}, {"选边界边", "select_boundary"},
            {"选翻转面", "select_flipped"}, {"选重叠面", "select_overlap"}};
        addActs(m, k, 9);
    }
    {
        QMenu* m = menuBar_->addMenu(QString::fromUtf8("创建(C)"));
        static const char* const k[][2] = {
            {"平面 (自动) (Shift+A)", "proj_planar_auto"}, {"平面 X", "proj_planar_x"}, {"平面 Y", "proj_planar_y"},
            {"平面 Z", "proj_planar_z"}, {"柱面投影", "proj_cyl_auto"}, {"球面投影", "proj_sphere"}, {"自动 6 向", "proj_box"}};
        addActs(m, k, 7);
    }
    {
        QMenu* m = menuBar_->addMenu(QString::fromUtf8("切缝与缝合(S)"));
        static const char* const k[][2] = {
            {"切开", "cut"}, {"缝合", "sew"}, {"移动并缝合 (S / Shift+C)", "move_sew"}, {"拆分点", "split_uvs"},
            {"焊接点", "merge_uvs"}, {"合并碎壳", "smart_sew_small"}, {"一键智能切缝", "auto_seams"},
            {"按角度切", "cut_by_angle"}, {"按平滑组", "cut_by_sg"}, {"按材质ID", "cut_by_mat"},
            {"选硬边", "select_hard_edges"}, {"循环边", "select_edge_loop"}, {"最短路径", "select_shortest_path"}};
        addActs(m, k, 13);
    }
    {
        QMenu* m = menuBar_->addMenu(QString::fromUtf8("修改(M)"));
        static const char* const k[][2] = {
            {"自动展开", "unfold"}, {"优化松弛", "optimize"}, {"拉直 UV 边", "straighten_uvs"}, {"拉直 UV 壳", "straighten_shell"},
            {"拉直边界", "straighten_border"}, {"映射边界", "map_border"}, {"匹配 UV", "match_uvs"}, {"对称 UV", "symmetrize_uvs"}, {"循环 UV", "cycle_uvs"},
            {"一键摆正", "orient_auto"}, {"摆正水平", "orient_u"}, {"摆正垂直", "orient_v"}, {"按边摆正", "orient_to_edge"}, {"单面归一化", "unitize"},
            {"钉住", "pin_uvs"}, {"反转固定", "invert_pin"}, {"取消钉住", "unpin_uvs"}, {"全部清除", "unpin_all"},
            {"水平约束边 (H)", "constrain_edge_h"}, {"垂直约束边 (V)", "constrain_edge_v"}, {"清除边约束", "clear_edge_constraints"},
            {"自动打包", "pack"},
            {"聚集壳", "gather_shells"}, {"堆叠 UV 壳", "stack"}, {"堆叠并定向壳", "stack_orient_shells"},
            {"堆叠相似壳", "stack_similar_shells"}, {"取消堆叠壳", "unstack_shells"}, {"随机化壳", "randomize_shells"},
            {"归一化 0-1", "normalize"}, {"分发到多 UDIM 象限", "distribute_udim"},
            {"逆时针 -90", "rot90_ccw"}, {"顺时针 +90", "rot90"}, {"水平翻转", "flip_u"}, {"垂直翻转", "flip_v"},
            {"测量像素距离", "measure_pixel_distance"}, {"批量缝合", "multi_stitch"}};
        addActs(m, k, 36);
    }
    {
        QMenu* m = menuBar_->addMenu(QString::fromUtf8("对齐与分布(D)"));
        static const char* const ka[][2] = {
            {"左对齐", "align_min_u"}, {"水平中", "align_center_u"}, {"右对齐", "align_max_u"},
            {"顶对齐", "align_max_v"}, {"垂直中", "align_center_v"}, {"底对齐", "align_min_v"},
            {"拉直线", "linear_align"}, {"水平分", "distribute_u"}, {"垂直分", "distribute_v"},
            {"壳对齐壳", "align_shells_to_shell"}, {"壳紧贴排", "snap_shells_adjacent"},
            {"吸附网格", "snap_grid"}, {"吸附像素", "snap_pixel"}};
        addActs(m, ka, 13);
    }
    {
        // 边线对齐单开一级菜单
        QMenu* m = menuBar_->addMenu(QString::fromUtf8("边线对齐(A)"));
        static const char* const ke[][2] = {
            {"拾取对齐目标（当前选中壳 / 整模型）", "edge_align_pick_target"},
            {"清除对齐目标", "edge_align_clear_target"},
            {"执行上下边线对齐", "edge_align_top_bottom"},
            {"一键四边对齐", "edge_align_four"},
            {"边线对齐与松弛对话框...", "edge_align_dialog"},
            {"显示 / 隐藏对齐参考线", "edge_align_toggle_overlay"}};
        addActs(m, ke, 6);
    }
    {
        QMenu* m = menuBar_->addMenu(QString::fromUtf8("视图(V)"));
        static const char* const k[][2] = {
            {"聚焦选中 (Z/F)", "frame"}, {"显示网格", "view_grid"}, {"显示 UDIM 象限 (1001+)", "view_udim"},
            {"有 UV 象限显示背景 (Multi-Tile)", "view_multi_tile"},
            {"显示变换坐标轴", "view_gizmo"},
            {"显示面填充", "view_faces"},
            {"显示线框", "view_wire"}, {"加粗高亮 UV 壳边界", "view_borders"},
            {"仅显示选中的 UV 孤岛", "view_isolate"}, {"棋盘格", "view_checker"}, {"棋盘格设置...", "checker_settings"},
            {"切换下一套棋盘格样式", "checker_next_style"}, {"还原 3D 模型原始材质", "checker_restore"},
            {"暗化背景贴图 / 棋盘格", "view_dim"}, {"背景贴图...", "bg_image_open"},
            {"拾取模型贴图到背景", "bg_image_pick_model"},
            {"背景贴图：所有 UDIM 象限重复...", "bg_image_repeat"},
            {"背景贴图：按 UDIM 文件加载...", "bg_image_udim"},
            {"清除背景贴图", "bg_image_clear"}, {"导出视口快照 (PNG)", "export_snapshot"},
            {"导出 UV 线框快照 (PNG)...", "export_wire_snapshot"},
            {"TD 偏差着色热力图", "toggle_td_heatmap"}};
        addActs(m, k, 22);
        // 棋盘格映射到 3D 模型表面（可勾选）：开启后 2D 棋盘格同步贴到 Max 模型，关闭 / 还原时无损恢复原材质。
        checkerOnMeshAction_ = m->addAction(QString::fromUtf8("棋盘格映射到 3D 模型表面"));
        checkerOnMeshAction_->setCheckable(true);
        checkerOnMeshAction_->setChecked(checkerOnMesh_);
        checkerOnMeshAction_->setToolTip(QString::fromUtf8("开启后把当前棋盘格样式 / Tiling 同步映射到 3ds Max 模型表面，\n"
                                                          "关闭或还原时无损恢复节点原始材质"));
        QObject::connect(checkerOnMeshAction_, &QAction::toggled, this, &UVEditorPanel::setCheckerOnMesh);

        // 3D 视口高亮（可勾选）：3D面亮 / 3D切线，与工具栏按钮同步。
        faceFillMenuAction_ = m->addAction(QString::fromUtf8("3D 视口选中面高亮填充"));
        faceFillMenuAction_->setCheckable(true);
        faceFillMenuAction_->setChecked(highlight3dFaceFill_);
        faceFillMenuAction_->setToolTip(QString::fromUtf8("开启：3D 视口高亮填充整个选中面；关闭：3D 视口仅显示线框高亮"));
        QObject::connect(faceFillMenuAction_, &QAction::toggled, this, &UVEditorPanel::setHighlight3dFaceFill);

        seams3dMenuAction_ = m->addAction(QString::fromUtf8("3D 模型表面显示 UV 切线"));
        seams3dMenuAction_->setCheckable(true);
        seams3dMenuAction_->setChecked(show3dSeams_);
        seams3dMenuAction_->setToolTip(QString::fromUtf8("在 3D 模型表面实时高亮显示 UV 切线 (接缝)"));
        QObject::connect(seams3dMenuAction_, &QAction::toggled, this, &UVEditorPanel::setShow3dSeams);

        transformBoxMenuAction_ = m->addAction(QString::fromUtf8("显示统一变换框"));
        transformBoxMenuAction_->setCheckable(true);
        transformBoxMenuAction_->setChecked(true);
        transformBoxMenuAction_->setToolTip(QString::fromUtf8("在统一变换框 (T) 模式下显示外包围盒、缩放控制点与外侧旋转柄（独立于 U/V 坐标轴）"));
        QObject::connect(transformBoxMenuAction_, &QAction::toggled, this, [this](bool on) {
            if (viewport_) {
                viewport_->setShowTransformBox(on);
                schedulePrefsSave();
            }
        });

        QAction* overlayStyleAct = m->addAction(QString::fromUtf8("3D 视口显示设置..."));
        overlayStyleAct->setToolTip(QString::fromUtf8("设置 3D 切线颜色与 3D 面亮强度（持久化到偏好设置）"));
        QObject::connect(overlayStyleAct, &QAction::triggered, this, [this]() { showOverlay3dSettingsDialog(); });

        m->addSeparator();
        gridDensityMenu_ = m->addMenu(QString::fromUtf8("网格细分密度"));
        gridDensityActions_.clear();
        for (const int subdiv : {16, 32, 64, 128, 256, 512, 1024}) {
            QAction* act = gridDensityMenu_->addAction(QStringLiteral("%1").arg(subdiv));
            act->setCheckable(true);
            act->setData(subdiv);
            act->setChecked(subdiv == 64);
            QObject::connect(act, &QAction::triggered, this, [this, subdiv]() { setGridSubdivisions(subdiv); });
            gridDensityActions_.push_back(act);
        }

        m->addSeparator();
        static const char* const kReset[][2] = {{"重置 UV 编辑器 UI...", "reset_ui"}};
        addActs(m, kReset, 1);
    }
    {
        QMenu* m = menuBar_->addMenu(QString::fromUtf8("帮助(H)"));
        hotboxMenuAction_ = m->addAction(QString::fromUtf8("启用鼠标右键标记菜单（热盒）"));
        hotboxMenuAction_->setCheckable(true);
        hotboxMenuAction_->setChecked(true); // 默认开启；loadPrefs / setHotboxEnabled 会同步
        hotboxMenuAction_->setToolTip(QString::fromUtf8("在 UV 视口按住右键（或 Shift/Ctrl/Alt+右键）滑向方向触发快捷功能；回圆心或 Esc 取消"));
        QObject::connect(hotboxMenuAction_, &QAction::toggled, this, &UVEditorPanel::setHotboxEnabled);
        QAction* customizeHotboxAct = m->addAction(QString::fromUtf8("自定义原版热盒..."));
        customizeHotboxAct->setToolTip(QString::fromUtf8("自定义「热盒:原版」（方案 1）各方向动作与二级子菜单（独立保存到 hotbox_custom.json）"));
        QObject::connect(customizeHotboxAct, &QAction::triggered, this, &UVEditorPanel::openCustomizeHotboxDialog);
        m->addSeparator();
        static const char* const k[][2] = {{"热键速查", "help_hotkeys"}, {"关于", "help_about"}};
        addActs(m, k, 2);
    }
    root->addWidget(menuBar_);

    auto* topBar1 = new QToolBar(this);
    topBar1->setMovable(false);
    topBar1->setFloatable(false);
    topBar1->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    topBar1->setIconSize(QSize(16, 16));
    auto* topBar2 = new QToolBar(this);
    topBar2->setMovable(false);
    topBar2->setFloatable(false);
    topBar2->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    topBar2->setIconSize(QSize(16, 16));
    topBar2->setStyleSheet(QStringLiteral("QToolBar { spacing: 1px; } QToolBar QToolButton { padding: 2px 4px; }"));

    snapCombo_ = new QComboBox(topBar1);
    snapCombo_->addItem(QString::fromUtf8("网格"), 0.0);
    for (const char* n : {"0.1", "0.05", "0.01"}) {
        snapCombo_->addItem(QString::fromLatin1(n), QString::fromLatin1(n).toDouble());
    }
    snapCombo_->setCurrentIndex(0); // 默认跟随当前背景网格密度（1/gridSubdivisions）
    snapCombo_->setFixedWidth(60);
    snapCombo_->setToolTip(QString::fromUtf8("网格吸附步长（选「网格」时自动同步当前背景网格细分间距）"));

    gridDensityCombo_ = new QComboBox(topBar2);
    for (const int subdiv : {16, 32, 64, 128, 256, 512, 1024}) {
        gridDensityCombo_->addItem(QStringLiteral("%1").arg(subdiv), subdiv);
    }
    gridDensityCombo_->setCurrentIndex(2); // 默认 64
    gridDensityCombo_->setFixedWidth(52);
    gridDensityCombo_->setToolTip(QString::fromUtf8("背景网格细分密度（0-1 象限格数，高密度缩小时自动淡出防糊）"));
    QObject::connect(gridDensityCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
        if (!gridDensityCombo_ || idx < 0) {
            return;
        }
        bool ok = false;
        const int subdiv = gridDensityCombo_->itemData(idx).toInt(&ok);
        if (ok && subdiv > 0) {
            setGridSubdivisions(subdiv);
        }
    });

    auto addToolBtnTo = [](QToolBar* bar, const QString& text, const char* icon, const QString& tip, bool checkable, bool checked) {
        QAction* a = bar->addAction(uvIcon(QString::fromLatin1(icon), 16), text);
        a->setToolTip(tip);
        a->setCheckable(checkable);
        a->setChecked(checked);
        return a;
    };

    // 第一行：选择 / 变换 / 着色 / 吸附 / 视图高频控件
    toolUnifiedAction_ = addToolBtnTo(topBar1, QStringLiteral("T"), "transform_box",
                                      QString::fromUtf8("多功能变换框 (T) · 集成移动 / 旋转 / 缩放手柄，+/- 调轴长"),
                                      true, true);
    toolSelectAction_ = addToolBtnTo(topBar1, QStringLiteral("Q"), "select", QString::fromUtf8("选择工具 (Q)"), true, false);
    toolMoveAction_ = addToolBtnTo(topBar1, QStringLiteral("W"), "move", QString::fromUtf8("移动工具 (W) · Shift+左键拖拽锁定水平/垂直方向"), true, false);
    toolRotateAction_ = addToolBtnTo(topBar1, QStringLiteral("E"), "rotate", QString::fromUtf8("旋转工具 (E) · Shift+左键拖拽按 15° 步进旋转"), true, false);
    toolScaleAction_ = addToolBtnTo(topBar1, QStringLiteral("R"), "scale", QString::fromUtf8("缩放工具 (R) · Shift+左键拖拽锁定左右/上下单向缩放"), true, false);
    gizmoAction_ = addToolBtnTo(topBar1, QString::fromUtf8("显示轴"), "gizmo",
                                QString::fromUtf8("显示 / 隐藏 U/V 坐标轴与 W/E/R 操控件（+/- 调轴长；独立于统一变换框）"),
                                true, true);
    QObject::connect(toolUnifiedAction_, &QAction::triggered, this, [this]() { setToolMode(4); });
    QObject::connect(toolSelectAction_, &QAction::triggered, this, [this]() { setToolMode(0); });
    QObject::connect(toolMoveAction_, &QAction::triggered, this, [this]() { setToolMode(1); });
    QObject::connect(toolRotateAction_, &QAction::triggered, this, [this]() { setToolMode(2); });
    QObject::connect(toolScaleAction_, &QAction::triggered, this, [this]() { setToolMode(3); });
    topBar1->addSeparator();
    wireBtn_ = addToolBtnTo(topBar1, QString::fromUtf8("线框"), "wireframe", QString::fromUtf8("纯线框显示"), true, false);
    shadeBtn_ = addToolBtnTo(topBar1, QString::fromUtf8("着色"), "shaded", QString::fromUtf8("着色显示"), true, true);
    distBtn_ = addToolBtnTo(topBar1, QString::fromUtf8("拉伸"), "distortion", QString::fromUtf8("拉伸变形热力图"), true, false);
    auto syncShade = [this](int mode) {
        setShowFaces(mode != 0);
        setShowWireframe(true);
        setShadeModeIndex(mode == 2 ? 2 : 0);
        syncShadeButtons();
    };
    QObject::connect(wireBtn_, &QAction::triggered, this, [syncShade]() { syncShade(0); });
    QObject::connect(shadeBtn_, &QAction::triggered, this, [syncShade]() { syncShade(1); });
    QObject::connect(distBtn_, &QAction::triggered, this, [syncShade]() { syncShade(2); });
    topBar1->addSeparator();
    // 拖拽吸附默认关闭；顶部开关 + 目标多选菜单 + 步长下拉与右侧工具箱复选框、视口行为实时同步。
    snapBtn_ = addToolBtnTo(topBar1, QString::fromUtf8("吸附"), "grid_snap",
                            QString::fromUtf8("拖拽吸附开关（默认关闭；按住 Ctrl 临时反转）"), true, false);
    QObject::connect(snapBtn_, &QAction::toggled, this, &UVEditorPanel::setSnapEnabled);
    auto* snapTargetBtn = new QToolButton(topBar1);
    snapTargetBtn->setText(QString::fromUtf8("目标"));
    snapTargetBtn->setToolTip(QString::fromUtf8("选择拖拽吸附目标：网格 / 像素 / 点 / 边 / 面（可多选组合）"));
    snapTargetBtn->setPopupMode(QToolButton::InstantPopup);
    snapTargetBtn->setFixedHeight(26);
    auto* snapTargetMenu = new QMenu(snapTargetBtn);
    const char* kSnapTargetLabels[5] = {"吸附网格 (Grid)", "吸附像素 (Pixel)", "吸附点 (Vertex)",
                                        "吸附边 (Edge)", "吸附面 (Face)"};
    for (int i = 0; i < 5; ++i) {
        QAction* act = snapTargetMenu->addAction(QString::fromUtf8(kSnapTargetLabels[i]));
        act->setCheckable(true);
        act->setChecked(i == 0);
        QObject::connect(act, &QAction::toggled, this, [this](bool) {
            std::uint32_t mask = 0;
            for (int k = 0; k < 5; ++k) {
                if (snapTargetActions_[k] && snapTargetActions_[k]->isChecked()) {
                    mask |= (1u << k);
                }
            }
            setSnapTargets(mask);
        });
        snapTargetActions_[i] = act;
    }
    snapTargetBtn->setMenu(snapTargetMenu);
    topBar1->addWidget(snapTargetBtn);
    topBar1->addWidget(snapCombo_);
    topBar1->addSeparator();
    borderAction_ = addToolBtnTo(topBar1, QString::fromUtf8("边界"), "borders", QString::fromUtf8("加粗高亮 UV 壳边界线"), true, true);
    udimAction_ = addToolBtnTo(topBar1, QStringLiteral("UDIM"), "udim", QString::fromUtf8("显示 / 隐藏 UDIM 象限网格与 1001+ 编号"), true, false);
    isolateAction_ = addToolBtnTo(topBar1, QString::fromUtf8("孤立"), "isolate", QString::fromUtf8("仅显示选中的 UV 壳"), true, false);
    auto* frameCmd = addToolBtnTo(topBar1, QString::fromUtf8("聚焦"), "frame", QString::fromUtf8("聚焦 (Z/F)"), false, false);
    QObject::connect(frameCmd, &QAction::triggered, this, [this]() { triggerToolkitAction(QStringLiteral("frame")); });

    // 第二行：棋盘格 / 网格密度 / 3D 高亮 / 热盒 / 常用操作 / UV 通道
    auto* checkerBtn = new CheckerToggleButton(topBar2);
    checkerBtn->setIcon(uvIcon(QStringLiteral("checker"), 16));
    checkerBtn->setIconSize(QSize(16, 16));
    checkerBtn->setText(QString::fromUtf8("棋盘格"));
    checkerBtn->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    checkerBtn->setCheckable(true);
    checkerBtn->setChecked(false);
    checkerBtn->setFixedHeight(26);
    checkerBtn->setFocusPolicy(Qt::NoFocus);
    checkerBtn->onLeftClick = [this]() { checkerLeftClick(); };
    checkerBtn->onRightClick = [this]() { checkerRightClick(); };
    topBar2->addWidget(checkerBtn);
    checkerBtn_ = checkerBtn;
    tilingBtn_ = new QToolButton(topBar2);
    tilingBtn_->setText(QStringLiteral("1x"));
    tilingBtn_->setIcon(uvIcon(QStringLiteral("chevron_down"), 12));
    tilingBtn_->setIconSize(QSize(12, 12));
    tilingBtn_->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    tilingBtn_->setFixedHeight(26);
    tilingBtn_->setMinimumWidth(40);
    tilingBtn_->setFocusPolicy(Qt::NoFocus);
    tilingBtn_->setToolTip(QString::fromUtf8("棋盘格平铺 (Tiling U/V) 与棋盘格设置"));
    topBar2->addWidget(tilingBtn_);
    QObject::connect(tilingBtn_, &QToolButton::clicked, this, [this]() { showCheckerSettingsDialog(); });
    auto* pickTexBtn = new CheckerToggleButton(topBar2);
    pickTexBtn->setIcon(uvIcon(QStringLiteral("texture"), 16));
    pickTexBtn->setIconSize(QSize(16, 16));
    pickTexBtn->setText(QString::fromUtf8("拾取贴图"));
    pickTexBtn->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    pickTexBtn->setCheckable(true);
    pickTexBtn->setChecked(false);
    pickTexBtn->setFixedHeight(26);
    pickTexBtn->setFocusPolicy(Qt::NoFocus);
    pickTexBtn->setToolTip(QString::fromUtf8("左键：拾取当前模型材质贴图到背景（多张贴图时连续左键循环切换）\n"
                                             "右键：关闭 / 清除当前背景贴图"));
    pickTexBtn->onLeftClick = [this]() { pickModelTextureLeftClick(); };
    pickTexBtn->onRightClick = [this]() { clearBackgroundImage(); };
    topBar2->addWidget(pickTexBtn);
    pickTexBtn_ = pickTexBtn;

    modelTexCombo_ = new QComboBox(topBar2);
    modelTexCombo_->setFixedHeight(24);
    modelTexCombo_->setMinimumWidth(60);
    modelTexCombo_->setMaximumWidth(78);
    modelTexCombo_->setFocusPolicy(Qt::NoFocus);
    modelTexCombo_->setSizeAdjustPolicy(QComboBox::AdjustToMinimumContentsLengthWithIcon);
    modelTexCombo_->addItem(QString::fromUtf8("无贴图"), QString());
    modelTexCombo_->setToolTip(QString::fromUtf8("列出当前目标模型材质中采集到的全部贴图，选择即可立即预览"));
    QObject::connect(modelTexCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int index) {
        if (updatingModelTexCombo_ || !modelTexCombo_ || index < 0) {
            return;
        }
        const QString path = modelTexCombo_->itemData(index).toString();
        if (path.isEmpty()) {
            clearBackgroundImage();
            return;
        }
        QString err;
        if (!loadBackgroundImageFromPath(path, &err) && !err.isEmpty()) {
            lastToolMessage_ = err;
            setNotice(err);
        }
    });
    topBar2->addWidget(modelTexCombo_);
    multiTileBgAction_ = addToolBtnTo(topBar2, QString::fromUtf8("多平铺"), "multi_tile",
                                      QString::fromUtf8("有 UV 象限显示背景贴图（Show Multi-Tile）：\n"
                                                        "仅在当前模型实际有 UV 分布的整数象限绘制背景贴图，空象限不画贴图；\n"
                                                        "背景贴图不常驻编辑器，关闭后再次打开默认关闭"),
                                      true, false);
    gridAction_ = addToolBtnTo(topBar2, QString::fromUtf8("网格线"), "grid",
                               QString::fromUtf8("显示 / 隐藏背景网格线（不影响 UDIM 边框与 UV 线框）"),
                               true, true);
    topBar2->addWidget(gridDensityCombo_);
    faceFillAction_ = addToolBtnTo(topBar2, QString::fromUtf8("3D面亮"), "face_3d",
                                   QString::fromUtf8("开启：3D 视口高亮填充整个选中面；关闭：3D 视口仅显示线框高亮"),
                                   true, true);
    seams3dAction_ = addToolBtnTo(topBar2, QString::fromUtf8("3D切线"), "seams_3d",
                                  QString::fromUtf8("在 3D 模型表面实时高亮显示 UV 切线 (接缝)"),
                                  true, true);
    QObject::connect(faceFillAction_, &QAction::toggled, this, &UVEditorPanel::setHighlight3dFaceFill);
    QObject::connect(seams3dAction_, &QAction::toggled, this, &UVEditorPanel::setShow3dSeams);
    hotboxAction_ = addToolBtnTo(topBar2, QString::fromUtf8("热盒:原版"), "hotbox",
                                 QString::fromUtf8("当前方案：方案 1（原版 · 4 组单层 8 方向）\n"
                                                   "点击切换为方案 2（Maya 2020 版 · 动态模式 + 二级径向子菜单）"),
                                 true, false);
    QObject::connect(hotboxAction_, &QAction::triggered, this, [this](bool checked) {
        setHotboxScheme(checked ? muv::HotboxScheme::Maya2020 : muv::HotboxScheme::Original);
    });
    topBar2->addSeparator();
    auto* similarCmd = addToolBtnTo(topBar2, QString::fromUtf8("相似"), "similar_faces", QString::fromUtf8("选择相似 UV 面"), false, false);
    auto* reloadCmd = addToolBtnTo(topBar2, QString::fromUtf8("刷新"), "reload", QString::fromUtf8("重新读取模型并聚焦视图"), false, false);
    QObject::connect(similarCmd, &QAction::triggered, this, [this]() { triggerToolkitAction(QStringLiteral("similar_faces")); });
    QObject::connect(reloadCmd, &QAction::triggered, this, [this]() { triggerToolkitAction(QStringLiteral("refresh")); });
    lockUvBtn_ = new QToolButton(topBar2);
    lockUvBtn_->setCheckable(true);
    lockUvBtn_->setChecked(false);
    lockUvBtn_->setIcon(uvIcon(QStringLiteral("lock_uv_open"), 16));
    lockUvBtn_->setIconSize(QSize(16, 16));
    lockUvBtn_->setText(QString::fromUtf8("锁定"));
    lockUvBtn_->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    lockUvBtn_->setFixedHeight(26);
    lockUvBtn_->setFocusPolicy(Qt::NoFocus);
    lockUvBtn_->setToolTip(QString::fromUtf8("锁定当前模型 UV：开启后即使在 3ds Max 中取消选择或点击空白处，\n"
                                             "UV 编辑器仍保留当前对象的显示与编辑；关闭后恢复跟随 Max 选区同步"));
    lockUvBtn_->setStyleSheet(QStringLiteral(
        "QToolButton:checked { background-color: #C8781A; border: 1px solid #F5B841; color: #FFFFFF; font-weight: 600; }"
        "QToolButton:checked:hover { background-color: #D88724; border: 1px solid #FFD06B; }"));
    topBar2->addWidget(lockUvBtn_);
    QObject::connect(lockUvBtn_, &QToolButton::toggled, this, [this](bool on) {
        if (updatingLockBtn_) {
            return;
        }
        if (on && !current_) {
            updatingLockBtn_ = true;
            lockUvBtn_->setChecked(false);
            lockUvBtn_->setIcon(uvIcon(QStringLiteral("lock_uv_open"), 16));
            updatingLockBtn_ = false;
            lastToolMessage_ = QString::fromUtf8("当前没有可锁定的模型 UV");
            setNotice(lastToolMessage_);
            return;
        }
        uvLocked_ = on;
        lockUvBtn_->setIcon(uvIcon(on ? QStringLiteral("lock_uv") : QStringLiteral("lock_uv_open"), 16));
        lastToolMessage_ = on ? QString::fromUtf8("已锁定当前模型 UV（取消 Max 选择不清空视口）")
                              : QString::fromUtf8("已解除 UV 锁定，恢复跟随 Max 选区同步");
        setNotice(lastToolMessage_);
        emit uvLockToggled(on);
    });
    topBar2->addSeparator();
    channelPrevBtn_ = new QToolButton(topBar2);
    channelPrevBtn_->setIcon(uvIcon(QStringLiteral("ch_prev"), 14));
    channelPrevBtn_->setIconSize(QSize(13, 13));
    channelPrevBtn_->setFixedSize(20, 26);
    channelPrevBtn_->setToolTip(QString::fromUtf8("上一个 UV 通道"));
    channelMenuBtn_ = new QToolButton(topBar2);
    channelMenuBtn_->setIcon(uvIcon(QStringLiteral("uv_channel"), 15));
    channelMenuBtn_->setIconSize(QSize(15, 15));
    channelMenuBtn_->setText(QStringLiteral("UV 1"));
    channelMenuBtn_->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
    channelMenuBtn_->setFixedHeight(26);
    channelMenuBtn_->setMinimumWidth(44);
    channelMenuBtn_->setToolTip(QString::fromUtf8("选择 UV 通道"));
    channelMenu_ = new QMenu(channelMenuBtn_);
    channelMenuBtn_->setMenu(channelMenu_);
    channelMenuBtn_->setPopupMode(QToolButton::InstantPopup);
    QObject::connect(channelMenu_, &QMenu::aboutToShow, this, &UVEditorPanel::rebuildChannelMenu);
    channelNextBtn_ = new QToolButton(topBar2);
    channelNextBtn_->setIcon(uvIcon(QStringLiteral("ch_next"), 14));
    channelNextBtn_->setIconSize(QSize(13, 13));
    channelNextBtn_->setFixedSize(20, 26);
    channelNextBtn_->setToolTip(QString::fromUtf8("下一个 UV 通道"));
    topBar2->addWidget(channelPrevBtn_);
    topBar2->addWidget(channelMenuBtn_);
    topBar2->addWidget(channelNextBtn_);
    QObject::connect(channelPrevBtn_, &QToolButton::clicked, this, [this]() { stepChannel(-1); });
    QObject::connect(channelNextBtn_, &QToolButton::clicked, this, [this]() { stepChannel(1); });
    root->addWidget(topBar1);
    root->addWidget(topBar2);
    demoCombo_ = new QComboBox(this);
    for (int i = 0; i < kDemoCount; ++i) {
        demoCombo_->addItem(QString::fromUtf8(kDemos[i].title));
    }
    demoCombo_->hide();
    demoLabel_ = new QLabel(this);
    demoLabel_->hide();
    selModeCombo_ = new QComboBox(this);
    for (const char* name : kSelModeNames) {
        selModeCombo_->addItem(QString::fromUtf8(name));
    }
    selModeCombo_->setCurrentIndex(3);
    selModeCombo_->hide();
    shadeCombo_ = new QComboBox(this);
    for (const char* n : {"Flat", "Texture", "HeatArea", "HeatAngle", "HeatTd"}) {
        shadeCombo_->addItem(QString::fromLatin1(n));
    }
    shadeCombo_->hide();
    transformCombo_ = new QComboBox(this);
    for (const char* n : {"Move", "Scale", "Rotate"}) {
        transformCombo_->addItem(QString::fromLatin1(n));
    }
    transformCombo_->hide();
    flattenCombo_ = new QComboBox(this);
    for (const char* n : {"LSCM", "ARAP", "SLIM"}) {
        flattenCombo_->addItem(QString::fromLatin1(n));
    }
    flattenCombo_->hide();
    auto* hv = new QWidget(this);
    hv->hide();
    selAllAction_ = new QAction(hv);
    selInvertAction_ = new QAction(hv);
    selClearAction_ = new QAction(hv);
    frameAction_ = new QAction(hv);
    facesAction_ = new QAction(hv);
    facesAction_->setCheckable(true);
    facesAction_->setChecked(true);
    wireAction_ = new QAction(hv);
    wireAction_->setCheckable(true);
    wireAction_->setChecked(true);
    checkerAction_ = new QAction(hv);
    checkerAction_->setCheckable(true);
    checkerAction_->setChecked(true);
    auto* mid = new QWidget(this);
    auto* ml = new QHBoxLayout(mid);
    ml->setContentsMargins(0, 0, 0, 0);
    ml->setSpacing(4);
    viewport_ = new UVViewport(mid);
    toolkit_ = new UVToolkit(mid);
    toolkit_->setFixedWidth(348);
    connect(toolkit_, &UVToolkit::channelChanged, this, [this](int channel) { requestChannel(channel); });
    ml->addWidget(viewport_, 1);
    ml->addWidget(toolkit_);
    root->addWidget(mid, 1);

    overlayBadge_ = new QLabel(viewport_);
    overlayBadge_->setStyleSheet(QStringLiteral("QLabel { background-color: rgba(20, 20, 20, 215); color: #E6E6E6; padding: 3px 8px; border-radius: 2px; font-size: 11px; }"));
    overlayBadge_->setAttribute(Qt::WA_TransparentForMouseEvents, true);
    overlayBadge_->move(8, 8);
    overlayBadge_->show();

    auto* status = new QStatusBar(this);
    status->setSizeGripEnabled(false);
    status->setFixedHeight(24);
    meshInfoLabel_ = new QLabel(QString::fromUtf8("当前模型: 无  UV 壳: 0  UV 点: 0  UV: 0, 0"), status);
    noticeLabel_ = new QLabel(status);
    phase5Label_ = new QLabel(QString::fromUtf8("接缝 0 · 密度 0"), status);
    selInfoLabel_ = new QLabel(QString::fromUtf8("孤岛 0"), status);
    cursorLabel_ = new QLabel(QStringLiteral("UV: --, --"), status);
    zoomLabel_ = new QLabel(QStringLiteral("Zoom: --"), status);
    noticeLabel_->setStyleSheet(QStringLiteral("color: #E0A855;"));
    noticeLabel_->setVisible(false);
    status->addWidget(meshInfoLabel_);
    status->addWidget(noticeLabel_, 1);
    phase5Label_->setVisible(false);
    selInfoLabel_->setVisible(false);
    status->addPermanentWidget(cursorLabel_);
    status->addPermanentWidget(zoomLabel_);
    root->addWidget(status);
    QObject::connect(demoCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &UVEditorPanel::onDemoIndexChanged);
    QObject::connect(frameAction_, &QAction::triggered, viewport_, &UVViewport::frameAll);
    QObject::connect(gridAction_, &QAction::toggled, this, [this](bool on) {
        if (viewport_) {
            viewport_->setShowGrid(on);
        }
        schedulePrefsSave();
    });
    QObject::connect(facesAction_, &QAction::toggled, viewport_, &UVViewport::setShowFaces);
    QObject::connect(wireAction_, &QAction::toggled, viewport_, &UVViewport::setShowWireframe);
    QObject::connect(checkerAction_, &QAction::toggled, viewport_, &UVViewport::setShowChecker);
    if (borderAction_) {
        QObject::connect(borderAction_, &QAction::triggered, this, [this](bool on) {
            viewport_->setShowBorders(on);
            schedulePrefsSave();
        });
    }
    if (udimAction_) {
        QObject::connect(udimAction_, &QAction::triggered, this, [this](bool on) {
            viewport_->setShowUdim(on);
            schedulePrefsSave();
        });
    }
    if (multiTileBgAction_) {
        QObject::connect(multiTileBgAction_, &QAction::triggered, this, [this](bool on) {
            viewport_->setShowMultiTileBg(on);
            lastToolMessage_ = on ? QString::fromUtf8("已开启：仅在有 UV 的象限显示背景贴图（不常驻）")
                                  : QString::fromUtf8("已关闭：多象限背景贴图（恢复单象限/常规模式）");
            setNotice(lastToolMessage_);
        });
    }
    if (gizmoAction_) {
        QObject::connect(gizmoAction_, &QAction::triggered, this, [this](bool on) {
            viewport_->setShowGizmo(on);
            schedulePrefsSave();
        });
    }
    if (isolateAction_) {
        QObject::connect(isolateAction_, &QAction::triggered, this, [this](bool on) {
            viewport_->setIsolateSelection(on);
            schedulePrefsSave();
        });
    }
    QObject::connect(shadeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), viewport_, &UVViewport::setShadeModeIndex);
    QObject::connect(viewport_, &UVViewport::cursorUvChanged, this, &UVEditorPanel::onCursorUvChanged);
    QObject::connect(viewport_, &UVViewport::viewChanged, this, &UVEditorPanel::onViewChanged);
    QObject::connect(viewport_, &UVViewport::selectionChanged, this, &UVEditorPanel::onViewportSelectionChanged);
    QObject::connect(viewport_, &UVViewport::editFinished, this, [this](bool) { updateSelInfo(); });
    QObject::connect(viewport_, &UVViewport::meshEdited, this, [this](bool) {
        updateMeshInfo();
        updateSelInfo();
        updatePhase5Info();
        emit meshChanged(currentLabel_, current_ ? static_cast<int>(current_->faceCount()) : 0);
    });
    QObject::connect(viewport_, &UVViewport::seamChanged, this, [this]() { updatePhase5Info(); });
    QObject::connect(viewport_, &UVViewport::historyChanged, this, &UVEditorPanel::updateUndoRedoState);
    QObject::connect(viewport_, &UVViewport::undoRequested, this, &UVEditorPanel::undo);
    QObject::connect(viewport_, &UVViewport::redoRequested, this, &UVEditorPanel::redo);
    QObject::connect(viewport_, &UVViewport::hotboxActionRequested, this,
                     [this](const QString& actionId) { handleToolkitAction(actionId); });
    // 后台核心计算（自动展开 / 自动打包）：状态栏提示 + 记录最近消息
    QObject::connect(viewport_, &UVViewport::asyncOpStarted, this, [this](const QString& label) {
        setNotice(QString::fromUtf8("%1：后台计算中，界面保持可用…").arg(label));
    });
    QObject::connect(viewport_, &UVViewport::asyncOpFinished, this, [this](const QString& label, bool ok, const QString& message) {
        const QString msg = ok ? QString::fromUtf8("%1：%2").arg(label, message)
                               : QString::fromUtf8("%1失败：%2").arg(label, message);
        lastToolMessage_ = msg;
        setNotice(msg);
        updateMeshInfo();
        updateSelInfo();
        updatePhase5Info();
    });
    QObject::connect(selModeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, &UVEditorPanel::onSelModeIndexChanged);
    QObject::connect(selAllAction_, &QAction::triggered, viewport_, &UVViewport::selectAll);
    QObject::connect(selInvertAction_, &QAction::triggered, viewport_, &UVViewport::invertSelection);
    QObject::connect(selClearAction_, &QAction::triggered, viewport_, &UVViewport::clearSelection);
    QObject::connect(transformCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
        viewport_->setTransformModeIndex(idx);
        updateOverlayBadge();
    });
    QObject::connect(snapCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int idx) {
        if (!snapCombo_ || idx < 0) {
            return;
        }
        const double dataStep = snapCombo_->itemData(idx).toDouble();
        if (dataStep <= 0.0) {
            viewport_->setSnapUseGridSubdivisions(true);
        } else {
            viewport_->setSnapStep(static_cast<float>(dataStep));
        }
    });
    toolkit_->setActionHandler([this](const std::string& actionId) {
        triggerToolkitAction(QString::fromStdString(actionId));
    });
    QObject::connect(toolkit_, &UVToolkit::softSelectionChanged, viewport_,
                      [this](bool on, float radius) { viewport_->setSoftSelection(on, radius); });
    viewport_->setSoftSelection(toolkit_->softSelectionEnabled(), toolkit_->softRadius());
    QObject::connect(toolkit_, &UVToolkit::snapEnabledChanged, this, &UVEditorPanel::setSnapEnabled);
    QObject::connect(toolkit_, &UVToolkit::snapTargetsChanged, this, &UVEditorPanel::setSnapTargets);
    QObject::connect(toolkit_, &UVToolkit::layoutPaddingChanged, this, [this](int) { schedulePrefsSave(); });
    QObject::connect(toolkit_, &UVToolkit::layoutMarginChanged, this, [this](int) { schedulePrefsSave(); });
    QObject::connect(toolkit_, &UVToolkit::layoutRegularChanged, this, [this](bool) { schedulePrefsSave(); });
    QObject::connect(toolkit_, &UVToolkit::relaxStrengthChanged, this, [this](int) { schedulePrefsSave(); });
    hotboxCustomPath_ = muvui::defaultCustomHotboxPath();
    viewport_->setOriginalHotboxConfig(muvui::loadCustomHotboxConfig(hotboxCustomPath_));
    // 调节目标密度 / 贴图分辨率时，若已开启 TD 偏差着色则自动刷新着色，并同步像素吸附分辨率。
    QObject::connect(toolkit_, &UVToolkit::densityParamsChanged, this, [this]() {
        if (viewport_ && toolkit_) {
            viewport_->setSnapPixelResolution(toolkit_->texSize());
        }
        refreshTexelDensityHeat();
    });
    viewport_->setSnapPixelResolution(toolkit_->texSize());
    setSnapTargets(muv::SnapGrid);
    setSnapEnabled(false); // 默认关闭拖拽吸附，同步顶部按钮 / 步长 / 工具箱复选框与视口
    syncHotboxActions();   // 热盒默认开启，同步顶部按钮 / 帮助菜单勾选态
    updateOverlayBadge();
    updateCheckerButton();
    updateTilingBadge();
    updateUndoRedoState();

    // 偏好防抖落盘：状态变化后 400 ms 写一次文件，避免拖动数值框时频繁 IO。
    prefsSaveTimer_ = new QTimer(this);
    prefsSaveTimer_->setSingleShot(true);
    prefsSaveTimer_->setInterval(400);
    QObject::connect(prefsSaveTimer_, &QTimer::timeout, this, [this]() {
        if (prefsDirty_) {
            savePrefs(nullptr);
        }
    });

    setDemoIndex(1);
}

UVEditorPanel::~UVEditorPanel()
{
    // 面板销毁（插件卸载 / 窗口关闭）时把未落盘的偏好写完。
    if (prefsDirty_ && !prefsPath_.isEmpty()) {
        savePrefs(nullptr);
    }
}

int UVEditorPanel::demoCount() const
{
    return kDemoCount;
}

QString UVEditorPanel::demoKey(int index) const
{
    if (index < 0 || index >= kDemoCount) return {};
    return QString::fromUtf8(kDemos[index].key);
}

QString UVEditorPanel::demoTitle(int index) const
{
    if (index < 0 || index >= kDemoCount) return {};
    return QString::fromUtf8(kDemos[index].title);
}

int UVEditorPanel::currentDemoIndex() const
{
    return demoCombo_ ? demoCombo_->currentIndex() : 0;
}

void UVEditorPanel::setDemoIndex(int index)
{
    if (index < 0 || index >= kDemoCount || !demoCombo_) {
        return;
    }
    if (demoCombo_->currentIndex() != index) {
        demoCombo_->setCurrentIndex(index);
        return;
    }
    onDemoIndexChanged(index);
}

bool UVEditorPanel::setDemoByKey(const QString& key)
{
    for (int i = 0; i < kDemoCount; ++i) {
        if (key.compare(QString::fromUtf8(kDemos[i].key), Qt::CaseInsensitive) == 0) {
            setDemoIndex(i);
            return true;
        }
    }
    return false;
}

void UVEditorPanel::onDemoIndexChanged(int index)
{
    if (index < 0 || index >= kDemoCount || updatingCombo_) {
        return;
    }
    auto mesh = std::make_shared<muv::Mesh>(kDemos[index].make());
    setEditable(true);
    setMesh(std::move(mesh), QString::fromUtf8(kDemos[index].title), false);
}

bool UVEditorPanel::isInteracting() const
{
    return viewport_ && viewport_->isInteracting();
}

void UVEditorPanel::setMesh(std::shared_ptr<muv::Mesh> mesh, const QString& label, bool preserveView)
{
    current_ = std::move(mesh);
    currentLabel_ = label;
    if (!current_) {
        hasInitialBaseline_ = false;
        initialBaseline_ = muv::UvState{};
        baselineLabel_.clear();
        baselineChannel_ = 1;
        // 无当前模型时取消背景贴图显示，避免背景贴图常驻编辑器。
        if (!backgroundImagePath_.isEmpty() || (viewport_ && viewport_->hasBackgroundImage())) {
            clearBackgroundImage();
        }
    } else {
        const int activeCh = currentChannel_ > 0 ? currentChannel_ : 1;
        const bool shouldCaptureBaseline = !preserveView || !hasInitialBaseline_ || label != baselineLabel_
                                           || activeCh != baselineChannel_;
        if (shouldCaptureBaseline) {
            initialBaseline_ = muv::UvState::capture(*current_);
            baselineLabel_ = label;
            baselineChannel_ = activeCh;
            hasInitialBaseline_ = true;
        }
    }
    viewport_->setMesh(current_, preserveView);
    if (!preserveView && hasEdgeAlignTarget_) {
        // 切换到另一模型：旧模型的对齐目标轮廓不再适用，静默清除。
        edgeAlignTarget_ = muv::TargetUvProfile{};
        hasEdgeAlignTarget_ = false;
        edgeAlignTargetLabel_.clear();
        viewport_->clearTargetOverlay();
        syncEdgeAlignDialog();
    }
    updateMeshInfo();
    updateSelInfo();
    updatePhase5Info();
    updateOverlayBadge();
    if (toolkit_) {
        toolkit_->setActiveSelMode(qBound(0, static_cast<int>(viewport_->selMode()), 3));
    }
    emit meshChanged(label, current_ ? static_cast<int>(current_->faceCount()) : 0);
    updateUndoRedoState();
    // 只读对象（如参数化几何体）首次点击右侧工具时已请求转为 Editable Poly：
    // 场景刷新把可编辑网格推送到面板后再自动继续执行刚才的工具动作。
    if (!pendingEditAction_.isEmpty() && current_) {
        const QString pending = pendingEditAction_;
        pendingEditAction_.clear();
        if (editable_) {
            QTimer::singleShot(0, this, [this, pending]() {
                if (editable_) {
                    handleToolkitAction(pending);
                }
            });
        }
    }
}

void UVEditorPanel::setSceneMode(bool enabled)
{
    sceneMode_ = enabled;
    if (demoCombo_) demoCombo_->setEnabled(!enabled);
    if (demoLabel_) demoLabel_->setEnabled(!enabled);
    // 场景模式使用 3ds Max 原生撤销/重做栈；本地历史关闭，避免双栈不一致。
    if (viewport_) {
        viewport_->setHistoryEnabled(!enabled);
    }
    updateUndoRedoState();
}

void UVEditorPanel::setMergedSelection(bool merged)
{
    mergedSelection_ = merged;
    if (toolkit_) {
        toolkit_->setMergedMode(merged);
    }
}

void UVEditorPanel::setEditable(bool editable)
{
    editable_ = editable;
    viewport_->setEditable(editable);
    if (phase5Bar_) phase5Bar_->setEnabled(editable_);
    // 右侧功能栏保持可点击：只读对象（参数化几何体 / 带修改器）点击工具时由
    // handleToolkitAction 给出明确原因，或请求插件将参数化几何体转为 Editable Poly 后继续，
    // 不再整栏禁用导致“点击毫无反应”。
    if (toolkit_) toolkit_->setEnabled(true);
}

void UVEditorPanel::setConfirmConvertEditable(bool on)
{
    if (confirmConvertEditable_ == on) {
        return;
    }
    confirmConvertEditable_ = on;
    schedulePrefsSave();
}

void UVEditorPanel::setNotice(const QString& notice)
{
    if (notice_ == notice) {
        return;
    }
    notice_ = notice;
    noticeLabel_->setText(notice);
    noticeLabel_->setToolTip(notice);
    noticeLabel_->setVisible(!notice.isEmpty());
}

void UVEditorPanel::reportHandlerError(const QString& text)
{
    handlerReportedError_ = true;
    lastToolMessage_ = text;
    setNotice(text);
}

void UVEditorPanel::setShowChecker(bool enabled)
{
    if (checkerAction_ && checkerAction_->isChecked() != enabled) {
        checkerAction_->setChecked(enabled); // toggled 信号已驱动 viewport
    } else if (viewport_) {
        viewport_->setShowChecker(enabled);
    }
    updateCheckerButton();
    pushCheckerMeshState();
    schedulePrefsSave();
}

void UVEditorPanel::setCheckerTiling(float u, float v)
{
    if (viewport_) {
        viewport_->setCheckerTiling(u, v);
    }
    updateTilingBadge();
    pushCheckerMeshState();
    schedulePrefsSave();
}

void UVEditorPanel::setCheckerDim(bool enabled)
{
    if (viewport_) {
        viewport_->setCheckerDim(enabled);
    }
    schedulePrefsSave();
}

CheckerMeshState UVEditorPanel::checkerMeshState() const
{
    CheckerMeshState state;
    if (!viewport_) {
        return state;
    }
    state.showChecker = viewport_->showChecker();
    state.onMesh = checkerOnMesh_ && checkerMeshArmed_;
    state.styleIndex = checkerStyleIndex(viewport_->checkerStyle());
    state.cells = viewport_->checkerCells();
    state.tilingU = viewport_->checkerTilingU();
    state.tilingV = viewport_->checkerTilingV();
    return state;
}

void UVEditorPanel::setCheckerMeshHandler(CheckerMeshHandler handler)
{
    checkerMeshHandler_ = std::move(handler);
}

void UVEditorPanel::setOverlay3DHandler(Overlay3DHandler handler)
{
    overlay3dHandler_ = std::move(handler);
    pushOverlay3D();
}

void UVEditorPanel::setSceneSubObjectQueryHandler(SceneSubObjectQueryHandler handler)
{
    sceneSubObjectQueryHandler_ = std::move(handler);
}

void UVEditorPanel::syncOverlay3DActions()
{
    QAction* const fillActions[] = {faceFillAction_, faceFillMenuAction_};
    for (QAction* act : fillActions) {
        if (act && act->isChecked() != highlight3dFaceFill_) {
            QSignalBlocker blocker(act);
            act->setChecked(highlight3dFaceFill_);
        }
    }
    QAction* const seamActions[] = {seams3dAction_, seams3dMenuAction_};
    for (QAction* act : seamActions) {
        if (act && act->isChecked() != show3dSeams_) {
            QSignalBlocker blocker(act);
            act->setChecked(show3dSeams_);
        }
    }
}

void UVEditorPanel::setHotboxEnabled(bool enabled)
{
    const bool changed = viewport_ && viewport_->hotboxEnabled() != enabled;
    if (viewport_) {
        viewport_->setHotboxEnabled(enabled);
    }
    syncHotboxActions();
    if (changed) {
        schedulePrefsSave();
        lastToolMessage_ = enabled
            ? QString::fromUtf8("已开启右键热盒（%1）")
                  .arg(hotboxScheme() == muv::HotboxScheme::Maya2020
                           ? QString::fromUtf8("方案 2：Maya 2020 版")
                           : QString::fromUtf8("方案 1：原版"))
            : QString::fromUtf8("已关闭右键热盒（左键编辑与快捷键保持可用）");
        setNotice(lastToolMessage_);
    }
}

bool UVEditorPanel::hotboxEnabled() const
{
    return !viewport_ || viewport_->hotboxEnabled();
}

void UVEditorPanel::setHotboxScheme(muv::HotboxScheme scheme)
{
    const bool changed = viewport_ && viewport_->hotboxScheme() != scheme;
    if (viewport_) {
        viewport_->setHotboxScheme(scheme);
    }
    syncHotboxActions();
    if (changed) {
        schedulePrefsSave();
        if (scheme == muv::HotboxScheme::Maya2020) {
            lastToolMessage_ = QString::fromUtf8(
                "已切换右键热盒：方案 2（Maya 2020 版 · 纯右键模式 / Shift+右键动态菜单 / Ctrl+右键选择转换）");
        } else {
            lastToolMessage_ = QString::fromUtf8(
                "已切换右键热盒：方案 1（原版 · Default / Ctrl / Shift / Alt 四组单层 8 方向）");
        }
        if (!hotboxEnabled()) {
            lastToolMessage_ += QString::fromUtf8("（当前热盒已关闭，可在帮助菜单重新开启）");
        }
        setNotice(lastToolMessage_);
    }
}

muv::HotboxScheme UVEditorPanel::hotboxScheme() const
{
    return viewport_ ? viewport_->hotboxScheme() : muv::HotboxScheme::Original;
}

void UVEditorPanel::toggleHotboxScheme()
{
    setHotboxScheme(muv::nextHotboxScheme(hotboxScheme()));
}

void UVEditorPanel::openCustomizeHotboxDialog()
{
    if (!viewport_) {
        return;
    }
    if (hotboxCustomPath_.isEmpty()) {
        hotboxCustomPath_ = muvui::defaultCustomHotboxPath();
    }
    muvui::HotboxCustomizeDialog dlg(viewport_->originalHotboxConfig(), this);
    if (dlg.exec() != QDialog::Accepted) {
        return;
    }
    QString err;
    if (dlg.resetRequested()) {
        muvui::resetCustomHotboxConfig(hotboxCustomPath_, &err);
        viewport_->setOriginalHotboxConfig(muvui::defaultOriginalHotboxConfig());
        lastToolMessage_ = QString::fromUtf8("已恢复原版右键热盒默认配置并生效");
        setNotice(lastToolMessage_);
        return;
    }
    if (muvui::saveCustomHotboxConfig(hotboxCustomPath_, dlg.config(), &err)) {
        viewport_->setOriginalHotboxConfig(dlg.config());
        lastToolMessage_ = QString::fromUtf8("自定义原版热盒已保存并生效");
    } else {
        viewport_->setOriginalHotboxConfig(dlg.config());
        lastToolMessage_ = QString::fromUtf8("自定义原版热盒已生效（写入失败：%1）").arg(err);
    }
    setNotice(lastToolMessage_);
}

void UVEditorPanel::syncHotboxActions()
{
    const bool on = hotboxEnabled();
    if (hotboxMenuAction_ && hotboxMenuAction_->isChecked() != on) {
        QSignalBlocker blocker(hotboxMenuAction_);
        hotboxMenuAction_->setChecked(on);
    }
    if (hotboxAction_) {
        const bool isMaya = (hotboxScheme() == muv::HotboxScheme::Maya2020);
        QSignalBlocker blocker(hotboxAction_);
        hotboxAction_->setChecked(isMaya);
        hotboxAction_->setIcon(uvIcon(isMaya ? QStringLiteral("hotbox_maya") : QStringLiteral("hotbox"), 16));
        hotboxAction_->setText(isMaya ? QString::fromUtf8("热盒:Maya") : QString::fromUtf8("热盒:原版"));
        QString tip = isMaya
            ? QString::fromUtf8(
                  "当前热盒：方案 2（Maya 2020 版）— 点击切换回方案 1（原版）\n"
                  "• 纯右键：组件模式切换（顶点与 UV 在本插件中共用点层级，可分别切换 Shift+右键 对应菜单）\n"
                  "• Shift+右键：按当前子对象模式动态切换 8 方向菜单，支持二级径向子菜单（悬停 150ms 或继续外划展开）\n"
                  "• Ctrl+右键：选择转换（8 方向 + 二级子菜单）；回到圆心或按 Esc 取消")
            : QString::fromUtf8(
                  "当前热盒：方案 1（原版）— 点击切换为方案 2（Maya 2020 版）\n"
                  "• 右键 / Shift+右键 / Ctrl+右键 / Alt+右键 四组单层 8 方向\n"
                  "• 按住右键滑向方向松手触发，回到圆心或按 Esc 取消");
        if (!on) {
            tip += QString::fromUtf8("\n（提示：右键热盒当前已在「帮助」菜单中关闭）");
        }
        hotboxAction_->setToolTip(tip);
    }
}

void UVEditorPanel::pushOverlay3D()
{
    if (overlay3dHandler_) {
        overlay3dHandler_(highlight3dFaceFill_, show3dSeams_);
    }
}

void UVEditorPanel::setHighlight3dFaceFill(bool enabled)
{
    highlight3dFaceFill_ = enabled;
    syncOverlay3DActions();
    schedulePrefsSave();
    pushOverlay3D();
    const QString text = enabled ? QString::fromUtf8("已开启 3D 视口选中面高亮填充")
                                 : QString::fromUtf8("已关闭 3D 视口选中面高亮填充（仅线框高亮）");
    lastToolMessage_ = text;
    setNotice(text);
}

void UVEditorPanel::setShow3dSeams(bool enabled)
{
    show3dSeams_ = enabled;
    syncOverlay3DActions();
    schedulePrefsSave();
    pushOverlay3D();
    const QString text = enabled ? QString::fromUtf8("已开启 3D 模型表面 UV 切线显示")
                                 : QString::fromUtf8("已关闭 3D 模型表面 UV 切线显示");
    lastToolMessage_ = text;
    setNotice(text);
}

void UVEditorPanel::setSeamColor(const QString& hexColor)
{
    const QColor color(hexColor);
    if (!color.isValid()) {
        return;
    }
    const QString normalized = color.name().toUpper();
    if (seamColor_ == normalized) {
        return;
    }
    seamColor_ = normalized;
    schedulePrefsSave();
    pushOverlay3D();
    const QString text = QString::fromUtf8("3D 切线颜色：%1").arg(seamColor_);
    lastToolMessage_ = text;
    setNotice(text);
}

void UVEditorPanel::setFaceFillStrength(float strength)
{
    const float clamped = std::min(1.0f, std::max(0.0f, strength));
    if (std::fabs(faceFillStrength_ - clamped) < 1e-4f) {
        return;
    }
    faceFillStrength_ = clamped;
    schedulePrefsSave();
    pushOverlay3D();
    const QString text = QString::fromUtf8("3D 面亮强度：%1%").arg(static_cast<int>(std::lround(clamped * 100.0f)));
    lastToolMessage_ = text;
    setNotice(text);
}

void UVEditorPanel::setCheckerOnMesh(bool enabled)
{
    if (checkerOnMesh_ == enabled) {
        return;
    }
    checkerOnMesh_ = enabled;
    if (enabled) {
        checkerMeshArmed_ = true; // 显式勾选映射开关即视为用户授权
    }
    if (checkerOnMeshAction_ && checkerOnMeshAction_->isChecked() != enabled) {
        QSignalBlocker blocker(checkerOnMeshAction_);
        checkerOnMeshAction_->setChecked(enabled);
    }
    pushCheckerMeshState();
    schedulePrefsSave();
    const QString text = enabled
        ? (viewport_ && viewport_->showChecker()
               ? QString::fromUtf8("已开启 3D 模型表面棋盘格映射")
               : QString::fromUtf8("已开启 3D 模型表面映射（左键点击「棋盘格」后生效）"))
        : QString::fromUtf8("已关闭 3D 模型表面映射并还原原始材质");
    lastToolMessage_ = text;
    setNotice(text);
}

void UVEditorPanel::checkerLeftClick()
{
    if (!viewport_) {
        return;
    }
    checkerMeshArmed_ = true;
    if (!viewport_->showChecker()) {
        setShowChecker(true);
        const CheckerStyle style = viewport_->checkerStyle();
        const QString text = QString::fromUtf8("已开启棋盘格：%1 (%2/%3) · Tiling %4%5（左键切换，右键关闭）")
                                 .arg(checkerStyleName(style))
                                 .arg(checkerStyleIndex(style) + 1)
                                 .arg(kCheckerStyleCount)
                                 .arg(formatTilingNumber(viewport_->checkerTilingU()))
                                 .arg(checkerOnMesh_ ? QString::fromUtf8("，已映射到 3D 模型表面") : QString::fromUtf8("（仅 2D 视口）"));
        lastToolMessage_ = text;
        setNotice(text);
        return;
    }
    cycleCheckerStyle();
}

void UVEditorPanel::checkerRightClick()
{
    if (viewport_ && viewport_->showChecker()) {
        setShowChecker(false);
        const QString text = QString::fromUtf8("已关闭棋盘格（已还原 3D 模型原始材质）");
        lastToolMessage_ = text;
        setNotice(text);
        return;
    }
    // 未开启棋盘格时右键：还原 3D 侧可能残留的临时棋盘格材质。
    if (sceneCommandHandler_) {
        runSceneCommand(QStringLiteral("checker_restore"), 0, 0, QString::fromUtf8("已还原 3D 模型原始材质"));
    }
}

void UVEditorPanel::cycleCheckerStyle()
{
    if (!viewport_) {
        return;
    }
    checkerMeshArmed_ = true;
    const int next = (checkerStyleIndex(viewport_->checkerStyle()) + 1) % kCheckerStyleCount;
    viewport_->setCheckerStyle(checkerStyleAt(next));
    if (!viewport_->showChecker()) {
        viewport_->setShowChecker(true);
    }
    updateCheckerButton();
    pushCheckerMeshState();
    schedulePrefsSave();
    const CheckerStyle style = viewport_->checkerStyle();
    const QString text = QString::fromUtf8("棋盘格样式已切换：%1 (%2/%3) · Tiling %4（左键切换，右键关闭）")
                             .arg(checkerStyleName(style))
                             .arg(checkerStyleIndex(style) + 1)
                             .arg(kCheckerStyleCount)
                             .arg(formatTilingNumber(viewport_->checkerTilingU()));
    lastToolMessage_ = text;
    setNotice(text);
}

void UVEditorPanel::updateCheckerButton()
{
    if (!checkerBtn_ || !viewport_) {
        return;
    }
    const bool on = viewport_->showChecker();
    if (checkerBtn_->isChecked() != on) {
        checkerBtn_->setChecked(on);
    }
    const CheckerStyle style = viewport_->checkerStyle();
    checkerBtn_->setToolTip(QString::fromUtf8("左键：开启棋盘格 / 切换下一套样式（当前 %1/%2 %3）\n右键：关闭棋盘格并还原 3D 模型材质")
                                .arg(checkerStyleIndex(style) + 1)
                                .arg(kCheckerStyleCount)
                                .arg(checkerStyleName(style)));
}

void UVEditorPanel::pushCheckerMeshState()
{
    if (!checkerMeshHandler_) {
        return;
    }
    QString message;
    checkerMeshHandler_(checkerMeshState(), &message);
    if (!message.isEmpty()) {
        setNotice(message);
    }
}

void UVEditorPanel::setPrefsPath(const QString& path)
{
    prefsPath_ = path;
}

UiPrefs UVEditorPanel::currentPrefs() const
{
    UiPrefs prefs;
    if (viewport_) {
        prefs.showChecker = viewport_->showChecker();
        prefs.checkerStyleId = checkerStyleId(viewport_->checkerStyle());
        prefs.checkerCells = viewport_->checkerCells();
        prefs.checkerStrength = static_cast<double>(viewport_->checkerStrength());
        prefs.checkerTilingU = static_cast<double>(viewport_->checkerTilingU());
        prefs.checkerTilingV = static_cast<double>(viewport_->checkerTilingV());
        prefs.checkerDim = viewport_->checkerDim();
        prefs.showGrid = viewport_->showGrid();
        prefs.gridSubdivisions = viewport_->gridSubdivisions();
        prefs.snapTargets = viewport_->snapTargets();
        prefs.showUdim = viewport_->showUdim();
        prefs.showTransformBox = viewport_->showTransformBox();
        prefs.showGizmo = viewport_->showGizmo();
        prefs.gizmoScale = static_cast<double>(viewport_->gizmoScale());
        prefs.showFaces = viewport_->showFaces();
        prefs.showWireframe = viewport_->showWireframe();
        prefs.showBorders = viewport_->showBorders();
        prefs.isolateSelection = viewport_->isolateSelection();
    }
    prefs.checkerOnMesh = checkerOnMesh_;
    prefs.highlight3dFaceFill = highlight3dFaceFill_;
    prefs.show3dSeams = show3dSeams_;
    prefs.hotboxEnabled = hotboxEnabled();
    prefs.hotboxScheme = static_cast<int>(hotboxScheme());
    prefs.layoutRegular = !toolkit_ || toolkit_->layoutRegular();
    prefs.layoutPadding = toolkit_ ? toolkit_->layoutPadding() : 8;
    prefs.layoutMargin = toolkit_ ? toolkit_->layoutMargin() : 2;
    prefs.relaxStrength = toolkit_ ? toolkit_->relaxStrength() : 2;
    prefs.confirmConvertEditable = confirmConvertEditable_;
    prefs.seamColor = seamColor_;
    prefs.faceFillStrength = static_cast<double>(faceFillStrength_);
    prefs.backgroundImage = backgroundImagePath_;
    prefs.backgroundMode = backgroundMode_;
    prefs.windowSizeVersion = windowSizeVersion_;
    prefs.windowWidth = windowWidth_;
    prefs.windowHeight = windowHeight_;
    prefs.windowSizeMigrated = windowSizeMigrated_;
    return prefs;
}

void UVEditorPanel::setWindowSizePref(int width, int height, bool scheduleSave)
{
    if (width < muvui::kMinWindowWidth || height < muvui::kMinWindowHeight) {
        return;
    }
    if (windowSizeVersion_ == muvui::kWindowSizeVersion
        && windowWidth_ == width && windowHeight_ == height) {
        return;
    }
    windowSizeVersion_ = muvui::kWindowSizeVersion;
    windowWidth_ = width;
    windowHeight_ = height;
    windowSizeMigrated_ = false;
    if (scheduleSave) {
        schedulePrefsSave();
    }
}

void UVEditorPanel::schedulePrefsSave()
{
    if (prefsPath_.isEmpty()) {
        return;
    }
    prefsDirty_ = true;
    if (prefsSaveTimer_) {
        prefsSaveTimer_->start();
    }
}

bool UVEditorPanel::savePrefs(QString* message)
{
    if (prefsPath_.isEmpty()) {
        if (message) {
            *message = QString::fromUtf8("未启用偏好持久化");
        }
        return false;
    }
    QString error;
    const bool ok = uiprefs::save(prefsPath_, currentPrefs(), &error);
    if (ok) {
        prefsDirty_ = false;
    }
    if (message) {
        *message = ok ? QString::fromUtf8("偏好已保存：%1").arg(prefsPath_)
                      : (error.isEmpty() ? QString::fromUtf8("偏好保存失败") : error);
    }
    return ok;
}

void UVEditorPanel::applyPrefs(const UiPrefs& prefs)
{
    if (!viewport_) {
        return;
    }

    // 样式：按 ID 匹配，未知 ID 回退到默认样式。
    CheckerStyle style = CheckerStyle::NumberedColor;
    for (int i = 0; i < kCheckerStyleCount; ++i) {
        const CheckerStyle candidate = checkerStyleAt(i);
        if (prefs.checkerStyleId.compare(checkerStyleId(candidate), Qt::CaseInsensitive) == 0) {
            style = candidate;
            break;
        }
    }
    viewport_->setCheckerStyle(style);
    viewport_->setCheckerCells(prefs.checkerCells);
    viewport_->setCheckerStrength(static_cast<float>(prefs.checkerStrength));
    viewport_->setCheckerTiling(static_cast<float>(prefs.checkerTilingU),
                                static_cast<float>(prefs.checkerTilingV));
    viewport_->setCheckerDim(prefs.checkerDim);
    viewport_->setShowChecker(prefs.showChecker);
    viewport_->setShowGrid(prefs.showGrid);
    if (gridAction_ && gridAction_->isChecked() != prefs.showGrid) {
        QSignalBlocker blocker(gridAction_);
        gridAction_->setChecked(prefs.showGrid);
    }
    viewport_->setGridSubdivisions(prefs.gridSubdivisions);
    syncGridDensityControls();
    setSnapTargets(prefs.snapTargets);
    viewport_->setShowUdim(prefs.showUdim);
    viewport_->setShowTransformBox(prefs.showTransformBox);
    viewport_->setShowGizmo(prefs.showGizmo);
    viewport_->setGizmoScale(static_cast<float>(prefs.gizmoScale));
    viewport_->setShowFaces(prefs.showFaces);
    viewport_->setShowWireframe(prefs.showWireframe);
    if (facesAction_ && facesAction_->isChecked() != prefs.showFaces) {
        QSignalBlocker blocker(facesAction_);
        facesAction_->setChecked(prefs.showFaces);
    }
    if (wireAction_ && wireAction_->isChecked() != prefs.showWireframe) {
        QSignalBlocker blocker(wireAction_);
        wireAction_->setChecked(prefs.showWireframe);
    }
    syncShadeButtons();
    viewport_->setShowBorders(prefs.showBorders);
    viewport_->setIsolateSelection(prefs.isolateSelection);
    if (borderAction_ && borderAction_->isChecked() != prefs.showBorders) {
        QSignalBlocker blocker(borderAction_);
        borderAction_->setChecked(prefs.showBorders);
    }
    if (udimAction_ && udimAction_->isChecked() != prefs.showUdim) {
        QSignalBlocker blocker(udimAction_);
        udimAction_->setChecked(prefs.showUdim);
    }
    if (transformBoxMenuAction_ && transformBoxMenuAction_->isChecked() != prefs.showTransformBox) {
        QSignalBlocker blocker(transformBoxMenuAction_);
        transformBoxMenuAction_->setChecked(prefs.showTransformBox);
    }
    if (gizmoAction_ && gizmoAction_->isChecked() != prefs.showGizmo) {
        QSignalBlocker blocker(gizmoAction_);
        gizmoAction_->setChecked(prefs.showGizmo);
    }
    if (isolateAction_ && isolateAction_->isChecked() != prefs.isolateSelection) {
        QSignalBlocker blocker(isolateAction_);
        isolateAction_->setChecked(prefs.isolateSelection);
    }

    highlight3dFaceFill_ = prefs.highlight3dFaceFill;
    show3dSeams_ = prefs.show3dSeams;
    viewport_->setHotboxEnabled(prefs.hotboxEnabled);
    viewport_->setHotboxScheme(prefs.hotboxScheme == 1 ? muv::HotboxScheme::Maya2020 : muv::HotboxScheme::Original);
    syncHotboxActions();
    if (toolkit_) {
        toolkit_->setLayoutRegular(prefs.layoutRegular);
        toolkit_->setLayoutPadding(prefs.layoutPadding);
        toolkit_->setLayoutMargin(prefs.layoutMargin);
        toolkit_->setRelaxStrength(prefs.relaxStrength);
    }
    confirmConvertEditable_ = prefs.confirmConvertEditable;
    seamColor_ = prefs.seamColor.isEmpty() ? QStringLiteral("#28F55F") : prefs.seamColor.toUpper();
    faceFillStrength_ = static_cast<float>(std::min(1.0, std::max(0.0, prefs.faceFillStrength)));
    syncOverlay3DActions();
    pushOverlay3D();

    checkerOnMesh_ = prefs.checkerOnMesh;
    if (checkerOnMeshAction_ && checkerOnMeshAction_->isChecked() != checkerOnMesh_) {
        QSignalBlocker blocker(checkerOnMeshAction_);
        checkerOnMeshAction_->setChecked(checkerOnMesh_);
    }

    // 背景贴图不常驻编辑器：关闭编辑器后再次打开时默认关闭（不强行恢复上次背景图与多平铺状态）。
    backgroundImagePath_.clear();
    backgroundMode_ = QStringLiteral("single");
    viewport_->clearBackgroundImage();
    viewport_->setShowMultiTileBg(false);
    if (multiTileBgAction_ && multiTileBgAction_->isChecked()) {
        QSignalBlocker blocker(multiTileBgAction_);
        multiTileBgAction_->setChecked(false);
    }

    // 载入偏好属于“恢复显示状态”，不算用户显式授权 3D 映射。
    checkerMeshArmed_ = false;
    windowSizeVersion_ = prefs.windowSizeVersion;
    windowWidth_ = prefs.windowWidth;
    windowHeight_ = prefs.windowHeight;
    windowSizeMigrated_ = prefs.windowSizeMigrated;
    updateCheckerButton();
    updateTilingBadge();
}

bool UVEditorPanel::resetUiToDefaults(bool confirm)
{
    if (!viewport_) {
        return false;
    }
    if (confirm) {
        const QMessageBox::StandardButton ans = QMessageBox::question(
            this,
            QString::fromUtf8("重置 UV 编辑器 UI"),
            QString::fromUtf8("确定将 UV 编辑器所有界面偏好恢复默认，并将窗口尺寸重置为 %1x%2 并居中吗？\n\n（不会修改场景模型的任何 UV 数据）")
                .arg(muvui::kDefaultWindowWidth)
                .arg(muvui::kDefaultWindowHeight),
            QMessageBox::Yes | QMessageBox::No,
            QMessageBox::No);
        if (ans != QMessageBox::Yes) {
            return false;
        }
    }

    const UiPrefs defaults;
    applyPrefs(defaults);
    setShadeModeIndex(0);
    setSnapEnabled(false);
    if (snapCombo_) {
        QSignalBlocker blocker(snapCombo_);
        snapCombo_->setCurrentIndex(0);
    }

    int targetW = muvui::kDefaultWindowWidth;
    int targetH = muvui::kDefaultWindowHeight;
    if (QWidget* win = window()) {
        QScreen* screen = win->windowHandle() ? win->windowHandle()->screen() : nullptr;
        if (!screen) {
            screen = QGuiApplication::screenAt(win->frameGeometry().center());
        }
        if (!screen) {
            screen = QGuiApplication::primaryScreen();
        }
        const QRect avail = screen ? screen->availableGeometry() : QRect(0, 0, 1920, 1080);
        const muvui::WindowSizeResult sz = muvui::resolveWindowSize(
            muvui::kWindowSizeVersion, 0, 0, avail.width(), avail.height(), 40);
        targetW = sz.width;
        targetH = sz.height;
        const QRect refRect = (win->parentWidget() && win->parentWidget()->isVisible())
            ? win->parentWidget()->frameGeometry()
            : avail;
        int x = refRect.center().x() - sz.width / 2;
        int y = refRect.center().y() - sz.height / 2;
        x = qBound(avail.left() + 20, x, qMax(avail.left() + 20, avail.right() - sz.width - 19));
        y = qBound(avail.top() + 20, y, qMax(avail.top() + 20, avail.bottom() - sz.height - 39));
        win->setGeometry(x, y, sz.width, sz.height);
    }
    setWindowSizePref(targetW, targetH, false);
    if (!prefsPath_.isEmpty()) {
        savePrefs(nullptr);
    }
    viewport_->update();
    updateOverlayBadge();
    const QString msg = QString::fromUtf8("已重置 UV 编辑器 UI 偏好与窗口尺寸 (%1x%2)").arg(targetW).arg(targetH);
    lastToolMessage_ = msg;
    setNotice(msg);
    return true;
}

bool UVEditorPanel::loadPrefs(QString* message)
{
    if (prefsPath_.isEmpty() || !viewport_) {
        if (message) {
            *message = QString::fromUtf8("未启用偏好持久化");
        }
        return false;
    }
    bool ok = false;
    const UiPrefs prefs = uiprefs::load(prefsPath_, &ok);
    if (!ok) {
        if (message) {
            *message = QString::fromUtf8("未找到偏好文件，使用默认设置：%1").arg(prefsPath_);
        }
        return false;
    }

    applyPrefs(prefs);
    prefsDirty_ = prefs.windowSizeMigrated;
    if (prefs.windowSizeMigrated) {
        schedulePrefsSave();
    }
    if (message) {
        *message = QString::fromUtf8("已载入偏好：%1").arg(prefsPath_);
    }
    return true;
}

void UVEditorPanel::updateTilingBadge()
{
    if (!tilingBtn_ || !viewport_) {
        return;
    }
    const float u = viewport_->checkerTilingU();
    const float v = viewport_->checkerTilingV();
    const QString su = formatTilingNumber(u);
    const QString sv = formatTilingNumber(v);
    const QString badge = std::fabs(u - v) < 1e-4f ? QStringLiteral("%1x").arg(su)
                                                   : QString::fromUtf8("%1x%2").arg(su, sv);
    tilingBtn_->setText(badge); // 纯 ASCII 文本，箭头由 chevron_down 图标提供
}

void UVEditorPanel::setShowGrid(bool enabled)
{
    if (gridAction_ && gridAction_->isChecked() != enabled) {
        gridAction_->setChecked(enabled); // toggled 信号已驱动 viewport
    } else if (viewport_) {
        viewport_->setShowGrid(enabled);
    }
    schedulePrefsSave();
}

void UVEditorPanel::setGridSubdivisions(int subdivisions)
{
    const int clamped = std::min(1024, std::max(16, subdivisions));
    if (viewport_) {
        viewport_->setGridSubdivisions(clamped);
    }
    syncGridDensityControls();
    schedulePrefsSave();
}

void UVEditorPanel::syncGridDensityControls()
{
    const int subdiv = viewport_ ? viewport_->gridSubdivisions() : 64;
    if (gridDensityCombo_) {
        QSignalBlocker blocker(gridDensityCombo_);
        const int idx = gridDensityCombo_->findData(subdiv);
        if (idx >= 0) {
            gridDensityCombo_->setCurrentIndex(idx);
        }
    }
    for (QAction* act : gridDensityActions_) {
        if (!act) {
            continue;
        }
        QSignalBlocker blocker(act);
        act->setChecked(act->data().toInt() == subdiv);
    }
}

void UVEditorPanel::setShowFaces(bool enabled)
{
    if (facesAction_ && facesAction_->isChecked() != enabled) {
        facesAction_->setChecked(enabled);
    } else if (viewport_) {
        viewport_->setShowFaces(enabled);
    }
    syncShadeButtons();
    schedulePrefsSave();
}

void UVEditorPanel::setShowWireframe(bool enabled)
{
    if (wireAction_ && wireAction_->isChecked() != enabled) {
        wireAction_->setChecked(enabled);
    } else if (viewport_) {
        viewport_->setShowWireframe(enabled);
    }
    schedulePrefsSave();
}

void UVEditorPanel::setShadeModeIndex(int index)
{
    if (!shadeCombo_) {
        return;
    }
    index = qBound(0, index, shadeCombo_->count() - 1);
    if (shadeCombo_->currentIndex() == index) {
        viewport_->setShadeModeIndex(index);
    } else {
        shadeCombo_->setCurrentIndex(index);
    }
    syncShadeButtons();
}

void UVEditorPanel::syncShadeButtons()
{
    if (!viewport_) {
        return;
    }
    const bool facesOn = viewport_->showFaces();
    const UVViewport::ShadeMode mode = viewport_->shadeMode();
    const bool isWire = !facesOn;
    const bool isDist = facesOn && (mode == UVViewport::ShadeMode::HeatArea || mode == UVViewport::ShadeMode::HeatAngle);
    const bool isShade = facesOn && (mode == UVViewport::ShadeMode::Flat || mode == UVViewport::ShadeMode::Texture);
    auto setCheckedSilent = [](QAction* a, bool checked) {
        if (a && a->isChecked() != checked) {
            QSignalBlocker blocker(a);
            a->setChecked(checked);
        }
    };
    setCheckedSilent(wireBtn_, isWire);
    setCheckedSilent(shadeBtn_, isShade);
    setCheckedSilent(distBtn_, isDist);
}

int UVEditorPanel::shadeModeIndex() const
{
    return shadeCombo_ ? shadeCombo_->currentIndex() : 0;
}

void UVEditorPanel::keyPressEvent(QKeyEvent* e)
{
    // 文本输入 / 数值微调框获得焦点时不拦截字母与数字，保证对话框内正常输入。
    QWidget* fw = QApplication::focusWidget();
    const bool textEditing = fw && (qobject_cast<QLineEdit*>(fw) || qobject_cast<QAbstractSpinBox*>(fw));
    const Qt::KeyboardModifiers mods = e->modifiers();
    if (!textEditing && (mods & Qt::ControlModifier) != 0) {
        if (e->key() == Qt::Key_Z) {
            if (mods & Qt::ShiftModifier) {
                redo();
            } else {
                undo();
            }
            e->accept();
            return;
        }
        if (e->key() == Qt::Key_Y) {
            redo();
            e->accept();
            return;
        }
    }
    // Alt+P：取消钉住选中 UV（对齐 RizomUV）
    if (!textEditing && (mods & Qt::AltModifier) != 0
        && !(mods & (Qt::ControlModifier | Qt::MetaModifier | Qt::ShiftModifier))) {
        if (e->key() == Qt::Key_P) {
            handleToolkitAction(QStringLiteral("unpin_uvs"));
            e->accept();
            return;
        }
    }
    if (!textEditing) {
        const int gizmoDir = muvui::matchGizmoScaleKey(e->key(), static_cast<unsigned int>(mods), textEditing);
        if (gizmoDir != 0 && viewport_) {
            viewport_->stepGizmoScale(gizmoDir);
            schedulePrefsSave();
            lastToolMessage_ = QString::fromUtf8("坐标轴 / 变换框缩放：%1%")
                                   .arg(qRound(viewport_->gizmoScale() * 100.0f));
            setNotice(lastToolMessage_);
            e->accept();
            return;
        }
    }
    if (!textEditing && !(mods & (Qt::ControlModifier | Qt::AltModifier | Qt::MetaModifier))) {
        const bool shift = (mods & Qt::ShiftModifier) != 0;
        switch (e->key()) {
        case Qt::Key_1:
            setSelModeIndex(0);
            e->accept();
            return;
        case Qt::Key_2:
            setSelModeIndex(1);
            e->accept();
            return;
        case Qt::Key_3:
            setSelModeIndex(2);
            e->accept();
            return;
        case Qt::Key_4:
            setSelModeIndex(3);
            e->accept();
            return;
        // 与 3ds Max / Maya 一致的工具快捷键：Q 选择、W 移动、E 旋转、R 缩放、T 多功能变换框。
        // Max 全局加速键在本浮窗激活期间被禁用，必须由编辑器自身消费这组按键。
        case Qt::Key_T:
            setToolMode(4);
            e->accept();
            return;
        case Qt::Key_Q:
            setToolMode(0);
            e->accept();
            return;
        case Qt::Key_W:
            setToolMode(1);
            e->accept();
            return;
        case Qt::Key_E:
            setToolMode(2);
            e->accept();
            return;
        case Qt::Key_R:
            setToolMode(3);
            e->accept();
            return;
        // 聚焦全部 UV：F（无修饰键）；聚焦选中/全部 UV：Z（无修饰键，对齐热盒「聚焦选中 [Z]」）
        case Qt::Key_F:
            if (!shift && viewport_) {
                viewport_->frameAll();
                e->accept();
                return;
            }
            break;
        case Qt::Key_Z:
            if (!shift && viewport_) {
                viewport_->frameSelectionOrAll();
                e->accept();
                return;
            }
            break;
        // 水平 / 垂直边约束（无修饰键，受 textEditing 焦点保护）
        case Qt::Key_H:
            if (!shift) {
                handleToolkitAction(QStringLiteral("constrain_edge_h"));
                e->accept();
                return;
            }
            break;
        case Qt::Key_V:
            if (!shift) {
                handleToolkitAction(QStringLiteral("constrain_edge_v"));
                e->accept();
                return;
            }
            break;
        // 对齐 RizomUV 常用 UV 操作快捷键：
        // C 切开、S / Shift+C 移动并缝合、U 自动展开、O 优化松弛、P 自动打包、Shift+P 钉住选中 UV、Shift+A 平面投影（自动）
        case Qt::Key_A:
            if (shift) {
                handleToolkitAction(QStringLiteral("proj_planar_auto"));
                e->accept();
                return;
            }
            break;
        case Qt::Key_C:
            handleToolkitAction(shift ? QStringLiteral("move_sew") : QStringLiteral("cut"));
            e->accept();
            return;
        case Qt::Key_S:
            if (!shift) {
                handleToolkitAction(QStringLiteral("move_sew"));
                e->accept();
                return;
            }
            break;
        case Qt::Key_U:
            if (!shift) {
                handleToolkitAction(QStringLiteral("unfold"));
                e->accept();
                return;
            }
            break;
        case Qt::Key_O:
            if (!shift) {
                handleToolkitAction(QStringLiteral("optimize"));
                e->accept();
                return;
            }
            break;
        case Qt::Key_P:
            handleToolkitAction(shift ? QStringLiteral("pin_uvs") : QStringLiteral("pack"));
            e->accept();
            return;
        default:
            break;
        }
    }
    QWidget::keyPressEvent(e);
}

void UVEditorPanel::setSceneCommandHandler(SceneCommandHandler handler)
{
    sceneCommandHandler_ = std::move(handler);
}

void UVEditorPanel::setAvailableChannels(const std::vector<int>& channels, int currentChannel)
{
    channels_ = channels;
    if (channels_.empty()) {
        channels_.push_back(currentChannel > 0 ? currentChannel : 1);
    }
    std::sort(channels_.begin(), channels_.end());
    channels_.erase(std::unique(channels_.begin(), channels_.end()), channels_.end());
    if (currentChannel > 0) {
        currentChannel_ = currentChannel;
    }
    if (toolkit_) {
        toolkit_->setChannels(channels_, currentChannel_);
    }
    if (channelMenuBtn_) {
        channelMenuBtn_->setText(QStringLiteral("UV %1").arg(currentChannel_));
    }
    rebuildChannelMenu();
}

void UVEditorPanel::setUvLocked(bool locked, bool emitSignal)
{
    if (locked && !current_) {
        locked = false;
    }
    const bool changed = (uvLocked_ != locked);
    uvLocked_ = locked;
    if (lockUvBtn_) {
        updatingLockBtn_ = true;
        lockUvBtn_->setChecked(locked);
        lockUvBtn_->setIcon(uvIcon(locked ? QStringLiteral("lock_uv") : QStringLiteral("lock_uv_open"), 16));
        updatingLockBtn_ = false;
    }
    if (changed && emitSignal) {
        emit uvLockToggled(locked);
    }
}

bool UVEditorPanel::loadBackgroundImageFromPath(const QString& path, QString* error)
{
    if (!viewport_) {
        if (error) {
            *error = QString::fromUtf8("UV 视口尚未就绪");
        }
        return false;
    }
    if (path.isEmpty() || !QFileInfo::exists(path)) {
        if (error) {
            *error = QString::fromUtf8("贴图文件不存在：%1").arg(path);
        }
        return false;
    }
    if (!viewport_->setBackgroundImage(path)) {
        if (error) {
            *error = QString::fromUtf8("背景贴图加载失败：%1").arg(path);
        }
        return false;
    }
    backgroundImagePath_ = path;
    backgroundMode_ = QStringLiteral("single");
    schedulePrefsSave();
    syncModelTextureUi();
    lastToolMessage_ = QString::fromUtf8("已加载背景贴图：%1").arg(QFileInfo(path).fileName());
    setNotice(lastToolMessage_);
    return true;
}

void UVEditorPanel::setModelTexturePaths(const QStringList& paths)
{
    modelTexturePaths_.clear();
    QSet<QString> seen;
    for (const QString& raw : paths) {
        const QString p = raw.trimmed();
        if (p.isEmpty()) {
            continue;
        }
        const QString key = p.toLower();
        if (seen.contains(key)) {
            continue;
        }
        seen.insert(key);
        modelTexturePaths_.push_back(p);
    }
    if (modelTexCombo_) {
        updatingModelTexCombo_ = true;
        modelTexCombo_->clear();
        modelTexCombo_->addItem(QString::fromUtf8("无贴图"), QString());
        QHash<QString, int> nameCounts;
        for (const QString& p : modelTexturePaths_) {
            const QString base = QFileInfo(p).fileName();
            const int cnt = ++nameCounts[base.toLower()];
            const QString label = cnt > 1 ? QStringLiteral("%1 (%2)").arg(base).arg(cnt) : base;
            const int idx = modelTexCombo_->count();
            modelTexCombo_->addItem(label, p);
            modelTexCombo_->setItemData(idx, p, Qt::ToolTipRole);
        }
        modelTexCombo_->setToolTip(modelTexturePaths_.isEmpty()
                                       ? QString::fromUtf8("当前模型材质未采集到贴图（点击左侧「拾取贴图」刷新）")
                                       : QString::fromUtf8("当前模型材质贴图（共 %1 张），选择即可立即预览")
                                             .arg(modelTexturePaths_.size()));
        updatingModelTexCombo_ = false;
    }
    if (!backgroundImagePath_.isEmpty() && !modelTexturePaths_.isEmpty()) {
        bool foundInModel = false;
        for (const QString& p : modelTexturePaths_) {
            if (p.compare(backgroundImagePath_, Qt::CaseInsensitive) == 0) {
                foundInModel = true;
                break;
            }
        }
        if (!foundInModel) {
            clearBackgroundImage();
        }
    }
    syncModelTextureUi();
}

void UVEditorPanel::pickModelTextureLeftClick()
{
    int curIdx = -1;
    if (!backgroundImagePath_.isEmpty()) {
        for (int i = 0; i < modelTexturePaths_.size(); ++i) {
            if (modelTexturePaths_[i].compare(backgroundImagePath_, Qt::CaseInsensitive) == 0) {
                curIdx = i;
                break;
            }
        }
    }
    if (curIdx >= 0 && modelTexturePaths_.size() > 1) {
        const int nextIdx = (curIdx + 1) % modelTexturePaths_.size();
        QString err;
        if (loadBackgroundImageFromPath(modelTexturePaths_[nextIdx], &err)) {
            lastToolMessage_ = QString::fromUtf8("已切换背景贴图 (%1/%2)：%3")
                                   .arg(nextIdx + 1)
                                   .arg(modelTexturePaths_.size())
                                   .arg(QFileInfo(modelTexturePaths_[nextIdx]).fileName());
            setNotice(lastToolMessage_);
        } else if (!err.isEmpty()) {
            lastToolMessage_ = err;
            setNotice(err);
        }
        return;
    }
    if (sceneCommandHandler_) {
        runSceneCommand(QStringLiteral("bg_image_pick_model"), 0, 0, QString::fromUtf8("已拾取模型贴图到背景"));
        syncModelTextureUi();
        return;
    }
    if (!modelTexturePaths_.isEmpty()) {
        QString err;
        if (!loadBackgroundImageFromPath(modelTexturePaths_.front(), &err) && !err.isEmpty()) {
            lastToolMessage_ = err;
            setNotice(err);
        }
    } else {
        lastToolMessage_ = QString::fromUtf8("当前模型没有可用的材质贴图");
        setNotice(lastToolMessage_);
    }
}

void UVEditorPanel::syncModelTextureUi()
{
    const bool hasBg = !backgroundImagePath_.isEmpty();
    if (pickTexBtn_) {
        pickTexBtn_->setChecked(hasBg);
    }
    if (modelTexCombo_) {
        updatingModelTexCombo_ = true;
        int matchIdx = 0;
        if (hasBg) {
            for (int i = 1; i < modelTexCombo_->count(); ++i) {
                if (modelTexCombo_->itemData(i).toString().compare(backgroundImagePath_, Qt::CaseInsensitive) == 0) {
                    matchIdx = i;
                    break;
                }
            }
        }
        modelTexCombo_->setCurrentIndex(matchIdx);
        updatingModelTexCombo_ = false;
    }
}

void UVEditorPanel::runSceneCommand(const QString& command, int arg0, int arg1, const QString& fallbackOk)
{
    QString msg;
    const bool ok = sceneCommandHandler_ && sceneCommandHandler_(command, arg0, arg1, &msg);
    const QString text = msg.isEmpty() ? (ok ? fallbackOk : QString::fromUtf8("操作失败")) : msg;
    lastToolMessage_ = text;
    setNotice(text);
}

void UVEditorPanel::showChannelNewDialog()
{
    const int cur = currentChannel_ > 0 ? currentChannel_ : 1;
    int defTarget = 2;
    while (defTarget < 99 && std::find(channels_.begin(), channels_.end(), defTarget) != channels_.end()) {
        ++defTarget;
    }

    QDialog dlg(this);
    dlg.setWindowTitle(QString::fromUtf8("新建 UV 通道"));
    dlg.setModal(true);
    auto* form = new QFormLayout(&dlg);
    if (mergedSelection_) {
        auto* hint = new QLabel(QString::fromUtf8("多物体合并模式：对全部选中对象生效，共用一条撤销记录"), &dlg);
        hint->setWordWrap(true);
        form->addRow(hint);
    }
    auto* targetSpin = new QSpinBox(&dlg);
    targetSpin->setRange(1, 99);
    targetSpin->setValue(defTarget);
    auto* sourceCombo = new QComboBox(&dlg);
    sourceCombo->addItem(QString::fromUtf8("复制当前通道 (Channel %1)").arg(cur), cur);
    sourceCombo->addItem(QString::fromUtf8("平面投影生成初始 UV"), 0);
    form->addRow(QString::fromUtf8("目标通道:"), targetSpin);
    form->addRow(QString::fromUtf8("初始内容:"), sourceCombo);
    auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    QObject::connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    form->addRow(box);
    if (dlg.exec() != QDialog::Accepted) {
        return;
    }
    runSceneCommand(QStringLiteral("channel_new"), targetSpin->value(), sourceCombo->currentData().toInt(),
                    QString::fromUtf8("新建 UV 通道完成"));
}

void UVEditorPanel::showChannelCopyDialog()
{
    const int cur = currentChannel_ > 0 ? currentChannel_ : 1;
    int defTarget = 2;
    while (defTarget < 99 && std::find(channels_.begin(), channels_.end(), defTarget) != channels_.end()) {
        ++defTarget;
    }

    QDialog dlg(this);
    dlg.setWindowTitle(QString::fromUtf8("复制 UV 通道"));
    dlg.setModal(true);
    auto* form = new QFormLayout(&dlg);
    if (mergedSelection_) {
        auto* hint = new QLabel(QString::fromUtf8("多物体合并模式：对全部选中对象生效，共用一条撤销记录"), &dlg);
        hint->setWordWrap(true);
        form->addRow(hint);
    }
    auto* sourceCombo = new QComboBox(&dlg);
    for (const int ch : channels_) {
        sourceCombo->addItem(QStringLiteral("Channel %1").arg(ch), ch);
        if (ch == cur) {
            sourceCombo->setCurrentIndex(sourceCombo->count() - 1);
        }
    }
    if (sourceCombo->count() == 0) {
        sourceCombo->addItem(QStringLiteral("Channel %1").arg(cur), cur);
    }
    auto* targetSpin = new QSpinBox(&dlg);
    targetSpin->setRange(1, 99);
    targetSpin->setValue(defTarget);
    form->addRow(QString::fromUtf8("源通道:"), sourceCombo);
    form->addRow(QString::fromUtf8("目标通道:"), targetSpin);
    auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    QObject::connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    form->addRow(box);
    if (dlg.exec() != QDialog::Accepted) {
        return;
    }
    runSceneCommand(QStringLiteral("channel_copy"), sourceCombo->currentData().toInt(), targetSpin->value(),
                    QString::fromUtf8("复制 UV 通道完成"));
}

void UVEditorPanel::showChannelClearDialog()
{
    const int cur = currentChannel_ > 0 ? currentChannel_ : 1;
    int defaultCh = cur;
    if (defaultCh < 2) {
        for (const int ch : channels_) {
            if (ch >= 2) {
                defaultCh = ch;
                break;
            }
        }
    }

    QDialog dlg(this);
    dlg.setWindowTitle(QString::fromUtf8("删除 / 清空 UV 通道"));
    dlg.setModal(true);
    auto* form = new QFormLayout(&dlg);
    if (mergedSelection_) {
        auto* hint = new QLabel(QString::fromUtf8("多物体合并模式：对全部选中对象生效，共用一条撤销记录"), &dlg);
        hint->setWordWrap(true);
        form->addRow(hint);
    }
    auto* targetCombo = new QComboBox(&dlg);
    int defaultIdx = 0;
    for (const int ch : channels_) {
        const QString label = (ch == 1)
            ? QString::fromUtf8("Channel 1（主通道：仅清零复位 UV，不移除通道）")
            : QStringLiteral("Channel %1").arg(ch);
        targetCombo->addItem(label, ch);
        if (ch == defaultCh) {
            defaultIdx = targetCombo->count() - 1;
        }
    }
    if (targetCombo->count() == 0) {
        targetCombo->addItem(QString::fromUtf8("Channel 1（主通道：仅清零复位 UV，不移除通道）"), 1);
    }
    targetCombo->setCurrentIndex(defaultIdx);
    auto* note = new QLabel(QString::fromUtf8("• Channel 2 及以上：直接移除该映射通道数据。\n"
                                              "• Channel 1：受保护主通道，二次确认后将 UV 清零复位为 (0,0)。"),
                            &dlg);
    note->setWordWrap(true);
    form->addRow(QString::fromUtf8("目标通道:"), targetCombo);
    form->addRow(note);
    auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    QObject::connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    form->addRow(box);
    if (dlg.exec() != QDialog::Accepted) {
        return;
    }

    const int targetCh = targetCombo->currentData().toInt();
    if (targetCh == 1) {
        const auto ans = QMessageBox::warning(
            this,
            QString::fromUtf8("二次确认：清空主 UV 通道 (Channel 1)"),
            QString::fromUtf8("Channel 1 是 3ds Max 默认主 UV 通道，无法直接删除通道本身。\n"
                              "确定要将 Channel 1 的所有 UV 坐标清零复位为 (0, 0) 吗？\n"
                              "（操作支持 Ctrl+Z 撤销）"),
            QMessageBox::Yes | QMessageBox::No,
            QMessageBox::No);
        if (ans != QMessageBox::Yes) {
            return;
        }
    } else {
        const auto ans = QMessageBox::question(
            this,
            QString::fromUtf8("确认删除 UV 通道"),
            QString::fromUtf8("确定要删除 Channel %1 的全部 UV 数据吗？\n（操作支持 Ctrl+Z 撤销）").arg(targetCh),
            QMessageBox::Yes | QMessageBox::No,
            QMessageBox::No);
        if (ans != QMessageBox::Yes) {
            return;
        }
    }

    runSceneCommand(QStringLiteral("channel_clear"), targetCh, 0, QString::fromUtf8("已删除 / 清空 UV 通道"));
}

void UVEditorPanel::showCheckerSettingsDialog()
{
    if (!viewport_) {
        return;
    }
    QDialog dlg(this);
    dlg.setWindowTitle(QString::fromUtf8("棋盘格样式与平铺设置"));
    dlg.setModal(true);
    auto* outer = new QVBoxLayout(&dlg);
    auto* form = new QFormLayout;
    form->setHorizontalSpacing(10);
    form->setVerticalSpacing(8);

    // 棋盘格测试图样式（参考 5 种）：数字彩格 / 经典黑白格 / 字母坐标格 / 十字准星彩格 / 黑白数字格
    auto* styleCombo = new QComboBox(&dlg);
    for (int i = 0; i < kCheckerStyleCount; ++i) {
        const CheckerStyle st = checkerStyleAt(i);
        styleCombo->addItem(checkerStyleName(st));
        styleCombo->setItemData(i, checkerStyleDescription(st), Qt::ToolTipRole);
    }
    styleCombo->setCurrentIndex(checkerStyleIndex(viewport_->checkerStyle()));
    styleCombo->setToolTip(checkerStyleDescription(checkerStyleAt(styleCombo->currentIndex())));
    QObject::connect(styleCombo, QOverload<int>::of(&QComboBox::currentIndexChanged), &dlg,
                     [&](int idx) { styleCombo->setToolTip(checkerStyleDescription(checkerStyleAt(idx))); });
    form->addRow(QString::fromUtf8("样式:"), styleCombo);

    // 平铺倍率 Tiling U/V + U/V 等比锁定
    auto* tilingRow = new QHBoxLayout;
    tilingRow->setSpacing(6);
    auto* uSpin = new QDoubleSpinBox(&dlg);
    uSpin->setRange(0.1, 64.0);
    uSpin->setSingleStep(0.5);
    uSpin->setDecimals(2);
    uSpin->setValue(viewport_->checkerTilingU());
    uSpin->setFixedWidth(84);
    auto* vSpin = new QDoubleSpinBox(&dlg);
    vSpin->setRange(0.1, 64.0);
    vSpin->setSingleStep(0.5);
    vSpin->setDecimals(2);
    vSpin->setValue(viewport_->checkerTilingV());
    vSpin->setFixedWidth(84);
    auto* lockChk = new QCheckBox(QString::fromUtf8("U/V 等比"), &dlg);
    lockChk->setChecked(true);
    tilingRow->addWidget(new QLabel(QStringLiteral("U:"), &dlg));
    tilingRow->addWidget(uSpin);
    tilingRow->addSpacing(4);
    tilingRow->addWidget(new QLabel(QStringLiteral("V:"), &dlg));
    tilingRow->addWidget(vSpin);
    tilingRow->addSpacing(4);
    tilingRow->addWidget(lockChk);
    tilingRow->addStretch(1);
    form->addRow(QString::fromUtf8("平铺倍率 (Tiling):"), tilingRow);

    // 快捷倍率按钮：÷2 / 1× / 2× / 4× / 8× / ×2
    auto* presetRow = new QHBoxLayout;
    presetRow->setSpacing(5);
    auto scaleBoth = [&](double factor) {
        uSpin->setValue(std::clamp(uSpin->value() * factor, 0.1, 64.0));
        vSpin->setValue(std::clamp(vSpin->value() * factor, 0.1, 64.0));
    };
    auto setBoth = [&](double val) { uSpin->setValue(val); vSpin->setValue(val); };
    auto* halfBtn = new QPushButton(QString::fromUtf8("÷2"), &dlg);
    halfBtn->setFixedWidth(42);
    halfBtn->setToolTip(QString::fromUtf8("当前 Tiling 减半"));
    QObject::connect(halfBtn, &QPushButton::clicked, &dlg, [&]() { scaleBoth(0.5); });
    presetRow->addWidget(halfBtn);
    for (const double val : {1.0, 2.0, 4.0, 8.0}) {
        auto* b = new QPushButton(QStringLiteral("%1x").arg(static_cast<int>(val)), &dlg);
        b->setFixedWidth(42);
        b->setToolTip(QString::fromUtf8("设置 Tiling U/V = %1").arg(static_cast<int>(val)));
        QObject::connect(b, &QPushButton::clicked, &dlg, [&, val]() { setBoth(val); });
        presetRow->addWidget(b);
    }
    auto* doubleBtn = new QPushButton(QString::fromUtf8("×2"), &dlg);
    doubleBtn->setFixedWidth(42);
    doubleBtn->setToolTip(QString::fromUtf8("当前 Tiling 加倍"));
    QObject::connect(doubleBtn, &QPushButton::clicked, &dlg, [&]() { scaleBoth(2.0); });
    presetRow->addWidget(doubleBtn);
    presetRow->addStretch(1);
    form->addRow(QString::fromUtf8("快捷倍率:"), presetRow);

    auto* cellsSpin = new QSpinBox(&dlg);
    cellsSpin->setRange(1, 128);
    cellsSpin->setValue(viewport_->checkerCells());
    cellsSpin->setSuffix(QString::fromUtf8(" 格 / 象限"));
    form->addRow(QString::fromUtf8("基础密度:"), cellsSpin);
    auto* strengthSpin = new QDoubleSpinBox(&dlg);
    strengthSpin->setRange(0.0, 100.0);
    strengthSpin->setDecimals(0);
    strengthSpin->setSingleStep(10.0);
    strengthSpin->setValue(static_cast<double>(viewport_->checkerStrength()) * 100.0);
    strengthSpin->setSuffix(QStringLiteral(" %"));
    form->addRow(QString::fromUtf8("对比强度:"), strengthSpin);
    auto* dimChk = new QCheckBox(QString::fromUtf8("暗化背景贴图 / 棋盘格"), &dlg);
    dimChk->setChecked(viewport_->checkerDim());
    form->addRow(QString::fromUtf8("背景显示:"), dimChk);

    // 3D 模型表面映射（仅 3ds Max 插件内生效）+ 无损还原
    auto* meshRow = new QHBoxLayout;
    meshRow->setSpacing(6);
    auto* onMeshChk = new QCheckBox(QString::fromUtf8("同步映射到 3D 模型表面 (无损还原)"), &dlg);
    onMeshChk->setChecked(checkerOnMesh_);
    onMeshChk->setToolTip(QString::fromUtf8("把当前样式 / Tiling / UV 通道的棋盘格贴到 3ds Max 模型表面，\n"
                                           "关闭或还原时恢复节点原始材质（不污染撤销栈）"));
    auto* restoreBtn = new QPushButton(QString::fromUtf8("还原原始材质"), &dlg);
    restoreBtn->setToolTip(QString::fromUtf8("立即把所有被映射棋盘格的 3D 模型恢复为原始材质"));
    QObject::connect(restoreBtn, &QPushButton::clicked, &dlg, [this]() {
        if (sceneCommandHandler_) {
            sceneCommandHandler_(QStringLiteral("checker_restore"), 0, 0, nullptr);
        }
    });
    meshRow->addWidget(onMeshChk);
    meshRow->addStretch(1);
    meshRow->addWidget(restoreBtn);
    form->addRow(QString::fromUtf8("3D 模型:"), meshRow);

    QObject::connect(lockChk, &QCheckBox::toggled, &dlg, [&](bool on) {
        if (on) {
            QSignalBlocker bv(vSpin);
            vSpin->setValue(uSpin->value());
        }
    });
    QObject::connect(uSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), &dlg, [&](double val) {
        if (lockChk->isChecked()) {
            QSignalBlocker bv(vSpin);
            vSpin->setValue(val);
        }
    });
    QObject::connect(vSpin, QOverload<double>::of(&QDoubleSpinBox::valueChanged), &dlg, [&](double val) {
        if (lockChk->isChecked()) {
            QSignalBlocker bu(uSpin);
            uSpin->setValue(val);
        }
    });

    outer->addLayout(form);
    auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    QObject::connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    outer->addWidget(box);
    dlg.setMinimumWidth(400);
    if (dlg.exec() != QDialog::Accepted) {
        return;
    }
    viewport_->setCheckerStyle(checkerStyleAt(styleCombo->currentIndex()));
    viewport_->setCheckerCells(cellsSpin->value());
    viewport_->setCheckerStrength(static_cast<float>(strengthSpin->value() / 100.0));
    viewport_->setCheckerTiling(static_cast<float>(uSpin->value()), static_cast<float>(vSpin->value()));
    viewport_->setCheckerDim(dimChk->isChecked());
    if (!viewport_->showChecker()) {
        viewport_->setShowChecker(true);
    }
    checkerMeshArmed_ = true; // 确认设置即视为用户授权 3D 映射
    if (checkerOnMesh_ != onMeshChk->isChecked()) {
        setCheckerOnMesh(onMeshChk->isChecked());
    } else {
        pushCheckerMeshState();
    }
    updateCheckerButton();
    updateTilingBadge();
    schedulePrefsSave();
    const float u = viewport_->checkerTilingU();
    const float v = viewport_->checkerTilingV();
    const QString tilingText = std::fabs(u - v) < 1e-4f
                                   ? QStringLiteral("%1x").arg(formatTilingNumber(u))
                                   : QString::fromUtf8("%1x%2").arg(formatTilingNumber(u), formatTilingNumber(v));
    lastToolMessage_ = QString::fromUtf8("棋盘格：%1 · %2 格/象限 · Tiling %3 · 强度 %4%%5%6")
                           .arg(checkerStyleName(viewport_->checkerStyle()))
                           .arg(viewport_->checkerCells())
                           .arg(tilingText)
                           .arg(static_cast<int>(std::lround(viewport_->checkerStrength() * 100.0f)))
                           .arg(viewport_->checkerDim() ? QString::fromUtf8(" · 已暗化背景") : QString())
                           .arg(checkerOnMesh_ ? QString::fromUtf8(" · 已映射 3D 模型表面") : QString());
    setNotice(lastToolMessage_);
}

void UVEditorPanel::showOverlay3dSettingsDialog()
{
    QDialog dlg(this);
    dlg.setWindowTitle(QString::fromUtf8("3D 视口显示设置"));
    dlg.setModal(true);
    auto* outer = new QVBoxLayout(&dlg);
    auto* form = new QFormLayout;
    form->setHorizontalSpacing(10);
    form->setVerticalSpacing(8);

    QString chosenColor = seamColor_;
    auto* colorBtn = new QPushButton(&dlg);
    colorBtn->setMinimumWidth(110);
    auto refreshColorBtn = [&]() {
        colorBtn->setText(chosenColor);
        const QColor c(chosenColor);
        colorBtn->setStyleSheet(QStringLiteral("background-color:%1; color:%2;")
                                    .arg(chosenColor, c.lightness() > 140 ? QStringLiteral("#202020")
                                                                          : QStringLiteral("#FFFFFF")));
    };
    refreshColorBtn();
    QObject::connect(colorBtn, &QPushButton::clicked, &dlg, [&]() {
        const QColor picked = QColorDialog::getColor(QColor(chosenColor), &dlg,
                                                     QString::fromUtf8("选择 3D 切线颜色"));
        if (picked.isValid()) {
            chosenColor = picked.name().toUpper();
            refreshColorBtn();
        }
    });
    form->addRow(QString::fromUtf8("3D 切线颜色:"), colorBtn);

    auto* strengthSpin = new QDoubleSpinBox(&dlg);
    strengthSpin->setRange(0.0, 100.0);
    strengthSpin->setDecimals(0);
    strengthSpin->setSingleStep(10.0);
    strengthSpin->setSuffix(QStringLiteral(" %"));
    strengthSpin->setValue(static_cast<double>(faceFillStrength_) * 100.0);
    strengthSpin->setToolTip(QString::fromUtf8("0 关闭填充；数值越低剖面线越稀疏（视觉更淡）"));
    form->addRow(QString::fromUtf8("3D 面亮强度:"), strengthSpin);

    outer->addLayout(form);
    auto* box = new QDialogButtonBox(QDialogButtonBox::Ok | QDialogButtonBox::Cancel, &dlg);
    QObject::connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    outer->addWidget(box);
    dlg.setMinimumWidth(320);
    if (dlg.exec() != QDialog::Accepted) {
        return;
    }
    setSeamColor(chosenColor);
    setFaceFillStrength(static_cast<float>(strengthSpin->value() / 100.0));
}

void UVEditorPanel::showHotkeysDialog()
{
    QDialog dlg(this);
    dlg.setWindowTitle(QString::fromUtf8("热键速查"));
    dlg.setModal(true);
    auto* lay = new QVBoxLayout(&dlg);
    auto* title = new QLabel(QString::fromUtf8("UV 编辑器快捷键与鼠标操作"), &dlg);
    QFont tf = title->font();
    tf.setBold(true);
    title->setFont(tf);
    lay->addWidget(title);
    auto* form = new QFormLayout;
    form->setHorizontalSpacing(16);
    form->setVerticalSpacing(6);
    struct Row {
        const char* key;
        const char* desc;
    };
    static const Row rows[] = {
        {"1 / 2 / 3 / 4", "切换选择层级：点 / 边 / 面 / UV 壳（孤岛）"},
        {"Q / W / E / R", "切换工具：选择 / 移动 / 旋转 / 缩放"},
        {"F / Z", "适配显示全部 UV"},
        {"Ctrl + Z / Ctrl + Y / Ctrl + Shift + Z", "撤回 / 前进上一步 UV 编辑（3ds Max 内走原生撤销 / 重做）"},
        {"C", "切开（沿选中边 / 接缝切开 UV）"},
        {"S / Shift + C", "移动并缝合（Move & Sew：将对侧 UV 壳刚体对齐并缝合到选中边）"},
        {"U", "自动展开（Unfold）"},
        {"O", "优化松弛（Optimize / Relax）"},
        {"P", "自动打包（Pack）"},
        {"Shift + P / Alt + P", "钉住选中 UV / 取消钉住选中 UV"},
        {"Shift + A", "平面投影（按最佳轴向自动平面投影）"},
        {"Ctrl + A", "全选当前层级"},
        {"Ctrl + I", "反选当前层级"},
        {"Esc", "清除选择"},
        {"双击", "选择命中分量所在的整座 UV 孤岛"},
        {"Alt + 点击（边）", "选择循环边（Loop）"},
        {"Ctrl + Alt + 点击（边）", "选择环形边（Ring）"},
        {"Ctrl / Shift + 点击", "切换 / 累加选择；拖拽时按住 Ctrl 临时反转吸附"},
        {"拖拽吸附", "默认关闭；用顶部“吸附”按钮或工具箱“拖拽吸附”复选框开启，按住 Ctrl 临时反转"},
        {"空白处拖拽", "框选（与选框部分相交即选中）"},
        {"拖拽操纵器", "移动 / 缩放 / 旋转（工具条切换变换模式）"},
        {"右键 / Shift + 右键", "打开热盒：层级与视图 / UV 编辑（按住右键滑向方向，松手触发；回圆心或按 Esc 取消）"},
        {"Ctrl + 右键 / Alt + 右键", "打开热盒：选择转换 / 摆正与朝向"},
        {"热盒开关", "顶部「热盒」按钮或 帮助 > 启用鼠标右键标记菜单（热盒）"},
        {"中键拖拽 / 滚轮", "平移视图 / 以光标为中心缩放"},
        {"钉住 / 软选择", "钉住点不参与变换；软选择半径内邻近点按权重衰减跟随"},
    };
    for (const Row& row : rows) {
        auto* keyLabel = new QLabel(QString::fromUtf8(row.key), &dlg);
        keyLabel->setStyleSheet(QStringLiteral(
            "QLabel { background:#2A2A2A; border:1px solid #4A4A4A; border-radius:2px; padding:1px 6px; "
            "color:#F0C36A; font-weight:bold; }"));
        keyLabel->setAlignment(Qt::AlignCenter);
        auto* descLabel = new QLabel(QString::fromUtf8(row.desc), &dlg);
        descLabel->setWordWrap(true);
        form->addRow(keyLabel, descLabel);
    }
    lay->addLayout(form);
    auto* box = new QDialogButtonBox(QDialogButtonBox::Ok, &dlg);
    QObject::connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    lay->addWidget(box);
    dlg.setMinimumWidth(520);
    dlg.exec();
}

void UVEditorPanel::showAboutDialog()
{
    QMessageBox::about(
        this, QString::fromUtf8("关于 MaxUVEditor"),
        QString::fromUtf8(
            "<b>MaxUVEditor — UV 编辑器 (3ds Max 专版) " MUV_APP_VERSION " 中文版</b><br><br>"
            "独立浮空的 3ds Max UV 编辑工具：OpenGL 3.3 视口、点 / 边 / 面 / 孤岛编辑、"
            "接缝与展平、打包与纹素密度、UV 通道同步与撤销写回。<br><br>"
            "快捷键与鼠标操作见“帮助 → 热键速查”。"));
}

void UVEditorPanel::chooseBackgroundImage()
{
    if (!viewport_) {
        return;
    }
    const QString path = QFileDialog::getOpenFileName(
        this, QString::fromUtf8("选择背景贴图"), QString(),
        QString::fromUtf8("图片 (*.png *.jpg *.jpeg *.bmp *.tga *.tif *.tiff *.webp);;所有文件 (*)"),
        nullptr, QFileDialog::DontUseNativeDialog);
    if (path.isEmpty()) {
        return;
    }
    if (!viewport_->setBackgroundImage(path)) {
        lastToolMessage_ = QString::fromUtf8("背景贴图加载失败：%1").arg(path);
        setNotice(lastToolMessage_);
        return;
    }
    backgroundImagePath_ = path;
    backgroundMode_ = QStringLiteral("single");
    schedulePrefsSave();
    lastToolMessage_ = QString::fromUtf8("已加载背景贴图：%1（仅 0-1 象限内显示）").arg(QFileInfo(path).fileName());
    setNotice(lastToolMessage_);
}

void UVEditorPanel::chooseBackgroundRepeat()
{
    if (!viewport_) {
        return;
    }
    const QString path = QFileDialog::getOpenFileName(
        this, QString::fromUtf8("选择背景贴图（所有 UDIM 象限重复）"), QString(),
        QString::fromUtf8("图片 (*.png *.jpg *.jpeg *.bmp *.tga *.tif *.tiff *.webp);;所有文件 (*)"),
        nullptr, QFileDialog::DontUseNativeDialog);
    if (path.isEmpty()) {
        return;
    }
    if (!viewport_->setBackgroundRepeat(path)) {
        lastToolMessage_ = QString::fromUtf8("背景贴图加载失败：%1").arg(path);
        setNotice(lastToolMessage_);
        return;
    }
    backgroundImagePath_ = path;
    backgroundMode_ = QStringLiteral("repeat");
    schedulePrefsSave();
    lastToolMessage_ = QString::fromUtf8("已加载背景贴图：%1（所有 UDIM 象限重复显示）").arg(QFileInfo(path).fileName());
    setNotice(lastToolMessage_);
}

void UVEditorPanel::chooseBackgroundUdimFiles()
{
    if (!viewport_) {
        return;
    }
    const QString path = QFileDialog::getOpenFileName(
        this, QString::fromUtf8("选择任意一张 UDIM 贴图（如 tex.1001.png）"), QString(),
        QString::fromUtf8("图片 (*.png *.jpg *.jpeg *.bmp *.tga *.tif *.tiff *.webp);;所有文件 (*)"),
        nullptr, QFileDialog::DontUseNativeDialog);
    if (path.isEmpty()) {
        return;
    }
    int loaded = 0;
    if (!viewport_->setBackgroundUdimFiles(path, &loaded)) {
        lastToolMessage_ = QString::fromUtf8("未找到 <名称>.<1001..>.<扩展名> 形式的 UDIM 贴图：%1")
                               .arg(QFileInfo(path).fileName());
        setNotice(lastToolMessage_);
        return;
    }
    backgroundImagePath_ = path;
    backgroundMode_ = QStringLiteral("udim");
    schedulePrefsSave();
    lastToolMessage_ = QString::fromUtf8("已加载 %1 张 UDIM 象限贴图（覆盖 %2 × %3 象限）")
                           .arg(loaded)
                           .arg(viewport_->backgroundTilesU())
                           .arg(viewport_->backgroundTilesV());
    setNotice(lastToolMessage_);
}

void UVEditorPanel::clearBackgroundImage()
{
    if (!viewport_) {
        return;
    }
    viewport_->clearBackgroundImage();
    backgroundImagePath_.clear();
    backgroundMode_ = QStringLiteral("single");
    schedulePrefsSave();
    syncModelTextureUi();
    lastToolMessage_ = QString::fromUtf8("已清除背景贴图");
    setNotice(lastToolMessage_);
}

bool UVEditorPanel::exportSnapshot(const QString& path)
{
    if (!viewport_) {
        return false;
    }
    const bool ok = viewport_->saveSnapshot(path);
    lastToolMessage_ = ok ? QString::fromUtf8("快照已导出：%1").arg(path)
                          : QString::fromUtf8("快照导出失败：%1").arg(path);
    setNotice(lastToolMessage_);
    return ok;
}

void UVEditorPanel::chooseSnapshotPath()
{
    if (!viewport_) {
        return;
    }
    QString path = QFileDialog::getSaveFileName(
        this, QString::fromUtf8("导出快照"), QStringLiteral("uv_snapshot.png"),
        QString::fromUtf8("PNG 图片 (*.png)"), nullptr, QFileDialog::DontUseNativeDialog);
    if (path.isEmpty()) {
        return;
    }
    if (!path.endsWith(QStringLiteral(".png"), Qt::CaseInsensitive)) {
        path += QStringLiteral(".png");
    }
    exportSnapshot(path);
}

bool UVEditorPanel::exportWireSnapshot(const QString& path, int size, int tileU, int tileV, double lineWidth)
{
    if (!viewport_ || !current_ || current_->faces.empty()) {
        lastToolMessage_ = QString::fromUtf8("没有可导出的 UV 网格");
        setNotice(lastToolMessage_);
        return false;
    }
    muv::UvTopology topo;
    topo.build(*current_);
    if (topo.edgeCount() == 0) {
        lastToolMessage_ = QString::fromUtf8("没有可导出的 UV 边");
        setNotice(lastToolMessage_);
        return false;
    }
    uvui::UvWireSnapshotOptions opt;
    opt.size = size;
    opt.tileU = tileU;
    opt.tileV = tileV;
    opt.lineWidth = lineWidth;
    const bool ok = uvui::saveUvWireSnapshot(path, *current_, topo, opt);
    lastToolMessage_ = ok ? QString::fromUtf8("UV 线框快照已导出：%1（%2 x %2 · UDIM %3）")
                                .arg(path)
                                .arg(opt.size)
                                .arg(1001 + tileU + 10 * tileV)
                          : QString::fromUtf8("UV 线框快照导出失败：%1").arg(path);
    setNotice(lastToolMessage_);
    return ok;
}

void UVEditorPanel::showWireSnapshotDialog()
{
    if (!current_ || current_->faces.empty()) {
        lastToolMessage_ = QString::fromUtf8("没有可导出的 UV 网格");
        setNotice(lastToolMessage_);
        return;
    }
    QDialog dlg(this);
    dlg.setWindowTitle(QString::fromUtf8("导出 UV 线框快照 (PNG)"));
    dlg.setModal(true);
    auto* outer = new QVBoxLayout(&dlg);
    auto* form = new QFormLayout;
    form->setHorizontalSpacing(10);
    form->setVerticalSpacing(8);

    auto* pathRow = new QHBoxLayout;
    pathRow->setSpacing(6);
    auto* pathEdit = new QLineEdit(QDir::home().filePath(QStringLiteral("uv_snapshot.png")), &dlg);
    auto* browseBtn = new QPushButton(QString::fromUtf8("浏览..."), &dlg);
    QObject::connect(browseBtn, &QPushButton::clicked, &dlg, [&]() {
        const QString p = QFileDialog::getSaveFileName(
            &dlg, QString::fromUtf8("保存 UV 线框快照"), pathEdit->text(),
            QString::fromUtf8("PNG 图片 (*.png)"), nullptr, QFileDialog::DontUseNativeDialog);
        if (!p.isEmpty()) {
            pathEdit->setText(p);
        }
    });
    pathRow->addWidget(pathEdit, 1);
    pathRow->addWidget(browseBtn);
    form->addRow(QString::fromUtf8("输出路径:"), pathRow);

    auto* sizeCombo = new QComboBox(&dlg);
    for (const int sz : {128, 256, 512, 1024, 2048, 4096}) {
        sizeCombo->addItem(QStringLiteral("%1 x %1").arg(sz), sz);
    }
    sizeCombo->setCurrentIndex(4); // 默认 2048
    form->addRow(QString::fromUtf8("分辨率:"), sizeCombo);

    auto* tileRow = new QHBoxLayout;
    tileRow->setSpacing(6);
    auto* uSpin = new QSpinBox(&dlg);
    uSpin->setRange(0, 9);
    auto* vSpin = new QSpinBox(&dlg);
    vSpin->setRange(0, 9);
    tileRow->addWidget(new QLabel(QStringLiteral("U:"), &dlg));
    tileRow->addWidget(uSpin);
    tileRow->addSpacing(4);
    tileRow->addWidget(new QLabel(QStringLiteral("V:"), &dlg));
    tileRow->addWidget(vSpin);
    tileRow->addStretch(1);
    form->addRow(QString::fromUtf8("UDIM 象限:"), tileRow);

    auto* lwSpin = new QDoubleSpinBox(&dlg);
    lwSpin->setRange(0.5, 5.0);
    lwSpin->setDecimals(2);
    lwSpin->setSingleStep(0.1);
    lwSpin->setValue(1.2);
    form->addRow(QString::fromUtf8("线框宽度:"), lwSpin);
    outer->addLayout(form);

    auto* box = new QDialogButtonBox(&dlg);
    box->addButton(QString::fromUtf8("导出 PNG"), QDialogButtonBox::AcceptRole);
    box->addButton(QDialogButtonBox::Cancel);
    QObject::connect(box, &QDialogButtonBox::accepted, &dlg, &QDialog::accept);
    QObject::connect(box, &QDialogButtonBox::rejected, &dlg, &QDialog::reject);
    outer->addWidget(box);
    dlg.setMinimumWidth(480);
    if (dlg.exec() != QDialog::Accepted) {
        return;
    }
    QString path = pathEdit->text().trimmed();
    if (path.isEmpty()) {
        setNotice(QString::fromUtf8("导出取消：输出路径为空"));
        return;
    }
    if (!path.endsWith(QStringLiteral(".png"), Qt::CaseInsensitive)) {
        path += QStringLiteral(".png");
    }
    const int size = sizeCombo->currentData().toInt();
    if (exportWireSnapshot(path, size, uSpin->value(), vSpin->value(), lwSpin->value())) {
        QMessageBox::information(this, QString::fromUtf8("导出成功"),
                                 QString::fromUtf8("UV 线框快照已保存至：\n%1").arg(path));
    } else {
        QMessageBox::warning(this, QString::fromUtf8("导出失败"),
                             QString::fromUtf8("无法保存图片，请检查输出路径权限。"));
    }
}

void UVEditorPanel::setSelModeIndex(int index)
{
    if (!selModeCombo_) {
        return;
    }
    index = qBound(0, index, selModeCombo_->count() - 1);
    if (selModeCombo_->currentIndex() == index) {
        viewport_->setSelModeIndex(index);
        return;
    }
    selModeCombo_->setCurrentIndex(index);
}

int UVEditorPanel::selModeIndex() const
{
    return selModeCombo_ ? selModeCombo_->currentIndex() : 0;
}

void UVEditorPanel::setToolMode(int tool)
{
    if (!viewport_) {
        return;
    }
    tool = qBound(0, tool, 4);
    QAction* const acts[5] = {toolSelectAction_, toolMoveAction_, toolRotateAction_, toolScaleAction_, toolUnifiedAction_};
    for (int i = 0; i < 5; ++i) {
        if (acts[i] && acts[i]->isChecked() != (i == tool)) {
            acts[i]->setChecked(i == tool);
        }
    }
    // 同步隐藏的下拉框（Move/Scale/Rotate 索引），避免其信号再次写入视口。
    if (transformCombo_) {
        const int comboIndex = tool == 3 ? 1 : (tool == 2 ? 2 : 0);
        if (transformCombo_->currentIndex() != comboIndex) {
            const QSignalBlocker blocker(transformCombo_);
            transformCombo_->setCurrentIndex(comboIndex);
        }
    }
    switch (tool) {
    case 0: viewport_->setTransformMode(UVViewport::TransformMode::Select); break;
    case 1: viewport_->setTransformMode(UVViewport::TransformMode::Move); break;
    case 2: viewport_->setTransformMode(UVViewport::TransformMode::Rotate); break;
    case 3: viewport_->setTransformMode(UVViewport::TransformMode::Scale); break;
    default: viewport_->setTransformMode(UVViewport::TransformMode::Unified); break;
    }
    updateOverlayBadge();
    static const char* const kToolNames[] = {"选择 [Q]", "移动 [W]", "旋转 [E]", "缩放 [R]", "多功能变换框 [T]"};
    lastToolMessage_ = QString::fromUtf8("当前工具：%1").arg(QString::fromUtf8(kToolNames[tool]));
    setNotice(lastToolMessage_);
}

int UVEditorPanel::toolMode() const
{
    if (!viewport_) {
        return 4;
    }
    switch (viewport_->transformMode()) {
    case UVViewport::TransformMode::Select: return 0;
    case UVViewport::TransformMode::Move: return 1;
    case UVViewport::TransformMode::Rotate: return 2;
    case UVViewport::TransformMode::Scale: return 3;
    case UVViewport::TransformMode::Unified: return 4;
    }
    return 4;
}

void UVEditorPanel::setSnapEnabled(bool enabled)
{
    if (snapBtn_ && snapBtn_->isChecked() != enabled) {
        const QSignalBlocker blocker(snapBtn_);
        snapBtn_->setChecked(enabled);
    }
    if (toolkit_) {
        toolkit_->setSnapEnabled(enabled);
    }
    if (viewport_) {
        viewport_->setSnapEnabled(enabled);
    }
}

bool UVEditorPanel::snapEnabled() const
{
    return viewport_ && viewport_->snapEnabled();
}

void UVEditorPanel::setSnapTargets(std::uint32_t mask)
{
    const std::uint32_t normalized = (mask & 0x1Fu);
    if (viewport_) {
        viewport_->setSnapTargets(normalized);
    }
    if (toolkit_) {
        toolkit_->setSnapTargets(normalized);
    }
    for (int i = 0; i < 5; ++i) {
        if (snapTargetActions_[i]) {
            const QSignalBlocker blocker(snapTargetActions_[i]);
            snapTargetActions_[i]->setChecked((normalized & (1u << i)) != 0);
        }
    }
    schedulePrefsSave();
}

std::uint32_t UVEditorPanel::snapTargets() const
{
    return viewport_ ? viewport_->snapTargets() : muv::SnapGrid;
}

void UVEditorPanel::undo()
{
    if (!viewport_) {
        return;
    }
    if (viewport_->busyComputing()) {
        lastToolMessage_ = QString::fromUtf8("后台计算进行中，暂不能撤回，请稍候…");
        setNotice(lastToolMessage_);
        return;
    }
    if (sceneMode_) {
        if (!sceneCommandHandler_) {
            setNotice(QString::fromUtf8("当前环境不支持撤回"));
            return;
        }
        runSceneCommand(QStringLiteral("undo"), 0, 0, QString::fromUtf8("已撤回（3ds Max 原生撤销）"));
        updateUndoRedoState();
        updateMeshInfo();
        updateSelInfo();
        updatePhase5Info();
        return;
    }
    if (viewport_->undo()) {
        lastToolMessage_ = QString::fromUtf8("已撤回（剩余可撤回 %1 步）").arg(viewport_->historyPosition());
    } else {
        lastToolMessage_ = QString::fromUtf8("没有可撤回的操作");
    }
    setNotice(lastToolMessage_);
    updateUndoRedoState();
    updateMeshInfo();
    updateSelInfo();
    updatePhase5Info();
}

void UVEditorPanel::redo()
{
    if (!viewport_) {
        return;
    }
    if (viewport_->busyComputing()) {
        lastToolMessage_ = QString::fromUtf8("后台计算进行中，暂不能前进，请稍候…");
        setNotice(lastToolMessage_);
        return;
    }
    if (sceneMode_) {
        if (!sceneCommandHandler_) {
            setNotice(QString::fromUtf8("当前环境不支持前进"));
            return;
        }
        runSceneCommand(QStringLiteral("redo"), 0, 0, QString::fromUtf8("已前进（3ds Max 原生重做）"));
        updateUndoRedoState();
        updateMeshInfo();
        updateSelInfo();
        updatePhase5Info();
        return;
    }
    if (viewport_->redo()) {
        lastToolMessage_ = QString::fromUtf8("已前进（剩余可前进 %1 步）")
                               .arg(viewport_->historySize() - 1 - viewport_->historyPosition());
    } else {
        lastToolMessage_ = QString::fromUtf8("没有可前进的操作");
    }
    setNotice(lastToolMessage_);
    updateUndoRedoState();
    updateMeshInfo();
    updateSelInfo();
    updatePhase5Info();
}

bool UVEditorPanel::canUndo() const
{
    if (sceneMode_) {
        return current_ != nullptr && sceneCommandHandler_ != nullptr;
    }
    return viewport_ && viewport_->canUndo();
}

bool UVEditorPanel::canRedo() const
{
    if (sceneMode_) {
        return current_ != nullptr && sceneCommandHandler_ != nullptr;
    }
    return viewport_ && viewport_->canRedo();
}

void UVEditorPanel::updateUndoRedoState()
{
    if (undoAction_) {
        undoAction_->setEnabled(canUndo());
    }
    if (redoAction_) {
        redoAction_->setEnabled(canRedo());
    }
}

void UVEditorPanel::requestChannel(int channel)
{
    if (channel == currentChannel_) {
        return;
    }
    QString msg;
    if (!sceneCommandHandler_ || !sceneCommandHandler_(QStringLiteral("set_channel"), channel, 0, &msg)) {
        const QString text = msg.isEmpty() ? QString::fromUtf8("仅 3ds Max 内可切换 UV 通道") : msg;
        lastToolMessage_ = text;
        setNotice(text);
        if (toolkit_) {
            toolkit_->setChannels(channels_, currentChannel_);
        }
        rebuildChannelMenu();
        return;
    }
    lastToolMessage_ = msg;
    setNotice(msg);
}

void UVEditorPanel::rebuildChannelMenu()
{
    if (!channelMenu_) {
        return;
    }
    channelMenu_->clear();
    for (const int ch : channels_) {
        QAction* a = channelMenu_->addAction(QStringLiteral("Channel %1").arg(ch));
        a->setCheckable(true);
        a->setChecked(ch == currentChannel_);
        QObject::connect(a, &QAction::triggered, this, [this, ch]() { requestChannel(ch); });
    }
    channelMenu_->addSeparator();
    QAction* newAct = channelMenu_->addAction(uvIcon(QStringLiteral("channel_new"), 16), QString::fromUtf8("新建 UV..."));
    QObject::connect(newAct, &QAction::triggered, this, [this]() {
        triggerToolkitAction(QStringLiteral("channel_new"));
    });
    QAction* clearAct = channelMenu_->addAction(uvIcon(QStringLiteral("channel_clear"), 16), QString::fromUtf8("删除 / 清空通道..."));
    QObject::connect(clearAct, &QAction::triggered, this, [this]() {
        triggerToolkitAction(QStringLiteral("channel_clear"));
    });
}

void UVEditorPanel::stepChannel(int delta)
{
    if (channels_.empty()) {
        return;
    }
    const auto it = std::find(channels_.begin(), channels_.end(), currentChannel_);
    const int idx = (it == channels_.end()) ? 0 : static_cast<int>(it - channels_.begin());
    const int target = idx + delta;
    if (target < 0 || target >= static_cast<int>(channels_.size())) {
        lastToolMessage_ = QString::fromUtf8("已到 UV 通道列表边界");
        setNotice(lastToolMessage_);
        return;
    }
    requestChannel(channels_[static_cast<std::size_t>(target)]);
}

void UVEditorPanel::setSnapStep(float step)
{
    if (!snapCombo_ || !(step > 0.0f)) {
        return;
    }
    for (int i = 0; i < snapCombo_->count(); ++i) {
        bool ok = false;
        const float v = snapCombo_->itemText(i).toFloat(&ok);
        if (ok && std::fabs(v - step) < 1e-6f) {
            snapCombo_->setCurrentIndex(i);
            return;
        }
    }
    snapCombo_->addItem(QString::number(static_cast<double>(step)), static_cast<double>(step));
    snapCombo_->setCurrentIndex(snapCombo_->count() - 1);
}

void UVEditorPanel::applySceneSelection(muv::SelMode mode, const muv::Selection& selection)
{
    viewport_->applySceneSelection(mode, selection);
    updateSelInfo();
    updateOverlayBadge();
    if (toolkit_) {
        toolkit_->setActiveSelMode(qBound(0, static_cast<int>(viewport_->selMode()), 3));
    }
}

void UVEditorPanel::setEditHandler(EditHandler handler)
{
    editHandler_ = std::move(handler);
    viewport_->setEditHandler([this](const std::vector<muv::Vec2>& before, const std::vector<muv::Vec2>& after) {
        if (editHandler_) {
            editHandler_(before, after);
        }
    });
}

void UVEditorPanel::setLivePreviewHandler(LivePreviewHandler handler)
{
    livePreviewHandler_ = std::move(handler);
    viewport_->setLivePreviewHandler([this](const std::vector<muv::Vec2>& current) {
        if (livePreviewHandler_) {
            livePreviewHandler_(current);
        }
    });
}

void UVEditorPanel::setSelectionHandler(SelectionHandler handler)
{
    selectionHandler_ = std::move(handler);
    viewport_->setSelectionHandler([this](muv::SelMode mode, const muv::Selection& selection) {
        if (selectionHandler_) {
            selectionHandler_(mode, selection);
        }
    });
}

void UVEditorPanel::setSelectionUndoHandler(SelectionUndoHandler handler)
{
    selectionUndoHandler_ = std::move(handler);
    viewport_->setSelectionUndoHandler([this](const muv::Selection& before, const muv::Selection& after) {
        if (selectionUndoHandler_) {
            selectionUndoHandler_(before, after);
        }
    });
}

void UVEditorPanel::setTopologyEditHandler(TopologyEditHandler handler)
{
    topologyEditHandler_ = std::move(handler);
    viewport_->setTopologyEditHandler([this](const muv::UvTopologyEdit& edit) {
        if (topologyEditHandler_) {
            topologyEditHandler_(edit);
        }
    });
}

int UVEditorPanel::flattenMethodIndex() const
{
    return flattenCombo_ ? flattenCombo_->currentIndex() : 0;
}

QString UVEditorPanel::phase5InfoText() const
{
    return phase5Label_ ? phase5Label_->text() : QString();
}

void UVEditorPanel::updatePhase5Info()
{
    if (!phase5Label_ || !viewport_) {
        return;
    }
    if (!current_) {
        phase5Label_->setText(QString::fromUtf8("接缝 -- · 密度 --"));
        return;
    }
    const double density = viewport_->selectedDensity(1024.0f).density;
    phase5Label_->setText(QString::fromUtf8("接缝 %1 · 密度 %2").arg(viewport_->seamCount()).arg(density, 0, 'f', 1));
}

void UVEditorPanel::onSelModeIndexChanged(int index)
{
    if (updatingSelCombo_) {
        return;
    }
    viewport_->setSelModeIndex(index);
}

void UVEditorPanel::onViewportSelectionChanged()
{
    if (toolkit_) {
        const int m = qBound(0, static_cast<int>(viewport_->selMode()), 3);
        toolkit_->setActiveSelMode(m);
    }
    updateOverlayBadge();
    updateSelInfo();
    if (selModeCombo_ && !updatingSelCombo_) {
        const int index = static_cast<int>(viewport_->selMode());
        if (selModeCombo_->currentIndex() != index) {
            updatingSelCombo_ = true;
            selModeCombo_->setCurrentIndex(index);
            updatingSelCombo_ = false;
        }
    }
}

void UVEditorPanel::updateOverlayBadge()
{
    if (!overlayBadge_ || !viewport_) {
        return;
    }
    const int mode = qBound(0, static_cast<int>(viewport_->selMode()), 3);
    static const char* const kMode[] = {"UV 点 [1]", "UV 边 [2]", "UV 面 [3]", "UV 壳 [4]"};
    const UVViewport::TransformMode tm = viewport_->transformMode();
    const char* tool = tm == UVViewport::TransformMode::Unified ? "变换框 [T]"
                       : (tm == UVViewport::TransformMode::Select ? "选择 [Q]"
                          : (tm == UVViewport::TransformMode::Scale ? "缩放 [R]"
                             : (tm == UVViewport::TransformMode::Rotate ? "旋转 [E]" : "移动 [W]")));
    overlayBadge_->setText(QString::fromUtf8("%1 | %2").arg(QString::fromUtf8(kMode[mode]), QString::fromUtf8(tool)));
    const UVViewport::ShadeMode sm = viewport_->shadeMode();
    if (sm == UVViewport::ShadeMode::HeatTd) {
        overlayBadge_->setText(QString::fromUtf8("%1 | %2 | TD 偏差着色 · 目标 %3 px/单位 @ %4 px")
                                   .arg(QString::fromUtf8(kMode[mode]), QString::fromUtf8(tool))
                                   .arg(viewport_->texelDensityHeatTarget(), 0, 'f', 2)
                                   .arg(static_cast<int>(viewport_->texelDensityHeatTextureSize())));
    } else if (sm == UVViewport::ShadeMode::HeatArea) {
        overlayBadge_->setText(QString::fromUtf8("%1 | %2 | 面积拉伸热力图")
                                   .arg(QString::fromUtf8(kMode[mode]), QString::fromUtf8(tool)));
    } else if (sm == UVViewport::ShadeMode::HeatAngle) {
        overlayBadge_->setText(QString::fromUtf8("%1 | %2 | 角度变形热力图")
                                   .arg(QString::fromUtf8(kMode[mode]), QString::fromUtf8(tool)));
    }
    overlayBadge_->adjustSize();
}

void UVEditorPanel::pushTexelDensityHeatParams()
{
    if (!viewport_) {
        return;
    }
    const double target = toolkit_ ? static_cast<double>(toolkit_->densitySpinValue()) : 10.24;
    const float tex = toolkit_ ? static_cast<float>(toolkit_->texSize()) : 2048.0f;
    // 只更新 CPU 侧参数并置脏标记；VBO 上传由 UVViewport::paintGL() 在当前 GL 上下文内完成。
    viewport_->setTexelDensityHeatParams(target, tex);
}

void UVEditorPanel::refreshTexelDensityHeat()
{
    if (!viewport_ || viewport_->shadeMode() != UVViewport::ShadeMode::HeatTd) {
        return;
    }
    pushTexelDensityHeatParams();
    updateOverlayBadge();
}

void UVEditorPanel::updateSelInfo()
{
    if (!selInfoLabel_ || !viewport_) {
        return;
    }
    const int modeIndex = qBound(0, static_cast<int>(viewport_->selMode()), 3);
    selInfoLabel_->setText(QString::fromUtf8("%1 %2%3")
                               .arg(QString::fromUtf8(kSelModeNames[modeIndex]))
                               .arg(viewport_->selectionCount())
                               .arg(viewport_->editable() ? QString() : QString::fromUtf8("(只读)")));
}

void UVEditorPanel::updateMeshInfo()
{
    if (!meshInfoLabel_) {
        return;
    }
    if (!current_) {
        meshInfoLabel_->setText(QString::fromUtf8("当前模型: 无  UV 壳: 0  UV 点: 0  UV: 0, 0"));
        return;
    }
    const std::uint32_t islands = viewport_ && viewport_->topology().built() ? static_cast<std::uint32_t>(viewport_->topology().islandCount()) : 0u;
    meshInfoLabel_->setText(QString::fromUtf8("当前模型: %1  UV 壳: %2  UV 点: %3  UV: %4")
                                .arg(currentLabel_.isEmpty() ? QStringLiteral("-") : currentLabel_)
                                .arg(islands)
                                .arg(current_->uvCount())
                                .arg(current_->cornerCount()));
}

void UVEditorPanel::onCursorUvChanged(float u, float v)
{
    if (std::isnan(u) || std::isnan(v)) {
        cursorLabel_->setText(QStringLiteral("UV: --, --"));
        return;
    }
    const int udim = 1001 + static_cast<int>(std::floor(u)) + 10 * static_cast<int>(std::floor(v));
    cursorLabel_->setText(QString::fromUtf8("UV: %1, %2  [UDIM %3]")
                              .arg(static_cast<double>(u), 0, 'f', 3)
                              .arg(static_cast<double>(v), 0, 'f', 3)
                              .arg(udim));
}

void UVEditorPanel::onViewChanged()
{
    if (!zoomLabel_ || !viewport_) {
        return;
    }
    const double ppu = static_cast<double>(viewport_->camera().pixelsPerUnit());
    zoomLabel_->setText(QString::fromUtf8("Zoom: %1%").arg(ppu * 100.0, 0, 'f', 0));
}

QString UVEditorPanel::edgeAlignTargetSummary() const
{
    if (!hasEdgeAlignTarget_ || edgeAlignTarget_.empty()) {
        return QString::fromUtf8("未设置对齐目标");
    }
    return QString::fromUtf8("%1 · U[%2, %3] V[%4, %5]")
        .arg(edgeAlignTargetLabel_)
        .arg(static_cast<double>(edgeAlignTarget_.bbox.min.u), 0, 'f', 3)
        .arg(static_cast<double>(edgeAlignTarget_.bbox.max.u), 0, 'f', 3)
        .arg(static_cast<double>(edgeAlignTarget_.bbox.min.v), 0, 'f', 3)
        .arg(static_cast<double>(edgeAlignTarget_.bbox.max.v), 0, 'f', 3);
}

void UVEditorPanel::pickEdgeAlignTarget()
{
    auto say = [this](const QString& m) {
        lastToolMessage_ = m;
        setNotice(m);
    };
    if (!current_ || !viewport_ || !viewport_->topology().built() || current_->uvs.empty()) {
        say(QString::fromUtf8("未选中对象：无法拾取对齐目标"));
        return;
    }
    const muv::Mesh& mesh = *current_;
    const muv::UvTopology& topo = viewport_->topology();
    // 有选区时只取选区涉及的 UV 壳；无选区时取整个模型。
    const std::vector<std::uint32_t> selected = muv::selectedUvVertices(mesh, topo, viewport_->selection());
    std::vector<std::uint32_t> shellIds;
    for (const std::uint32_t uv : selected) {
        if (uv >= topo.vertexCount()) {
            continue;
        }
        const std::uint32_t isl = topo.vertexIsland(uv);
        if (isl != muv::kInvalidIndex && isl < topo.islandCount()) {
            shellIds.push_back(isl);
        }
    }
    std::sort(shellIds.begin(), shellIds.end());
    shellIds.erase(std::unique(shellIds.begin(), shellIds.end()), shellIds.end());
    muv::TargetUvProfile profile = muv::extractTargetUvProfile(mesh, topo, shellIds);
    if (profile.empty()) {
        say(QString::fromUtf8("拾取对齐目标失败：当前 UV 没有可用的边界轮廓"));
        return;
    }
    edgeAlignTarget_ = profile;
    hasEdgeAlignTarget_ = true;
    edgeAlignTargetLabel_ = shellIds.empty()
                                ? QString::fromUtf8("整个模型")
                                : QString::fromUtf8("选中的 %1 个 UV 壳").arg(shellIds.size());
    viewport_->setTargetOverlay(edgeAlignTarget_, true);
    syncEdgeAlignDialog();
    say(QString::fromUtf8("已拾取对齐目标：%1").arg(edgeAlignTargetSummary()));
}

void UVEditorPanel::clearEdgeAlignTarget()
{
    edgeAlignTarget_ = muv::TargetUvProfile{};
    hasEdgeAlignTarget_ = false;
    edgeAlignTargetLabel_.clear();
    if (viewport_) {
        viewport_->clearTargetOverlay();
    }
    syncEdgeAlignDialog();
    lastToolMessage_ = QString::fromUtf8("已清除对齐目标与参考线");
    setNotice(lastToolMessage_);
}

bool UVEditorPanel::edgeAlignOverlayVisible() const
{
    return viewport_ && viewport_->targetOverlayVisible() && viewport_->hasTargetOverlay();
}

void UVEditorPanel::setEdgeAlignOverlayVisible(bool on)
{
    if (!viewport_) {
        return;
    }
    if (on && !viewport_->hasTargetOverlay()) {
        lastToolMessage_ = QString::fromUtf8("尚未拾取对齐目标：请先执行「拾取对齐目标」");
        setNotice(lastToolMessage_);
        syncEdgeAlignDialog();
        return;
    }
    viewport_->setTargetOverlayVisible(on);
    syncEdgeAlignDialog();
}

void UVEditorPanel::toggleEdgeAlignOverlay()
{
    if (!viewport_) {
        return;
    }
    if (!viewport_->hasTargetOverlay()) {
        lastToolMessage_ = QString::fromUtf8("尚未拾取对齐目标：请先执行「拾取对齐目标」");
        setNotice(lastToolMessage_);
        syncEdgeAlignDialog();
        return;
    }
    const bool on = !viewport_->targetOverlayVisible();
    viewport_->setTargetOverlayVisible(on);
    syncEdgeAlignDialog();
    lastToolMessage_ = on ? QString::fromUtf8("已显示对齐参考线") : QString::fromUtf8("已隐藏对齐参考线");
    setNotice(lastToolMessage_);
}

void UVEditorPanel::syncEdgeAlignDialog()
{
    if (!edgeAlignDialog_) {
        return;
    }
    edgeAlignDialog_->setTargetState(hasEdgeAlignTarget_ && !edgeAlignTarget_.empty(), edgeAlignTargetSummary());
    edgeAlignDialog_->setOverlayVisible(viewport_ && viewport_->targetOverlayVisible());
}

void UVEditorPanel::showEdgeAlignDialog()
{
    if (!edgeAlignDialog_) {
        edgeAlignDialog_ = new EdgeAlignDialog(this);
        connect(edgeAlignDialog_, &EdgeAlignDialog::pickTargetRequested, this, &UVEditorPanel::pickEdgeAlignTarget);
        connect(edgeAlignDialog_, &EdgeAlignDialog::clearTargetRequested, this, &UVEditorPanel::clearEdgeAlignTarget);
        connect(edgeAlignDialog_, &EdgeAlignDialog::overlayToggled, this, &UVEditorPanel::setEdgeAlignOverlayVisible);
        connect(edgeAlignDialog_, &EdgeAlignDialog::alignRequested, this,
                [this](const muv::EdgeAlignOptions& opt) { runEdgeAlignWithOptions(opt, false); });
        connect(edgeAlignDialog_, &EdgeAlignDialog::alignFourRequested, this,
                [this](const muv::EdgeAlignOptions& opt) { runEdgeAlignWithOptions(opt, true); });
    }
    syncEdgeAlignDialog();
    edgeAlignDialog_->show();
    edgeAlignDialog_->raise();
    edgeAlignDialog_->activateWindow();
}

void UVEditorPanel::executeEdgeAlign(bool allFour)
{
    muv::EdgeAlignOptions opt;
    if (edgeAlignDialog_) {
        opt = edgeAlignDialog_->options();
    }
    runEdgeAlignWithOptions(opt, allFour);
}

muv::ToolResult UVEditorPanel::runEdgeAlignWithOptions(const muv::EdgeAlignOptions& inOptions, bool allFour)
{
    muv::ToolResult res;
    auto say = [this](const QString& m) {
        lastToolMessage_ = m;
        setNotice(m);
    };
    if (!viewport_ || !current_) {
        res.error = "no mesh";
        say(QString::fromUtf8("边线对齐失败：未选中对象"));
        return res;
    }
    if (!hasEdgeAlignTarget_ || edgeAlignTarget_.empty()) {
        res.error = "no target profile";
        say(QString::fromUtf8("边线对齐失败：尚未拾取对齐目标"));
        return res;
    }
    muv::EdgeAlignOptions opt = inOptions;
    if (allFour) {
        opt.mode = muv::EdgeAlignMode::AllFour;
    }
    // 目标快照按值捕获；钉住掩码传给核心，keepPins 产生的新增钉住在提交后写回视口。
    const muv::TargetUvProfile target = edgeAlignTarget_;
    const std::vector<std::uint8_t> pins = viewport_->pinnedMask();
    std::vector<std::uint32_t> newlyPinned;
    handlerReportedError_ = false;
    const muv::ToolResult r = viewport_->runUvTool(
        [&](muv::Mesh& work, const muv::UvTopology& topo, const muv::Selection& sel) {
            return muv::alignUvEdgesToTarget(work, topo, target, sel, opt, &pins, &newlyPinned);
        });
    if (r.ok && opt.keepPins && !newlyPinned.empty()) {
        viewport_->addPinnedUvs(newlyPinned);
    }
    const QString label = allFour ? QString::fromUtf8("一键四边对齐") : QString::fromUtf8("边线对齐");
    if (!r.ok) {
        const QString why = r.error.empty() ? QString::fromUtf8("不可用") : QString::fromStdString(r.error);
        say(QString::fromUtf8("%1 失败：%2").arg(label, why));
    } else if (!handlerReportedError_) {
        say(QString::fromUtf8("%1 完成 · 改动 %2 · 孤岛 %3").arg(label).arg(r.changed).arg(r.islands));
    }
    updateMeshInfo();
    updateSelInfo();
    updatePhase5Info();
    syncEdgeAlignDialog();
    res = r;
    return res;
}

void UVEditorPanel::triggerToolkitAction(const QString& actionId)
{
    handleToolkitAction(actionId);
}

void UVEditorPanel::handleToolkitAction(const QString& actionId)
{
    if (!viewport_) {
        return;
    }
    const std::string id = actionId.toStdString();
    auto setMsg = [this](const QString& m) {
        lastToolMessage_ = m;
        setNotice(m);
    };
    // 后台核心计算进行中：锁住全部会改动网格 / 接缝 / 场景写回的操作，只允许查看、选择与模式切换。
    const bool mutatingDuringAsync =
        id == "unfold" || id == "pack" || id == "optimize" || id == "auto_seams" || id == "cut_by_angle"
        || id == "cut" || id == "split_uvs" || id == "merge_uvs" || id == "sew" || id == "move_sew"
        || id == "multi_stitch" || id == "revert_all_edits"
        || id == "toggle_seam" || id == "clear_seams"
        || id == "pin_uvs" || id == "unpin_uvs" || id == "unpin_all" || id == "invert_pin"
        || id == "gather_shells" || id == "stack_orient_shells" || id == "unstack_shells" || id == "randomize_shells"
        || id == "straighten_border" || id == "stack_similar_shells" || id == "cycle_uvs"
        || id == "match_uvs" || id == "symmetrize_uvs" || id == "map_border"
        || id == "snap_and_stack_shells" || id == "snap_together" || id == "delete_uvs" || id == "orient_to_target"
        || id == "layout_u" || id == "layout_v" || id == "unfold_u" || id == "unfold_v"
        || id == "proj_normal" || actionId.startsWith(QStringLiteral("proj_")) || id == "create_uv_shell"
        || id == "constrain_edge_h" || id == "constrain_edge_v" || id == "clear_edge_constraints"
        || id == "set_density" || id == "edge_align_top_bottom" || id == "edge_align_four"
        || id == "udim_copy" || id == "push_to_max" || id == "pull_from_max"
        || id == "channel_new" || id == "channel_copy" || id == "channel_clear" || id == "open_native_max";
    if (mutatingDuringAsync && viewport_->busyComputing()) {
        setMsg(QString::fromUtf8("后台计算进行中，请稍候…"));
        return;
    }
    // 批次 46：合并模式下通道新建/复制与原生 Edit UVWs 已对全部选中对象生效；
    // 仅「转为 Editable Poly」仍要求先单选对象。
    if (mergedSelection_ && id == "convert_editable") {
        setMsg(QString::fromUtf8("多物体合并模式不支持该操作：请先单选一个对象再执行"));
        return;
    }
    if (actionId.startsWith(QStringLiteral("mode_"))) {
        const int m = id == "mode_vertex" ? 0 : (id == "mode_edge" ? 1 : (id == "mode_face" ? 2 : 3));
        setSelModeIndex(m);
        if (toolkit_) toolkit_->setActiveSelMode(m);
        updateOverlayBadge();
        updateSelInfo();
        return;
    }
    if (id == "undo") {
        undo();
        return;
    }
    if (id == "redo") {
        redo();
        return;
    }
    if (id == "hotbox_toggle") {
        setHotboxEnabled(!hotboxEnabled());
        return;
    }
    if (id == "customize_hotbox") {
        openCustomizeHotboxDialog();
        return;
    }
    if (id == "snap_toggle") {
        setSnapEnabled(!snapEnabled());
        setMsg(snapEnabled() ? QString::fromUtf8("已开启拖拽吸附（步长 %1）").arg(viewport_->snapStep())
                             : QString::fromUtf8("已关闭拖拽吸附"));
        return;
    }
    if (id == "view_grid") { setShowGrid(!viewport_->showGrid()); return; }
    if (id == "view_udim") {
        const bool on = !viewport_->showUdim();
        viewport_->setShowUdim(on);
        if (udimAction_ && udimAction_->isChecked() != on) {
            QSignalBlocker blocker(udimAction_);
            udimAction_->setChecked(on);
        }
        schedulePrefsSave();
        return;
    }
    if (id == "view_multi_tile") {
        const bool on = !viewport_->showMultiTileBg();
        viewport_->setShowMultiTileBg(on);
        if (multiTileBgAction_ && multiTileBgAction_->isChecked() != on) {
            QSignalBlocker blocker(multiTileBgAction_);
            multiTileBgAction_->setChecked(on);
        }
        lastToolMessage_ = on ? QString::fromUtf8("已开启：仅在有 UV 的象限显示背景贴图（不常驻）")
                              : QString::fromUtf8("已关闭：多象限背景贴图（恢复单象限/常规模式）");
        setNotice(lastToolMessage_);
        return;
    }
    if (id == "view_transform_box") {
        const bool on = !viewport_->showTransformBox();
        viewport_->setShowTransformBox(on);
        if (transformBoxMenuAction_ && transformBoxMenuAction_->isChecked() != on) {
            QSignalBlocker blocker(transformBoxMenuAction_);
            transformBoxMenuAction_->setChecked(on);
        }
        schedulePrefsSave();
        return;
    }
    if (id == "view_gizmo") {
        const bool on = !viewport_->showGizmo();
        viewport_->setShowGizmo(on);
        if (gizmoAction_ && gizmoAction_->isChecked() != on) {
            QSignalBlocker blocker(gizmoAction_);
            gizmoAction_->setChecked(on);
        }
        schedulePrefsSave();
        return;
    }
    if (id == "view_faces") { setShowFaces(!viewport_->showFaces()); return; }
    if (id == "view_wire") { viewport_->setShowWireframe(!viewport_->showWireframe()); return; }
    if (id == "view_borders") {
        const bool on = !viewport_->showBorders();
        viewport_->setShowBorders(on);
        if (borderAction_ && borderAction_->isChecked() != on) {
            QSignalBlocker blocker(borderAction_);
            borderAction_->setChecked(on);
        }
        schedulePrefsSave();
        return;
    }
    if (id == "view_isolate") {
        const bool on = !viewport_->isolateSelection();
        viewport_->setIsolateSelection(on);
        if (isolateAction_ && isolateAction_->isChecked() != on) {
            QSignalBlocker blocker(isolateAction_);
            isolateAction_->setChecked(on);
        }
        schedulePrefsSave();
        setMsg(on ? QString::fromUtf8("已开启孤立：仅显示选中的 UV 孤岛（无选区时显示全部）")
                  : QString::fromUtf8("已关闭孤立：显示全部 UV"));
        return;
    }
    if (id == "view_checker") { setShowChecker(!viewport_->showChecker()); return; }
    if (id == "view_bg_image") {
        if (viewport_->hasBackgroundImage()) {
            const bool next = !viewport_->backgroundImageEnabled();
            viewport_->setBackgroundImageEnabled(next);
            setMsg(next ? QString::fromUtf8("已显示背景贴图") : QString::fromUtf8("已隐藏背景贴图"));
        } else {
            chooseBackgroundImage();
        }
        return;
    }
    if (id == "view_distortion") {
        const bool isDist = (viewport_->shadeMode() == UVViewport::ShadeMode::HeatArea
                             || viewport_->shadeMode() == UVViewport::ShadeMode::HeatAngle);
        if (isDist) {
            setShadeModeIndex(0);
        } else {
            setShowFaces(true);
            setShowWireframe(true);
            setShadeModeIndex(2);
        }
        syncShadeButtons();
        updateOverlayBadge();
        setMsg(!isDist ? QString::fromUtf8("拉伸扭曲着色器已开启") : QString::fromUtf8("拉伸扭曲着色器已关闭"));
        return;
    }
    if (id == "view_dim") {
        const bool on = !viewport_->checkerDim();
        setCheckerDim(on);
        setMsg(on ? QString::fromUtf8("已暗化背景贴图 / 棋盘格") : QString::fromUtf8("已取消暗化背景"));
        return;
    }
    if (id == "exit_app") {
        if (QWidget* w = window()) w->close();
        return;
    }
    if (id == "checker_settings") {
        showCheckerSettingsDialog();
        return;
    }
    if (id == "checker_next_style") {
        cycleCheckerStyle();
        return;
    }
    if (id == "checker_restore") {
        if (!sceneCommandHandler_) {
            setMsg(QString::fromUtf8("该功能仅在 3ds Max 插件中可用"));
            return;
        }
        runSceneCommand(QStringLiteral("checker_restore"), 0, 0, QString::fromUtf8("已还原 3D 模型原始材质"));
        return;
    }
    if (id == "bg_image_open") {
        chooseBackgroundImage();
        return;
    }
    if (id == "bg_image_pick_model") {
        if (!sceneCommandHandler_) {
            setMsg(QString::fromUtf8("该功能仅在 3ds Max 插件中可用"));
            return;
        }
        runSceneCommand(QStringLiteral("bg_image_pick_model"), 0, 0, QString::fromUtf8("已从模型材质拾取背景贴图"));
        return;
    }
    if (id == "lock_uv_toggle") {
        if (!uvLocked_ && !current_) {
            setMsg(QString::fromUtf8("当前没有可锁定的模型 UV"));
            return;
        }
        setUvLocked(!uvLocked_, true);
        setMsg(uvLocked_ ? QString::fromUtf8("已锁定当前模型 UV（取消 Max 选择不清空视口）")
                         : QString::fromUtf8("已解除 UV 锁定，恢复跟随 Max 选区同步"));
        return;
    }
    if (id == "bg_image_repeat") {
        chooseBackgroundRepeat();
        return;
    }
    if (id == "bg_image_udim") {
        chooseBackgroundUdimFiles();
        return;
    }
    if (id == "bg_image_clear") {
        clearBackgroundImage();
        return;
    }
    if (id == "export_snapshot") {
        chooseSnapshotPath();
        return;
    }
    if (id == "export_wire_snapshot") {
        showWireSnapshotDialog();
        return;
    }
    if (id == "edge_align_pick_target") {
        pickEdgeAlignTarget();
        return;
    }
    if (id == "edge_align_clear_target") {
        clearEdgeAlignTarget();
        return;
    }
    if (id == "edge_align_dialog") {
        showEdgeAlignDialog();
        return;
    }
    if (id == "edge_align_toggle_overlay") {
        toggleEdgeAlignOverlay();
        return;
    }
    if (id == "help_hotkeys") {
        showHotkeysDialog();
        return;
    }
    if (id == "help_about") {
        showAboutDialog();
        return;
    }
    if (id == "channel_new" || id == "channel_copy" || id == "channel_clear" || id == "push_to_max" || id == "open_native_max") {
        if (!sceneCommandHandler_) {
            setMsg(QString::fromUtf8("该功能仅在 3ds Max 插件中可用"));
            return;
        }
        if (id == "channel_new") {
            showChannelNewDialog();
            return;
        }
        if (id == "channel_copy") {
            showChannelCopyDialog();
            return;
        }
        if (id == "channel_clear") {
            showChannelClearDialog();
            return;
        }
        if (id == "push_to_max") {
            runSceneCommand(QStringLiteral("push_to_max"), 0, 0, QString::fromUtf8("已写回 Max"));
            return;
        }
        runSceneCommand(QStringLiteral("open_native_max"), 0, 0, QString::fromUtf8("已打开 Max 原生 Edit UVWs"));
        return;
    }
    if (id == "revert_all_edits") {
        if (!current_ || !hasInitialBaseline_) {
            setMsg(QString::fromUtf8("无法还原初始 UV：当前没有已记录的初始基线"));
            return;
        }
        if (!editable_) {
            setMsg(QString::fromUtf8("只读对象：无法还原初始 UV"));
            return;
        }
        if (!initialBaseline_.matches(*current_)) {
            setMsg(QString::fromUtf8("无法还原初始 UV：当前模型面/角拓扑与初始基线不一致"));
            return;
        }
        if (muv::UvState::capture(*current_) == initialBaseline_) {
            setMsg(QString::fromUtf8("当前 UV 与初始基线一致，未发生修改"));
            return;
        }
        handlerReportedError_ = false;
        const bool ok = viewport_->restoreUvState(initialBaseline_);
        if (!ok) {
            setMsg(QString::fromUtf8("还原初始 UV 失败"));
            return;
        }
        if (!handlerReportedError_) {
            setMsg(sceneMode_
                       ? QString::fromUtf8("已还原「%1」通道 %2 的初始 UV（单次可撤销提交，可按 Ctrl+Z 撤回本次还原）")
                             .arg(baselineLabel_)
                             .arg(baselineChannel_)
                       : QString::fromUtf8("已还原「%1」的初始 UV（已记入本地历史，可按 Ctrl+Z 撤回）")
                             .arg(baselineLabel_));
        }
        updateMeshInfo();
        updateSelInfo();
        updatePhase5Info();
        updateUndoRedoState();
        return;
    }
    if (!current_ || !editable_) {
        if (!current_) {
            setMsg(QString::fromUtf8("未选中对象：UV 工具不可用"));
            return;
        }
        if (mergedSelection_) {
            setMsg(QString::fromUtf8("多物体合并模式不支持该操作：请先单选一个对象再执行"));
            return;
        }
        QString why;
        if (sceneCommandHandler_) {
            // 先预检是否可转 Editable Poly：带修改器堆栈的对象直接按既有提示拒绝，不弹无意义的确认框。
            if (!sceneCommandHandler_(QStringLiteral("can_convert_editable"), 0, 0, &why)) {
                setMsg(why.isEmpty() ? QString::fromUtf8("只读对象：UV 工具不可用（请先转为 Editable Poly 或移除修改器）") : why);
                return;
            }
            if (confirmConvertEditable_) {
                const QString objName = currentLabel_.isEmpty() ? QString::fromUtf8("当前对象") : currentLabel_;
                QMessageBox box(this);
                box.setWindowTitle(QString::fromUtf8("转换为 Editable Poly"));
                box.setIcon(QMessageBox::Question);
                box.setText(QString::fromUtf8("对象「%1」当前为只读（参数化几何体）。继续执行「%2」需要先转换为 Editable Poly；"
                                              "转换后原参数化参数将丢失（可用 Ctrl+Z 撤销转换）。是否继续？")
                                .arg(objName, actionId));
                auto* dontAsk = new QCheckBox(QString::fromUtf8("不再提示"), &box);
                box.setCheckBox(dontAsk);
                QPushButton* okBtn = box.addButton(QString::fromUtf8("转换并继续"), QMessageBox::AcceptRole);
                box.addButton(QString::fromUtf8("取消"), QMessageBox::RejectRole);
                box.setDefaultButton(okBtn);
                box.exec();
                if (box.clickedButton() != okBtn) {
                    setMsg(QString::fromUtf8("已取消转换为 Editable Poly"));
                    return;
                }
                if (dontAsk->isChecked()) {
                    setConfirmConvertEditable(false);
                }
            }
            if (sceneCommandHandler_(QStringLiteral("convert_editable"), 0, 0, &why)) {
                pendingEditAction_ = actionId;
                lastToolMessage_ = why.isEmpty() ? QString::fromUtf8("正在将对象转为 Editable Poly 并继续执行工具...") : why;
                setNotice(lastToolMessage_);
                return;
            }
        }
        setMsg(why.isEmpty() ? QString::fromUtf8("只读对象：UV 工具不可用（请先转为 Editable Poly 或移除修改器）") : why);
        return;
    }
    auto finish = [this]() {
        updateMeshInfo();
        updateSelInfo();
        updatePhase5Info();
    };
    auto runTool = [this, &setMsg, &finish](const UVViewport::UvToolFn& fn, const QString& label) -> muv::ToolResult {
        if (viewport_->busyComputing()) {
            setMsg(QString::fromUtf8("后台计算进行中，请稍候…"));
            finish();
            return muv::ToolResult{};
        }
        handlerReportedError_ = false;
        const muv::ToolResult r = viewport_->runUvTool(fn);
        if (!r.ok) {
            const QString why = r.error.empty() ? QString::fromUtf8("不可用") : QString::fromStdString(r.error);
            setMsg(QString::fromUtf8("%1 失败：%2").arg(label, why));
        } else if (handlerReportedError_) {
            // 3ds Max 写回失败：保留插件给出的原因，不要用本地“完成”提示覆盖。
            lastToolMessage_ = notice_;
        } else {
            QString text = QString::fromUtf8("%1 完成 · 改动 %2 · 孤岛 %3").arg(label).arg(r.changed).arg(r.islands);
            if (!r.note.empty()) {
                text += QString::fromUtf8(" · ") + QString::fromStdString(r.note);
            }
            setMsg(text);
        }
        finish();
        return r;
    };
    if (id == "refresh") {
        viewport_->frameAll();
        if (sceneMode_ && sceneCommandHandler_) {
            runSceneCommand(QStringLiteral("pull_from_max"), 0, 0, QString::fromUtf8("已从 3ds Max 重新读取当前对象 UV"));
        } else {
            setMsg(QString::fromUtf8("已刷新视图"));
        }
        finish();
        return;
    }
    if (id == "frame") {
        const bool hadSelection = viewport_->hasSelection();
        viewport_->frameSelectionOrAll();
        setMsg(hadSelection ? QString::fromUtf8("已聚焦选中的 UV") : QString::fromUtf8("已聚焦全部 UV"));
        finish();
        return;
    }
    if (id == "edge_align_top_bottom" || id == "edge_align_four") {
        executeEdgeAlign(id == "edge_align_four");
        finish();
        return;
    }
    if (id == "pull_from_max") {
        if (sceneMode_ && sceneCommandHandler_) {
            runSceneCommand(QStringLiteral("pull_from_max"), 0, 0, QString::fromUtf8("已从 3ds Max 重新读取当前对象 UV"));
        } else {
            setMsg(QString::fromUtf8("独立预览模式：当前显示内置演示模型，无 3ds Max 场景可读取"));
        }
        return;
    }
    if (id == "select_all") { viewport_->selectAll(); finish(); return; }
    if (id == "invert") { viewport_->invertSelection(); finish(); return; }
    if (id == "select_clear") { viewport_->clearSelection(); finish(); return; }
    if (id == "grow" || id == "shrink" || id == "similar_faces" || id == "select_boundary"
        || id == "select_flipped" || id == "select_overlap" || id == "select_hard_edges") {
        auto runSel = [this, &setMsg, &finish](const UVViewport::SelectionToolFn& fn, const QString& label) {
            const muv::ToolResult r = viewport_->runSelectionTool(fn);
            if (r.ok) {
                setMsg(QString::fromUtf8("%1 完成 · %2 项").arg(label).arg(r.changed));
            } else {
                setMsg(QString::fromUtf8("%1 失败：%2").arg(label, QString::fromStdString(r.error)));
            }
            finish();
        };
        if (id == "grow") {
            runSel([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::growSelection(m, t, sl); }, QString::fromUtf8("扩大选区"));
        } else if (id == "shrink") {
            runSel([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::shrinkSelection(m, t, sl); }, QString::fromUtf8("缩小选区"));
        } else if (id == "similar_faces") {
            const float tol = toolkit_ ? toolkit_->similarTolerance() : 0.10f;
            runSel([tol](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectSimilarFaces(m, t, sl, tol); }, QString::fromUtf8("选择相似面"));
        } else if (id == "select_boundary") {
            runSel([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectBoundaryEdges(m, t, sl); }, QString::fromUtf8("选择边界边"));
        } else if (id == "select_flipped") {
            runSel([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectFlippedFaces(m, t, sl); }, QString::fromUtf8("选择翻转面"));
        } else if (id == "select_overlap") {
            const muv::ToolResult r = viewport_->runSelectionTool(
                [](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) {
                    return muv::selectOverlappingFaces(m, t, sl);
                });
            if (r.ok) {
                if (r.changed == 0) {
                    setMsg(QString::fromUtf8("未检测到重叠 UV"));
                } else {
                    setMsg(QString::fromUtf8("选择重叠面 完成 · %1 个重叠面").arg(r.changed));
                }
            } else {
                setMsg(QString::fromUtf8("选择重叠面 失败：%1").arg(QString::fromStdString(r.error)));
            }
            finish();
        } else {
            const float angle = toolkit_ ? toolkit_->seamAngle() : 45.0f;
            runSel([angle](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectHardEdges(m, t, sl, angle); }, QString::fromUtf8("选择硬边"));
        }
        return;
    }
    if (id == "select_edge_loop" || id == "select_shortest_path") {
        auto runSel2 = [this, &setMsg, &finish](const UVViewport::SelectionToolFn& fn, const QString& label) {
            const muv::ToolResult r = viewport_->runSelectionTool(fn);
            if (r.ok) {
                setMsg(QString::fromUtf8("%1 完成 · %2 项").arg(label).arg(r.changed));
            } else {
                setMsg(QString::fromUtf8("%1 失败：%2").arg(label, QString::fromStdString(r.error)));
            }
            finish();
        };
        if (id == "select_edge_loop") {
            runSel2([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectEdgeLoop(m, t, sl); },
                    QString::fromUtf8("循环边"));
        } else {
            runSel2([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectShortestPath(m, t, sl); },
                    QString::fromUtf8("最短路径"));
        }
        return;
    }
    if (id == "select_contained_edges" || id == "select_edge_ring" || id == "select_edge_perimeter"
        || id == "grow_loop" || id == "shrink_loop"
        || id == "select_uv_perimeter" || id == "select_uv_edge_loop"
        || id == "select_face_path" || id == "select_contained_faces" || id == "select_connected_faces"
        || id == "select_face_perimeter" || id == "select_vertex_perimeter") {
        auto runSelExt = [this, &setMsg, &finish](const UVViewport::SelectionToolFn& fn, const QString& label) {
            const muv::ToolResult r = viewport_->runSelectionTool(fn);
            if (r.ok) {
                setMsg(QString::fromUtf8("%1 完成 · %2 项").arg(label).arg(r.changed));
            } else {
                setMsg(QString::fromUtf8("%1 失败：%2").arg(label, QString::fromStdString(r.error)));
            }
            finish();
        };
        if (id == "select_contained_edges") {
            runSelExt([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectContainedEdges(m, t, sl); }, QString::fromUtf8("到包含的边"));
        } else if (id == "select_edge_ring") {
            runSelExt([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectEdgeRing(m, t, sl); }, QString::fromUtf8("到环形边"));
        } else if (id == "select_edge_perimeter") {
            runSelExt([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectEdgePerimeter(m, t, sl); }, QString::fromUtf8("到边周长"));
        } else if (id == "grow_loop") {
            runSelExt([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::growSelectionAlongLoop(m, t, sl); }, QString::fromUtf8("沿循环方向扩大"));
        } else if (id == "shrink_loop") {
            runSelExt([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::shrinkSelectionAlongLoop(m, t, sl); }, QString::fromUtf8("沿循环方向收缩"));
        } else if (id == "select_uv_perimeter") {
            runSelExt([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectUvPerimeter(m, t, sl); }, QString::fromUtf8("到 UV 周长"));
        } else if (id == "select_uv_edge_loop") {
            runSelExt([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectUvEdgeLoop(m, t, sl); }, QString::fromUtf8("到 UV 循环边"));
        } else if (id == "select_face_path") {
            runSelExt([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectFacePath(m, t, sl); }, QString::fromUtf8("到面路径"));
        } else if (id == "select_contained_faces") {
            runSelExt([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectContainedFaces(m, t, sl); }, QString::fromUtf8("到包含的面"));
        } else if (id == "select_connected_faces") {
            runSelExt([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectConnectedFaces(m, t, sl); }, QString::fromUtf8("到连接面"));
        } else if (id == "select_face_perimeter") {
            runSelExt([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectFacePerimeter(m, t, sl); }, QString::fromUtf8("到面周长"));
        } else {
            runSelExt([](const muv::Mesh& m, const muv::UvTopology& t, muv::Selection& sl) { return muv::selectVertexPerimeter(m, t, sl); }, QString::fromUtf8("到顶点周长"));
        }
        return;
    }
    if (id == "smart_sew_small") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::mergeSmallShells(m, t, s, 0.35f); },
                QString::fromUtf8("合并碎壳"));
        return;
    }
    if (id == "toggle_seam" || id == "clear_seams") {
        if (id == "clear_seams") {
            const std::size_t before = viewport_->seamCount();
            viewport_->clearSeams();
            setMsg(QString::fromUtf8("清除接缝：移除 %1 条接缝标记").arg(static_cast<qulonglong>(before)));
        } else {
            const std::size_t toggled = viewport_->toggleSeamAtSelectedEdges();
            setMsg(toggled > 0
                       ? QString::fromUtf8("切换接缝：%1 条（当前共 %2 条）")
                             .arg(static_cast<qulonglong>(toggled))
                             .arg(static_cast<qulonglong>(viewport_->seamCount()))
                       : QString::fromUtf8("切换接缝失败：请在边模式选中 UV 边"));
        }
        finish();
        return;
    }
    if (id == "cut_by_sg" || id == "cut_by_mat") {
        const bool byMat = (id == "cut_by_mat");
        const float angle = toolkit_ ? toolkit_->seamAngle() : 45.0f;
        runTool([byMat, angle](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection&) { return muv::cutByGroups(m, t, byMat, angle); },
                byMat ? QString::fromUtf8("按材质 ID 切缝") : QString::fromUtf8("按平滑组切缝"));
        return;
    }
    if (id == "linear_align") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::linearAlign(m, t, s); },
                QString::fromUtf8("拉直线"));
        return;
    }
    if (id == "align_shells_to_shell") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::alignShellsToShell(m, t, s); },
                QString::fromUtf8("壳对齐壳"));
        return;
    }
    if (id == "snap_shells_adjacent") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::snapShellsAdjacent(m, t, s); },
                QString::fromUtf8("壳紧贴排"));
        return;
    }
    if (id == "reset_ui") {
        resetUiToDefaults(true);
        return;
    }
    if (id == "pin_uvs" || id == "unpin_uvs" || id == "unpin_all" || id == "invert_pin") {
        int n = 0;
        if (id == "pin_uvs") n = viewport_->pinSelectedUvs();
        else if (id == "unpin_uvs") n = viewport_->unpinSelectedUvs();
        else if (id == "invert_pin") n = viewport_->invertPinnedUvs();
        else n = viewport_->unpinAllUvs();
        const QString opName = id == "pin_uvs"
            ? QString::fromUtf8("钉住")
            : (id == "unpin_uvs"
                   ? QString::fromUtf8("取消钉住")
                   : (id == "invert_pin" ? QString::fromUtf8("反转固定") : QString::fromUtf8("清除全部钉住")));
        setMsg(QString::fromUtf8("%1 · %2 个 UV 顶点（当前固定 %3 个）")
                   .arg(opName)
                   .arg(n)
                   .arg(viewport_->pinnedCount()));
        finish();
        return;
    }
    if (id == "constrain_edge_h" || id == "constrain_edge_v") {
        const bool isH = (id == "constrain_edge_h");
        const int n = viewport_->setSelectedEdgeConstraint(
            isH ? muv::EdgeConstraintAxis::Horizontal : muv::EdgeConstraintAxis::Vertical);
        if (n > 0) {
            setMsg(QString::fromUtf8("已设置%1约束 · %2 条边（共 %3 条约束边）")
                       .arg(isH ? QString::fromUtf8("水平 (H)") : QString::fromUtf8("垂直 (V)"))
                       .arg(n)
                       .arg(viewport_->edgeConstraintCount()));
        } else {
            setMsg(QString::fromUtf8("请在边模式选中 UV 边（或点模式选中边两端点）后再设置约束"));
        }
        finish();
        return;
    }
    if (id == "clear_edge_constraints") {
        bool clearedAll = false;
        const int n = viewport_->clearEdgeConstraints(&clearedAll);
        if (n > 0) {
            setMsg(clearedAll
                       ? QString::fromUtf8("已清除全部边约束 · %1 条边").arg(n)
                       : QString::fromUtf8("已清除选中边约束 · %1 条边（剩余 %2 条）")
                             .arg(n)
                             .arg(viewport_->edgeConstraintCount()));
        } else {
            setMsg(QString::fromUtf8("当前没有可清除的边约束"));
        }
        finish();
        return;
    }
    if (id == "udim_copy") {
        // 复制所选孤岛（无选区为全部）到右侧相邻 UDIM 象限：新增 UV 顶点与面。
        // 3ds Max 侧由插件按 appendedFaceSources 克隆几何面并写回 UV（可撤销）。
        const muv::ToolResult r = runTool(
            [](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::copyUdim(m, t, s, 1, 0); },
            QString::fromUtf8("复制到下一 UDIM"));
        if (r.ok && !handlerReportedError_ && sceneCommandHandler_) {
            setMsg(QString::fromUtf8("复制到下一 UDIM 完成 · 新增 %1 个面（已在 3ds Max 中克隆对应几何面，可 Ctrl+Z 撤销）")
                       .arg(r.changed));
        }
        return;
    }
    if (id == "cut") {
        handlerReportedError_ = false;
        if (!viewport_->selection().empty()) {
            const muv::SplitResult r = viewport_->splitUvAlongSelectionOrSeams();
            if (r.ok) {
                if (handlerReportedError_) {
                    lastToolMessage_ = notice_;
                } else {
                    setMsg(QString::fromUtf8("切割 %1 边 · 新增 UV %2").arg(r.splitEdges).arg(r.newUvVertices));
                }
            } else if (viewport_->selMode() == muv::SelMode::Face) {
                setMsg(QString::fromUtf8("切割失败：选中面集合无内部边界边可切开（可能已是独立 UV 壳）"));
            } else if (viewport_->selMode() == muv::SelMode::Edge) {
                setMsg(QString::fromUtf8("切割失败：选中的 UV 边已为边界或无法单独分离 UV 顶点"));
            } else {
                setMsg(QString::fromUtf8("切割失败：请先在边或面模式下选择边或面，或先标记内部接缝"));
            }
            finish();
            return;
        }

        // UV 编辑器无选区时，若处于 3ds Max 主视口边/面子对象编辑模式且有选中边/面，直接映射切开。
        QString maxReason;
        if (sceneSubObjectQueryHandler_) {
            muv::SubObjectSelection maxSub;
            if (sceneSubObjectQueryHandler_(maxSub, &maxReason)) {
                bool matchedAny = false;
                const muv::SplitResult r = viewport_->splitUvAlongSubObject(maxSub, &matchedAny);
                if (r.ok) {
                    if (handlerReportedError_) {
                        lastToolMessage_ = notice_;
                    } else {
                        const QString kind =
                            maxSub.level == 3 ? QString::fromUtf8("面边界") : QString::fromUtf8("边");
                        setMsg(QString::fromUtf8("已沿 3ds Max 主视口选中%1切开 %2 边 · 新增 UV %3")
                                   .arg(kind)
                                   .arg(r.splitEdges)
                                   .arg(r.newUvVertices));
                    }
                } else if (maxSub.level == 3) {
                    setMsg(QString::fromUtf8("切割失败：3ds Max 选中面集合无内部 UV 边界边可切开（可能已是独立 UV 壳）"));
                } else if (matchedAny) {
                    setMsg(QString::fromUtf8("切割失败：3ds Max 选中的边已为 UV 边界或无法单独分离 UV 顶点"));
                } else {
                    setMsg(QString::fromUtf8("切割失败：3ds Max 选中的边未能映射到当前 UV 拓扑"));
                }
                finish();
                return;
            }
        }

        // 主视口亦无边/面选区：若存在未切开的 seam 标记，沿 seam 切开；否则提示先选择边或面。
        const muv::SplitResult r = viewport_->splitUvAlongSeams();
        if (r.ok) {
            if (handlerReportedError_) {
                lastToolMessage_ = notice_;
            } else {
                setMsg(QString::fromUtf8("切割 %1 边 · 新增 UV %2").arg(r.splitEdges).arg(r.newUvVertices));
            }
        } else if (!maxReason.isEmpty()) {
            setMsg(QString::fromUtf8("切割失败：%1").arg(maxReason));
        } else {
            setMsg(QString::fromUtf8("切割失败：请先在 UV 编辑器或 3ds Max 主视口（边/面级别）选择边或面"));
        }
        finish();
        return;
    }
    if (id == "create_uv_shell") {
        handlerReportedError_ = false;
        if (viewport_->selection().empty()) {
            setMsg(QString::fromUtf8("创建 UV 壳失败：请先选择 UV 顶点、边或面"));
            finish();
            return;
        }
        const muv::SplitResult r = viewport_->createUvShellFromSelection();
        if (r.ok) {
            if (handlerReportedError_) {
                lastToolMessage_ = notice_;
            } else {
                setMsg(QString::fromUtf8("创建 UV 壳完成 · 切开 %1 边 · 新增 UV %2")
                           .arg(r.splitEdges)
                           .arg(r.newUvVertices));
            }
        } else {
            setMsg(QString::fromUtf8("创建 UV 壳失败：选中元素关联面已是独立 UV 壳，无内部边界边可切开"));
        }
        finish();
        return;
    }
    if (id == "split_uvs") {
        handlerReportedError_ = false;
        const muv::SplitResult r = viewport_->splitUvAlongSelectionOrSeams();
        if (r.ok) {
            if (handlerReportedError_) {
                lastToolMessage_ = notice_;
            } else {
                setMsg(QString::fromUtf8("切割 %1 边 · 新增 UV %2").arg(r.splitEdges).arg(r.newUvVertices));
            }
        } else if (viewport_->selMode() == muv::SelMode::Face && !viewport_->selection().empty()) {
            setMsg(QString::fromUtf8("切割失败：选中面集合无内部边界边可切开（可能已是独立 UV 壳）"));
        } else {
            setMsg(QString::fromUtf8("切割失败：需要内部 seam、选中的内部 UV 边或面选区"));
        }
        finish();
        return;
    }
    if (id == "merge_uvs") {
        const muv::WeldResult r = viewport_->weldSelectedUvs(0.0001f);
        setMsg(r.ok ? QString::fromUtf8("焊接 %1 顶点").arg(r.weldedVertices)
                    : QString::fromUtf8("焊接失败：没有可合并的 UV 顶点"));
        finish();
        return;
    }
    if (id == "sew") {
        const muv::SewResult r = viewport_->sewSelectedUvs(1e-4f);
        if (r.ok) {
            if (r.usedFallbackWeld) {
                setMsg(QString::fromUtf8("缝合完成（容差焊接）· 合并 %1 个 UV 顶点").arg(r.weldedVertices));
            } else if (r.clearedSeams > 0) {
                setMsg(QString::fromUtf8("缝合完成 · 合并 %1 个 UV 顶点（清除 %2 条接缝）")
                           .arg(r.weldedVertices)
                           .arg(r.clearedSeams));
            } else {
                setMsg(QString::fromUtf8("缝合完成 · 合并 %1 个 UV 顶点").arg(r.weldedVertices));
            }
        } else {
            const bool emptySel = viewport_->selection().empty();
            setMsg(emptySel
                       ? QString::fromUtf8("缝合失败：请先选中要缝合的 UV 边或顶点")
                       : QString::fromUtf8("缝合失败：选中的 UV 边/点均已连续或无对应 3D 共享顶点（且 1e-4 容差内无可焊点）"));
        }
        finish();
        return;
    }
    if (id == "move_sew") {
        const muv::StitchResult r = viewport_->stitchSelectedEdges();
        if (r.ok) {
            const bool scaled = std::fabs(r.scaleFactor - 1.0f) > 1e-3f;
            if (r.stitchedEdges > 1) {
                setMsg(QString::fromUtf8("移动并缝合完成 · 缝合 %1 条边 · 移动 %2 UV")
                           .arg(static_cast<qulonglong>(r.stitchedEdges))
                           .arg(static_cast<qulonglong>(r.movedUvs)));
            } else if (scaled) {
                setMsg(QString::fromUtf8("移动并缝合完成 · 移动 %1 UV · 密度缩放 %2x")
                           .arg(static_cast<qulonglong>(r.movedUvs))
                           .arg(static_cast<double>(r.scaleFactor), 0, 'f', 2));
            } else {
                setMsg(QString::fromUtf8("移动并缝合完成 · 移动 %1 UV").arg(static_cast<qulonglong>(r.movedUvs)));
            }
        } else {
            const QString why = r.error.empty()
                                    ? QString::fromUtf8("请先在边模式选中 1 条或多条 UV 边界边")
                                    : QString::fromUtf8(r.error.c_str());
            setMsg(QString::fromUtf8("移动并缝合失败：%1").arg(why));
        }
        finish();
        return;
    }
    if (id == "multi_stitch") {
        if (viewport_->selMode() != muv::SelMode::Edge) {
            setMsg(QString::fromUtf8("批量缝合仅在边模式可用：请先切换到「边」层级 [2]"));
            return;
        }
        const muv::MultiStitchResult r = viewport_->multiStitchSelectedEdges();
        if (r.ok) {
            if (r.scaledIslands > 0) {
                setMsg(QString::fromUtf8("批量缝合完成 · 缝合 %1 条边 · 合并 %2 个孤岛（含 %3 个不等长缩放匹配）· 移动 %4 UV · 跳过 %5")
                           .arg(static_cast<qulonglong>(r.stitchedEdges))
                           .arg(static_cast<qulonglong>(r.mergedIslands))
                           .arg(static_cast<qulonglong>(r.scaledIslands))
                           .arg(static_cast<qulonglong>(r.movedUvs))
                           .arg(static_cast<qulonglong>(r.skippedEdges)));
            } else {
                setMsg(QString::fromUtf8("批量缝合完成 · 缝合 %1 条边 · 合并 %2 个孤岛 · 移动 %3 UV · 跳过 %4")
                           .arg(static_cast<qulonglong>(r.stitchedEdges))
                           .arg(static_cast<qulonglong>(r.mergedIslands))
                           .arg(static_cast<qulonglong>(r.movedUvs))
                           .arg(static_cast<qulonglong>(r.skippedEdges)));
            }
        } else if (r.candidatePairs == 0) {
            setMsg(QString::fromUtf8("批量缝合失败：选中的边里没有可缝合的接缝边"
                                     "（需 3D 上恰有 2 个相邻面且两侧 UV 断开）"));
        } else {
            setMsg(QString::fromUtf8("批量缝合失败：%1 条接缝边未能对齐（缩放超限或互相冲突），UV 未改动")
                      .arg(static_cast<qulonglong>(r.skippedEdges)));
        }
        finish();
        return;
    }
    if (id == "cut_by_angle" || id == "auto_seams") {
        const float angle = toolkit_ ? toolkit_->seamAngle() : 45.0f;
        const bool autoSeams = (id == "auto_seams");
        int seamsAdded = static_cast<int>(viewport_->markSharpSeams(angle));
        if (autoSeams) {
            seamsAdded += static_cast<int>(viewport_->markMaterialSeams());
        }
        const muv::SplitResult sr = viewport_->splitUvAlongSeams();
        muv::SmartSeamOpenStats openStats;
        if (autoSeams) {
            // 阶段 2：拓扑开缝——封闭光滑壳极点隐蔽缝 / 筒状壳最短纵向缝。
            openStats = viewport_->openClosedTubularShellSeams(4);
            seamsAdded += openStats.seamEdgesAdded;
        }
        const int seamsTotal = static_cast<int>(viewport_->seamCount());
        const int splitEdgesTotal = static_cast<int>(sr.splitEdges) + openStats.splitEdges;
        const bool anySplit = sr.ok || openStats.splitEdges > 0;
        const int shellsOpened = openStats.closedShells + openStats.tubularShells;
        int charts = 0;
        QString unfoldErr;
        bool unfoldAsync = false;
        if (autoSeams && toolkit_ && toolkit_->autoUnfold() && anySplit) {
            muv::PackOptions po;
            po.resolution = toolkit_->texSize();
            po.padding = toolkit_->layoutPadding();
            po.margin = toolkit_->layoutMargin();
            po.rotateCharts = toolkit_->layoutRotate();
            po.preserve3DRatio = toolkit_->layoutUniformDensity();
            po.regularLayout = toolkit_->layoutRegular();
            // 展平（含打包）走后台线程；packCharts=true 时 unwrapUv 内部会自动打包。
            unfoldAsync = viewport_->startAsyncUnwrap(muv::UnwrapMethod::ARAP, 30, true, true, po);
            if (!unfoldAsync) {
                const muv::UnwrapResult ur = viewport_->flattenSelected(muv::UnwrapMethod::ARAP, 30, true, true, po);
                if (ur.ok) {
                    charts = static_cast<int>(ur.charts);
                } else {
                    unfoldErr = QString::fromStdString(ur.error);
                }
            }
        }
        if (anySplit) {
            const QString label = autoSeams ? QString::fromUtf8("一键智能切缝完成") : QString::fromUtf8("按角度切完成");
            const QString topoSuffix = shellsOpened > 0
                ? QString::fromUtf8(" · 拓扑开缝 %1 壳（封闭 %2 / 筒状 %3）")
                      .arg(shellsOpened).arg(openStats.closedShells).arg(openStats.tubularShells)
                : QString();
            if (charts > 0) {
                setMsg(QString::fromUtf8("%1：新增接缝 %2 · 切开 %3 边 · 展开 %4 chart%5")
                           .arg(label).arg(seamsAdded).arg(splitEdgesTotal).arg(charts).arg(topoSuffix));
            } else if (!unfoldErr.isEmpty()) {
                setMsg(QString::fromUtf8("%1：新增接缝 %2 · 切开 %3 边 · 展开失败：%4%5")
                           .arg(label).arg(seamsAdded).arg(splitEdgesTotal).arg(unfoldErr).arg(topoSuffix));
            } else {
                setMsg(QString::fromUtf8("%1：新增接缝 %2 · 切开 %3 边%4")
                           .arg(label).arg(seamsAdded).arg(splitEdgesTotal).arg(topoSuffix));
            }
        } else if (autoSeams) {
            if (seamsAdded > 0) {
                setMsg(QString::fromUtf8("一键智能切缝：新增 %1 条接缝，但 UV 无需新增切口（接缝共 %2 条）")
                           .arg(seamsAdded).arg(seamsTotal));
            } else {
                setMsg(QString::fromUtf8("一键智能切缝：当前 UV 已沿硬边切开，无需新增切口（接缝共 %1 条）").arg(seamsTotal));
            }
        } else {
            setMsg(QString::fromUtf8("按角度切：当前 UV 没有需要新切开的硬边（角度阈值 %1°）").arg(angle, 0, 'f', 1));
        }
        finish();
        return;
    }
    if (id == "unfold") {
        // 默认采用 SLIM（低畸变、防翻面，内部异常自动回退 ARAP/LSCM）；局部选区展开不重排全图。
        muv::UnwrapMethod m = muv::UnwrapMethod::SLIM;
        if (flattenCombo_) {
            if (flattenCombo_->currentIndex() == 0) m = muv::UnwrapMethod::LSCM;
            else if (flattenCombo_->currentIndex() == 1) m = muv::UnwrapMethod::ARAP;
            else if (flattenCombo_->currentIndex() == 2) m = muv::UnwrapMethod::SLIM;
        }
        const bool packAfter = viewport_->selection().empty();
        muv::PackOptions po;
        po.resolution = toolkit_ ? toolkit_->texSize() : 2048;
        po.padding = toolkit_ ? toolkit_->layoutPadding() : 4;
        po.margin = toolkit_ ? toolkit_->layoutMargin() : 2;
        po.rotateCharts = toolkit_ ? toolkit_->layoutRotate() : true;
        po.preserve3DRatio = toolkit_ ? toolkit_->layoutUniformDensity() : true;
        po.regularLayout = toolkit_ ? toolkit_->layoutRegular() : true;
        // 后台线程执行核心算法：UI 不冻结，结果经 asyncOpFinished 回来提交并提示。
        if (!viewport_->startAsyncUnwrap(m, 30, true, packAfter, po)) {
            const muv::UnwrapResult r = viewport_->flattenSelected(m, 30, true, packAfter, po);
            setMsg(r.ok ? QString::fromUtf8("展平 %1 chart · 最大拉伸 %2").arg(r.charts).arg(r.maxStretch, 0, 'f', 3)
                        : QString::fromUtf8("展平失败：%1").arg(QString::fromStdString(r.error)));
        }
        finish();
        return;
    }
    if (id == "optimize") {
        const muv::RelaxStrength level =
            muv::relaxStrengthFromInt(toolkit_ ? toolkit_->relaxStrength() : 2);
        const muv::RelaxStrengthParams rp = muv::relaxParamsForStrength(level);
        // 后台线程执行加速松弛，高面数不卡 UI；忙或回退时走同步路径。
        if (!viewport_->startAsyncRelax(muv::UnwrapMethod::ARAP, rp.iterations, rp.strength)) {
            const muv::UnwrapResult r = viewport_->relaxSelected(muv::UnwrapMethod::ARAP, rp.iterations, rp.strength);
            if (!r.ok) {
                setMsg(QString::fromUtf8("优化松弛失败：%1").arg(QString::fromStdString(r.error)));
            } else if (viewport_->lastEditBefore() == viewport_->lastEditAfter()) {
                setMsg(QString::fromUtf8("优化松弛：当前 UV 已符合 3D 比例，无需调整（%1 个孤岛）").arg(r.charts));
            } else {
                setMsg(QString::fromUtf8("优化松弛完成 · 处理 %1 个孤岛").arg(r.charts));
            }
        }
        finish();
        return;
    }
    if (id == "straighten_uvs") {
        const std::vector<std::uint8_t> pins = viewport_->pinnedMask();
        runTool([pins](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::straightenEdges(m, t, s, &pins); },
                QString::fromUtf8("拉直 UV 边"));
        return;
    }
    if (id == "orient_auto" || id == "orient_u" || id == "orient_v" || id == "straighten_shell") {
        const muv::OrientAxis ax = id == "orient_v" ? muv::OrientAxis::V
                                : id == "orient_u" ? muv::OrientAxis::U : muv::OrientAxis::Auto;
        runTool([ax](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::orientIslands(m, t, s, ax); },
                QString::fromUtf8("摆正"));
        return;
    }
    if (id == "orient_to_edge") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::alignIslandsToSelectedEdge(m, t, s, muv::OrientAxis::Auto);
        }, QString::fromUtf8("按边摆正"));
        return;
    }
    if (id == "unitize") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::unitizeFaces(m, t, s); },
                QString::fromUtf8("单面归一化"));
        return;
    }
    if (id == "flip_u" || id == "flip_v") {
        const bool horizontal = (id == "flip_u");
        runTool([horizontal](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::flipUvs(m, t, s, horizontal); },
                horizontal ? QString::fromUtf8("水平翻转") : QString::fromUtf8("垂直翻转"));
        return;
    }
    if (id == "rot90" || id == "rot90_ccw" || id == "rot180" || id == "rot_custom") {
        // UV 坐标系 +U 向右、+V 向上：正角度为逆时针，负角度为顺时针。
        float angle = -90.0f;
        QString label = QString::fromUtf8("顺时针 90°");
        if (id == "rot90_ccw") {
            angle = 90.0f;
            label = QString::fromUtf8("逆时针 90°");
        } else if (id == "rot180") {
            angle = 180.0f;
            label = QString::fromUtf8("180°");
        } else if (id == "rot_custom") {
            angle = toolkit_ ? toolkit_->rotateAngle() : 45.0f;
            label = QString::fromUtf8("%1°").arg(angle);
        }
        const bool ok = viewport_->rotateSelectionBy(angle);
        setMsg(ok ? QString::fromUtf8("旋转 %1 完成").arg(label) : QString::fromUtf8("旋转失败：当前无可旋转的 UV"));
        finish();
        return;
    }
    if (actionId.startsWith(QStringLiteral("align_"))) {
        muv::AlignEdge e = muv::AlignEdge::MinU;
        if (id == "align_max_u") e = muv::AlignEdge::MaxU;
        else if (id == "align_min_v") e = muv::AlignEdge::MinV;
        else if (id == "align_max_v") e = muv::AlignEdge::MaxV;
        else if (id == "align_center_u") e = muv::AlignEdge::CenterU;
        else if (id == "align_center_v") e = muv::AlignEdge::CenterV;
        runTool([e](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::alignIslands(m, t, s, e); },
                QString::fromUtf8("对齐"));
        return;
    }
    if (id == "distribute_u" || id == "distribute_v") {
        const bool horizontal = (id == "distribute_u");
        runTool([horizontal](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::distributeIslands(m, t, s, horizontal); },
                QString::fromUtf8("分布"));
        return;
    }
    if (id == "snap_grid" || id == "snap_pixel") {
        // 吸附像素步长跟随工具箱当前纹理尺寸（128..4096，默认 2048）；
        // 吸附网格直接对齐当前选中的视口网格细分数量（16/32/64/128/256/512/1024 -> 步长 1.0/N）。
        if (id == "snap_pixel") {
            const int tex = toolkit_ ? toolkit_->texSize() : viewport_->snapPixelResolution();
            const int resPx = tex > 0 ? tex : 2048;
            runTool([resPx](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
                return muv::snapUvsToGrid(m, t, s, resPx);
            }, QString::fromUtf8("吸附像素(%1px)").arg(resPx));
        } else {
            const int subdiv = std::min(1024, std::max(16, viewport_->gridSubdivisions()));
            runTool([subdiv](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
                return muv::snapUvsToGrid(m, t, s, subdiv);
            }, QString::fromUtf8("吸附网格(1/%1)").arg(subdiv));
        }
        return;
    }
    if (id == "udim_left" || id == "udim_right" || id == "udim_up" || id == "udim_down") {
        const int du = id == "udim_left" ? -1 : (id == "udim_right" ? 1 : 0);
        const int dv = id == "udim_down" ? -1 : (id == "udim_up" ? 1 : 0);
        runTool([du, dv](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::moveUdim(m, t, s, du, dv); },
                QString::fromUtf8("UDIM 移动"));
        return;
    }
    if (id == "distribute_udim") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection&) { return muv::distributeUdim(m, t, 1001); },
                QString::fromUtf8("分发 UDIM"));
        return;
    }
    if (id == "get_density" || id == "density") {
        const float tex = toolkit_ ? static_cast<float>(toolkit_->texSize()) : 2048.0f;
        const muv::TexelDensityStats st = viewport_->selectedDensity(tex);
        lastDensity_ = st.density;
        if (toolkit_ && st.density > 0.0) {
            toolkit_->setDensitySpin(static_cast<float>(st.density));
        }
        setMsg(st.density > 0.0 ? QString::fromUtf8("获取密度：%1 px/单位").arg(st.density, 0, 'f', 2)
                                : QString::fromUtf8("获取密度失败：选区没有有效 UV / 面积"));
        finish();
        return;
    }
    if (id == "set_density") {
        const double target = toolkit_ ? static_cast<double>(toolkit_->densitySpinValue())
                                       : (lastDensity_ > 0.0 ? lastDensity_ : 10.24);
        const float tex = toolkit_ ? static_cast<float>(toolkit_->texSize()) : 2048.0f;
        const muv::DensityScaleResult r = viewport_->unifySelectedDensity(target, tex);
        setMsg(r.ok ? QString::fromUtf8("应用密度 %1 · 缩放 %2 孤岛").arg(target, 0, 'f', 2).arg(r.scaledIslands)
                    : QString::fromUtf8("应用密度失败：选区或密度无效"));
        finish();
        return;
    }
    if (id == "toggle_td_heatmap") {
        const bool enabling = viewport_->shadeMode() != UVViewport::ShadeMode::HeatTd;
        if (enabling) {
            setShowFaces(true);
            setShowWireframe(true);
            pushTexelDensityHeatParams();
            setShadeModeIndex(4);
        } else {
            setShadeModeIndex(0);
        }
        updateOverlayBadge();
        setMsg(enabling ? QString::fromUtf8("TD 偏差着色已开启 · 目标 %1 px/单位 @ %2 px")
                              .arg(viewport_->texelDensityHeatTarget(), 0, 'f', 2)
                              .arg(static_cast<int>(viewport_->texelDensityHeatTextureSize()))
                        : QString::fromUtf8("TD 偏差着色已关闭"));
        return;
    }
    if (id == "pack") {
        muv::PackOptions po;
        po.resolution = toolkit_ ? toolkit_->texSize() : 2048;
        po.padding = toolkit_ ? toolkit_->layoutPadding() : 4;
        po.margin = toolkit_ ? toolkit_->layoutMargin() : 2;
        po.rotateCharts = toolkit_ ? toolkit_->layoutRotate() : true;
        po.preserve3DRatio = toolkit_ ? toolkit_->layoutUniformDensity() : true;
        po.regularLayout = toolkit_ ? toolkit_->layoutRegular() : true;
        // 后台线程执行核心算法：UI 不冻结，结果经 asyncOpFinished 回来提交并提示。
        if (!viewport_->startAsyncPack(po)) {
            const muv::PackResult r = viewport_->packIslands(po);
            if (!r.ok) {
                setMsg(QString::fromUtf8("打包失败：%1").arg(QString::fromStdString(r.error)));
            } else if (r.movedUvs == 0) {
                setMsg(QString::fromUtf8("打包：UV 已处于最优布局，无需移动（%1 chart · 利用率 %2%）")
                           .arg(r.charts)
                           .arg(static_cast<double>(r.utilization) * 100.0, 0, 'f', 1));
            } else {
                setMsg(QString::fromUtf8("打包完成 · %1 chart · 移动 %2 UV · 利用率 %3%%4")
                           .arg(r.charts)
                           .arg(static_cast<qulonglong>(r.movedUvs))
                           .arg(static_cast<double>(r.utilization) * 100.0, 0, 'f', 1)
                           .arg(po.preserve3DRatio ? QString::fromUtf8(" · 已统一密度") : QString()));
            }
        }
        finish();
        return;
    }
    if (id == "normalize") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::normalizeUvs(m, t, s); },
                QString::fromUtf8("归一化"));
        return;
    }
    if (id == "stack") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::stackIslands(m, t, s); },
                QString::fromUtf8("堆叠"));
        return;
    }
    if (id == "gather_shells") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::gatherShells(m, t, s); },
                QString::fromUtf8("聚集壳"));
        return;
    }
    if (id == "stack_orient_shells") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::stackAndOrientShells(m, t, s); },
                QString::fromUtf8("堆叠并定向壳"));
        return;
    }
    if (id == "unstack_shells") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::unstackShells(m, t, s); },
                QString::fromUtf8("取消堆叠壳"));
        return;
    }
    if (id == "randomize_shells") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) { return muv::randomizeShells(m, t, s); },
                QString::fromUtf8("随机化壳"));
        return;
    }
    if (id == "straighten_border") {
        const std::vector<std::uint8_t> pins = viewport_->pinnedMask();
        runTool([pins](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::straightenBorder(m, t, s, &pins);
        }, QString::fromUtf8("拉直边界"));
        return;
    }
    if (id == "stack_similar_shells") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::stackSimilarShells(m, t, s);
        }, QString::fromUtf8("堆叠相似壳"));
        return;
    }
    if (id == "cycle_uvs") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::cycleUvs(m, t, s);
        }, QString::fromUtf8("循环 UV"));
        return;
    }
    if (id == "match_uvs") {
        const std::vector<std::uint8_t> pins = viewport_->pinnedMask();
        runTool([pins](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::matchUvs(m, t, s, 0.0f, &pins);
        }, QString::fromUtf8("匹配 UV"));
        return;
    }
    if (id == "symmetrize_uvs") {
        const std::vector<std::uint8_t> pins = viewport_->pinnedMask();
        runTool([pins](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::symmetrizeUvs(m, t, s, &pins);
        }, QString::fromUtf8("对称 UV"));
        return;
    }
    if (id == "map_border") {
        const std::vector<std::uint8_t> pins = viewport_->pinnedMask();
        runTool([pins](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::mapBorder(m, t, s, &pins);
        }, QString::fromUtf8("映射边界"));
        return;
    }
    if (id == "snap_and_stack_shells") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::snapAndStackShells(m, t, s);
        }, QString::fromUtf8("捕捉和堆叠壳"));
        return;
    }
    if (id == "snap_together") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::snapShellsTogether(m, t, s);
        }, QString::fromUtf8("捕捉到一起"));
        return;
    }
    if (id == "delete_uvs") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::deleteUvs(m, t, s);
        }, QString::fromUtf8("删除 UV"));
        return;
    }
    if (id == "orient_to_target") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::orientShellsToTarget(m, t, s);
        }, QString::fromUtf8("朝向目标"));
        return;
    }
    if (id == "layout_u" || id == "layout_v") {
        const bool alongU = (id == "layout_u");
        const float resPx = static_cast<float>(toolkit_ ? toolkit_->texSize() : 2048);
        const float padPx = static_cast<float>(toolkit_ ? toolkit_->layoutPadding() : 4);
        const float padUv = resPx > 0.0f ? (padPx / resPx) : 0.004f;
        runTool([alongU, padUv](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::layoutShellsAlongAxis(m, t, s, alongU, padUv);
        }, alongU ? QString::fromUtf8("沿 U 方向排布") : QString::fromUtf8("沿 V 方向排布"));
        return;
    }
    if (id == "unfold_u" || id == "unfold_v") {
        const bool alongU = (id == "unfold_u");
        const std::vector<std::uint8_t> pins = viewport_->pinnedMask();
        const std::vector<muv::EdgeConstraint> uvCons = viewport_->collectEdgeConstraintsUv();
        runTool([alongU, pins, uvCons](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::unfoldAlongAxis(m, t, s, alongU, &pins, uvCons.empty() ? nullptr : &uvCons);
        }, alongU ? QString::fromUtf8("沿 U 方向展开") : QString::fromUtf8("沿 V 方向展开"));
        return;
    }
    if (id == "proj_normal") {
        runTool([](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::projectNormalBased(m, t, s);
        }, QString::fromUtf8("基于法线的映射"));
        return;
    }
    if (id == "measure_pixel_distance") {
        const auto meshPtr = viewport_->mesh();
        if (!meshPtr || meshPtr->empty()) {
            setMsg(QString::fromUtf8("测量像素距离：当前没有可测量的 UV 网格"));
            return;
        }
        int texW = toolkit_ ? toolkit_->texSize() : viewport_->snapPixelResolution();
        if (texW <= 0) {
            texW = 2048;
        }
        int texH = texW;
        if (viewport_->backgroundImageEnabled()) {
            const QSize bgSz = viewport_->backgroundImageSize();
            if (bgSz.width() > 0 && bgSz.height() > 0) {
                texW = bgSz.width();
                texH = bgSz.height();
            }
        }
        const muv::PixelDistanceResult r = muv::measurePixelDistance(
            *meshPtr, viewport_->topology(), viewport_->selection(), texW, texH);
        if (!r.ok) {
            setMsg(QString::fromUtf8("测量像素距离：%1").arg(QString::fromStdString(r.error)));
            return;
        }
        setMsg(QString::fromUtf8("像素距离 (%1×%2): 总计 %3 px · ΔU %4 px · ΔV %5 px · UV %6")
                   .arg(r.textureWidth)
                   .arg(r.textureHeight)
                   .arg(r.totalPx, 0, 'f', 2)
                   .arg(r.deltaUPx, 0, 'f', 2)
                   .arg(r.deltaVPx, 0, 'f', 2)
                   .arg(r.uvDist, 0, 'f', 4));
        return;
    }
    if (actionId.startsWith(QStringLiteral("proj_"))) {
        muv::ProjectionKind kind = muv::ProjectionKind::Planar;
        int axis = 2;
        if (id == "proj_planar_auto") axis = -1; // 自动：按面积加权面法线主轴
        else if (id == "proj_planar_x") axis = 0;
        else if (id == "proj_planar_y") axis = 1;
        else if (id == "proj_cyl_auto") { kind = muv::ProjectionKind::Cylindrical; axis = -1; } // 自动：包围盒最长跨度轴
        else if (id == "proj_cyl_x") { kind = muv::ProjectionKind::Cylindrical; axis = 0; }
        else if (id == "proj_cyl_y") { kind = muv::ProjectionKind::Cylindrical; axis = 1; }
        else if (id == "proj_cyl_z") { kind = muv::ProjectionKind::Cylindrical; axis = 2; }
        else if (id == "proj_sphere") kind = muv::ProjectionKind::Spherical;
        else if (id == "proj_box") kind = muv::ProjectionKind::Box;
        runTool([kind, axis](muv::Mesh& m, const muv::UvTopology& t, const muv::Selection& s) {
            return muv::projectUvs(m, t, kind, axis, &s);
        }, QString::fromUtf8("创建投影"));
        return;
    }
    setMsg(QString::fromUtf8("未知动作：%1").arg(actionId));
}
