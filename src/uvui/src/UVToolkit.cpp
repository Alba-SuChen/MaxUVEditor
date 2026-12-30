#include "UVToolkit.h"

#include <QAbstractSpinBox>
#include <QAction>
#include <QActionGroup>
#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QEvent>
#include <QFrame>
#include <QHBoxLayout>
#include <QLabel>
#include <QMenu>
#include <QPushButton>
#include <QScrollArea>
#include <QScrollBar>
#include <QSizePolicy>
#include <QSpinBox>
#include <QToolButton>
#include <QVBoxLayout>

#include "UiIcons.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <vector>

namespace {

struct Section {
    QWidget* content = nullptr;
    QVBoxLayout* lay = nullptr;
    std::function<void(bool)> setExpanded;
};

/// 阻止滚轮在滚动工具箱时误修改数值框或下拉框
class WheelIgnoreFilter : public QObject {
public:
    explicit WheelIgnoreFilter(QObject* parent = nullptr) : QObject(parent) {}
    bool eventFilter(QObject* obj, QEvent* event) override
    {
        if (event->type() == QEvent::Wheel) {
            event->ignore();
            return true;
        }
        return QObject::eventFilter(obj, event);
    }
};

/// style: 0=常规  1=主流程蓝  2=智能切缝暖色  3=次级强调
QPushButton* addBtn(UVToolkit* host, QWidget* parent, const QString& text, const char* action,
                    const char* icon = nullptr, int style = 0, const QString& tip = QString(), int iconPx = 14)
{
    auto* b = new QPushButton(text, parent);
    b->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    b->setMinimumWidth(0);
    b->setMinimumHeight(style == 1 || style == 2 ? 28 : 25);
    if (!tip.isEmpty()) {
        b->setToolTip(tip);
    }
    if (icon && *icon) {
        b->setIcon(uvIcon(QString::fromLatin1(icon), iconPx));
        b->setIconSize(QSize(iconPx, iconPx));
    }
    if (style == 1) {
        b->setObjectName(QStringLiteral("uvBtnPrimary"));
    } else if (style == 2) {
        b->setObjectName(QStringLiteral("uvBtnWarm"));
    } else if (style == 3) {
        b->setObjectName(QStringLiteral("uvBtnSubtle"));
    } else {
        b->setObjectName(QStringLiteral("uvBtn"));
    }
    const std::string id(action);
    QObject::connect(b, &QPushButton::clicked, host, [host, id]() { host->trigger(id); });
    host->registerActionButton(id, b);
    return b;
}

QLabel* makeLabel(QWidget* parent, const QString& text, int fixedW = 0)
{
    auto* lbl = new QLabel(text, parent);
    lbl->setObjectName(QStringLiteral("uvFieldLabel"));
    if (fixedW > 0) {
        lbl->setFixedWidth(fixedW);
    }
    return lbl;
}

void addSubHeader(QVBoxLayout* lay, QWidget* parent, const QString& text)
{
    auto* wrap = new QWidget(parent);
    wrap->setObjectName(QStringLiteral("uvSubHeaderWrap"));
    auto* h = new QHBoxLayout(wrap);
    h->setContentsMargins(0, 4, 0, 1);
    h->setSpacing(6);

    auto* lbl = new QLabel(text, wrap);
    lbl->setObjectName(QStringLiteral("uvSubHeader"));
    h->addWidget(lbl);

    auto* line = new QFrame(wrap);
    line->setObjectName(QStringLiteral("uvSubDivider"));
    line->setFrameShape(QFrame::HLine);
    line->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
    h->addWidget(line, 1);

    lay->addWidget(wrap);
}

QHBoxLayout* row(std::initializer_list<QWidget*> ws, int spacing = 4)
{
    auto* h = new QHBoxLayout();
    h->setContentsMargins(0, 0, 0, 0);
    h->setSpacing(spacing);
    for (QWidget* w : ws) {
        h->addWidget(w);
    }
    return h;
}

Section addSection(UVToolkit* host, QVBoxLayout* root, const QString& title, bool expanded, const char* accent)
{
    auto* wrap = new QWidget(host);
    wrap->setObjectName(QStringLiteral("uvSecWrap"));
    auto* vl = new QVBoxLayout(wrap);
    vl->setContentsMargins(0, 0, 0, 5);
    vl->setSpacing(0);

    auto* header = new QPushButton(wrap);
    header->setObjectName(QStringLiteral("uvSecHeader"));
    header->setCheckable(true);
    header->setChecked(expanded);
    header->setMinimumHeight(27);
    header->setCursor(Qt::PointingHandCursor);

    const QString accentColor = QString::fromLatin1(accent && *accent ? accent : "#5285A6");
    auto updateHeaderStyle = [header, accentColor](bool on) {
        const QString bottomRadius = on ? QStringLiteral("0px") : QStringLiteral("4px");
        header->setStyleSheet(QStringLiteral(
            "QPushButton#uvSecHeader { "
            "  background-color: #414141; "
            "  border: 1px solid #282828; "
            "  border-left: 3px solid %1; "
            "  border-top-left-radius: 4px; border-top-right-radius: 4px; "
            "  border-bottom-left-radius: %2; border-bottom-right-radius: %2; "
            "  text-align: left; padding: 4px 8px; "
            "  font-weight: bold; font-size: 12px; color: #ECECEC; "
            "}"
            "QPushButton#uvSecHeader:hover { background-color: #4C4C4C; }")
                                  .arg(accentColor, bottomRadius));
    };

    auto* content = new QWidget(wrap);
    content->setObjectName(QStringLiteral("uvSecBody"));
    auto* cl = new QVBoxLayout(content);
    cl->setContentsMargins(8, 8, 8, 8);
    cl->setSpacing(5);

    auto applyExpanded = [header, content, title, updateHeaderStyle](bool on) {
        header->setChecked(on);
        content->setVisible(on);
        header->setText((on ? QString::fromUtf8("▾ ") : QString::fromUtf8("▸ ")) + title);
        updateHeaderStyle(on);
    };
    applyExpanded(expanded);

    QObject::connect(header, &QPushButton::clicked, host, [applyExpanded](bool on) { applyExpanded(on); });

    vl->addWidget(header);
    vl->addWidget(content);
    root->addWidget(wrap);
    return Section{content, cl, applyExpanded};
}

} // namespace

UVToolkit::UVToolkit(QWidget* parent)
    : QWidget(parent)
{
    setObjectName(QStringLiteral("uvToolkit"));
    setMinimumWidth(348);

    // 严格按 #objectName 限定样式，避免子控件（QLabel / QCheckBox）继承外框边框。
    setStyleSheet(QStringLiteral(
        "QWidget#uvToolkit { background-color: #323232; }"
        "QFrame#uvModeBar { background-color: #3E3E3E; border: 1px solid #262626; border-radius: 3px; }"
        "QToolButton#uvModeBtn { background-color: #555555; border: 1px solid #2E2E2E; border-radius: 3px; "
        "  padding: 2px 4px; font-size: 11px; font-weight: bold; color: #E4E4E4; }"
        "QToolButton#uvModeBtn:hover { background-color: #666666; border-color: #777777; color: #FFFFFF; }"
        "QToolButton#uvModeBtn:checked, QToolButton#uvModeBtn:pressed { background-color: #5285A6; border-color: #79A8C6; color: #FFFFFF; }"
        "QFrame#uvSnapGroup { background-color: #2E2E2E; border: 1px solid #242424; border-radius: 4px; }"
        "QToolButton#uvSnapTargetBtn { background-color: #4A4A4A; border: 1px solid #2C2C2C; border-radius: 3px; "
        "  padding: 2px 6px; font-size: 11px; color: #DCDCDC; }"
        "QToolButton#uvSnapTargetBtn:hover { background-color: #5B5B5B; border-color: #767676; color: #FFFFFF; }"
        "QToolButton#uvSnapTargetBtn:checked { background-color: #5285A6; border-color: #7EB1D1; color: #FFFFFF; font-weight: bold; }"
        "QToolButton#uvSnapTargetBtn:checked:hover { background-color: #5E95B8; border-color: #93C2DF; color: #FFFFFF; }"
        "QToolButton#uvSnapTargetBtn:pressed { background-color: #42708E; border-color: #6B9EC0; color: #FFFFFF; }"
        "QPushButton#uvGhostBtn { background: transparent; border: none; border-radius: 3px; "
        "  padding: 2px 6px; font-size: 11px; color: #9EAAB5; }"
        "QPushButton#uvGhostBtn:hover { background-color: #3F3F3F; color: #EAEAEA; }"
        "QWidget#uvScrollBody { background-color: #323232; }"
        "QWidget#uvSecWrap { background: transparent; }"
        "QWidget#uvSecBody { background-color: #3A3A3A; border: 1px solid #282828; border-top: none; "
        "  border-bottom-left-radius: 4px; border-bottom-right-radius: 4px; }"
        "QWidget#uvSubHeaderWrap { background: transparent; border: none; }"
        "QLabel#uvSubHeader { color: #9CB5C9; font-weight: bold; font-size: 11px; background: transparent; border: none; }"
        "QFrame#uvSubDivider { background-color: #4D4D4D; max-height: 1px; border: none; }"
        "QLabel#uvFieldLabel { color: #C8C8C8; font-size: 11px; background: transparent; border: none; }"
        "QPushButton#uvBtn { background-color: #4C4C4C; border: 1px solid #2E2E2E; border-radius: 4px; "
        "  padding: 3px 3px; color: #E4E4E4; }"
        "QPushButton#uvBtn:hover { background-color: #5A5A5A; border-color: #6B6B6B; color: #FFFFFF; }"
        "QPushButton#uvBtn:pressed { background-color: #46789A; border-color: #679BC0; color: #FFFFFF; }"
        "QPushButton#uvBtnPrimary { background-color: #467BA0; border: 1px solid #5E95BC; border-radius: 4px; "
        "  font-weight: bold; color: #FFFFFF; padding: 4px 8px; }"
        "QPushButton#uvBtnPrimary:hover { background-color: #538BB2; border-color: #74ACCF; }"
        "QPushButton#uvBtnPrimary:pressed { background-color: #3A6A8C; }"
        "QPushButton#uvBtnWarm { background-color: #B05739; border: 1px solid #D47556; border-radius: 4px; "
        "  font-weight: bold; color: #FFFFFF; padding: 4px 8px; }"
        "QPushButton#uvBtnWarm:hover { background-color: #C46545; border-color: #E3886A; }"
        "QPushButton#uvBtnWarm:pressed { background-color: #9A4A2F; }"
        "QPushButton#uvBtnSubtle { background-color: #40505C; border: 1px solid #536D80; border-radius: 4px; "
        "  padding: 3px 3px; color: #E6F0F7; }"
        "QPushButton#uvBtnSubtle:hover { background-color: #4B5F6E; border-color: #68879E; color: #FFFFFF; }"
        "QPushButton#uvBtnSubtle:pressed { background-color: #46789A; }"
        "QCheckBox { color: #D4D4D4; font-size: 11px; spacing: 5px; background: transparent; border: none; }"
        "QSpinBox, QDoubleSpinBox, QComboBox { min-height: 22px; background-color: #272727; "
        "  border: 1px solid #1E1E1E; border-radius: 3px; padding: 1px 5px; color: #EAEAEA; }"
        "QSpinBox:focus, QDoubleSpinBox:focus, QComboBox:focus { border-color: #5285A6; }"));

    auto* outer = new QVBoxLayout(this);
    outer->setContentsMargins(5, 5, 5, 5);
    outer->setSpacing(5);

    // 顶部子层级分段切换条
    auto* bar = new QFrame(this);
    bar->setObjectName(QStringLiteral("uvModeBar"));
    auto* h = new QHBoxLayout(bar);
    h->setContentsMargins(3, 3, 3, 3);
    h->setSpacing(2);
    struct ModeDef {
        const char* icon;
        const char* text;
        const char* tip;
        const char* action;
    };
    const ModeDef modes[4] = {
        {"vert", "1 顶点", "顶点层级 (快捷键 1)", "mode_vertex"},
        {"edge", "2 边", "边层级 (快捷键 2)", "mode_edge"},
        {"face", "3 面", "多边形面层级 (快捷键 3)", "mode_face"},
        {"shell", "4 UV壳", "UV 壳层级 (快捷键 4)", "mode_island"},
    };
    for (int i = 0; i < 4; ++i) {
        auto* b = new QToolButton(bar);
        b->setObjectName(QStringLiteral("uvModeBtn"));
        b->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
        b->setIcon(uvIcon(QString::fromLatin1(modes[i].icon), 14));
        b->setIconSize(QSize(14, 14));
        b->setText(QString::fromUtf8(modes[i].text));
        b->setToolTip(QString::fromUtf8(modes[i].tip));
        b->setCheckable(true);
        b->setChecked(i == 3);
        b->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        b->setMinimumWidth(0);
        b->setFixedHeight(26);
        b->setCursor(Qt::PointingHandCursor);
        const std::string id(modes[i].action);
        QObject::connect(b, &QToolButton::clicked, this, [this, id]() { trigger(id); });
        modeButtons_[i] = b;
        h->addWidget(b);
    }
    outer->addWidget(bar);

    // 轻量工具箱控制行（一键全展 / 全收，减少长列表滚动负担）
    auto* headerRow = new QHBoxLayout();
    headerRow->setContentsMargins(2, 0, 2, 0);
    headerRow->setSpacing(4);
    headerRow->addWidget(makeLabel(this, QString::fromUtf8("UV 工具箱")));
    headerRow->addStretch(1);
    auto* expandAllBtn = new QPushButton(QString::fromUtf8("全展"), this);
    expandAllBtn->setObjectName(QStringLiteral("uvGhostBtn"));
    expandAllBtn->setCursor(Qt::PointingHandCursor);
    auto* collapseAllBtn = new QPushButton(QString::fromUtf8("全收"), this);
    collapseAllBtn->setObjectName(QStringLiteral("uvGhostBtn"));
    collapseAllBtn->setCursor(Qt::PointingHandCursor);
    headerRow->addWidget(expandAllBtn);
    headerRow->addWidget(collapseAllBtn);
    outer->addLayout(headerRow);

    auto* scroll = new QScrollArea(this);
    scrollArea_ = scroll;
    scroll->setWidgetResizable(true);
    scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
    scroll->setFrameShape(QFrame::NoFrame);
    auto* container = new QWidget(scroll);
    container->setObjectName(QStringLiteral("uvScrollBody"));
    auto* mainLay = new QVBoxLayout(container);
    mainLay->setContentsMargins(0, 0, 6, 8);
    mainLay->setSpacing(2);
    scroll->setWidget(container);
    outer->addWidget(scroll, 1);

    auto registerSection = [this](const Section& sec) {
        if (sec.setExpanded) {
            sectionTogglers_.push_back(sec.setExpanded);
        }
    };

    // 1. 切缝与缝合（核心工作流 · 默认展开）
    {
        Section s = addSection(this, mainLay, QString::fromUtf8("切缝与缝合"), true, "#D97757");
        registerSection(s);
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("切开"), "cut", "cut"),
                              addBtn(this, s.content, QString::fromUtf8("缝合"), "sew", "sew"),
                              addBtn(this, s.content, QString::fromUtf8("移动缝合"), "move_sew", "move_sew", 3,
                                     QString::fromUtf8("移动并缝合 (Move & Sew, S / Shift+C)"))}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("拆分点"), "split_uvs", "split_uvs"),
                              addBtn(this, s.content, QString::fromUtf8("焊接点"), "merge_uvs", "merge_uvs"),
                              addBtn(this, s.content, QString::fromUtf8("合并碎壳"), "smart_sew_small", "merge_small")}));
        s.lay->addWidget(addBtn(this, s.content, QString::fromUtf8("批量缝合"), "multi_stitch", "multi_stitch", 3,
                                QString::fromUtf8("批量移动并缝合 (Multi-Stitch)：边模式下一次框选多组接缝边，"
                                                  "按孤岛分组刚体对齐后焊合")));

        addSubHeader(s.lay, s.content, QString::fromUtf8("智能切缝"));

        seamAngleSpin_ = new QDoubleSpinBox(s.content);
        seamAngleSpin_->setRange(5.0, 175.0);
        seamAngleSpin_->setSingleStep(5.0);
        seamAngleSpin_->setDecimals(1);
        seamAngleSpin_->setSuffix(QString::fromUtf8("°"));
        seamAngleSpin_->setValue(45.0);
        seamAngleSpin_->setFixedWidth(74);
        autoUnfoldChk_ = new QCheckBox(QString::fromUtf8("切后自动展开"), s.content);
        s.lay->addLayout(row({makeLabel(s.content, QString::fromUtf8("角度:"), 34), seamAngleSpin_, autoUnfoldChk_}));
        s.lay->addWidget(addBtn(this, s.content, QString::fromUtf8("一键智能切缝"), "auto_seams", "smart_seam", 2,
                                QString::fromUtf8("按折角与拓扑自动切缝 (Auto Seams)")));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("按角度"), "cut_by_angle", "cut_angle"),
                              addBtn(this, s.content, QString::fromUtf8("按平滑组"), "cut_by_sg", "cut_sg"),
                              addBtn(this, s.content, QString::fromUtf8("按材质ID"), "cut_by_mat", "cut_mat")}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("选硬边"), "select_hard_edges", "hard_edge"),
                              addBtn(this, s.content, QString::fromUtf8("循环边"), "select_edge_loop", "edge_loop"),
                              addBtn(this, s.content, QString::fromUtf8("最短路径"), "select_shortest_path", "shortest_path")}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("切换接缝"), "toggle_seam", "toggle_seam"),
                              addBtn(this, s.content, QString::fromUtf8("清除接缝"), "clear_seams", "clear_seams")}));
    }

    // 2. 展开与优化（核心工作流 · 默认展开）
    {
        Section s = addSection(this, mainLay, QString::fromUtf8("展开与优化"), true, "#5294C8");
        registerSection(s);
        optimizeBtn_ = addBtn(this, s.content, QString::fromUtf8("优化松弛"), "optimize", "relax", 0);
        optimizeBtn_->setContextMenuPolicy(Qt::CustomContextMenu);
        updateOptimizeTooltip();
        QObject::connect(optimizeBtn_, &QWidget::customContextMenuRequested, this, [this](const QPoint& pos) {
            QMenu menu(optimizeBtn_);
            menu.setStyleSheet(QStringLiteral(
                "QMenu { background-color: #3A3A3A; color: #E4E4E4; border: 1px solid #262626; padding: 4px 0px; }"
                "QMenu::item { background-color: transparent; color: #E4E4E4; padding: 5px 14px 5px 26px; margin: 1px 4px; border-radius: 3px; }"
                "QMenu::item:selected { background-color: #467BA0; color: #FFFFFF; }"
                "QMenu::indicator { position: absolute; left: 8px; width: 12px; height: 12px; }"));
            auto* group = new QActionGroup(&menu);
            group->setExclusive(true);
            const char* kItems[3] = {
                "轻（保留手调形状）",
                "中（均衡）",
                "强（一次到位，默认）"
            };
            for (int i = 0; i < 3; ++i) {
                QAction* act = menu.addAction(QString::fromUtf8(kItems[i]));
                act->setCheckable(true);
                act->setChecked(i == relaxStrength_);
                group->addAction(act);
                QObject::connect(act, &QAction::triggered, this, [this, i]() {
                    setRelaxStrength(i);
                    emit relaxStrengthChanged(relaxStrength_);
                });
            }
            menu.exec(optimizeBtn_->mapToGlobal(pos));
        });
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("自动展开"), "unfold", "unfold", 1,
                                     QString::fromUtf8("自动展开 UV (Unfold)")),
                              optimizeBtn_}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("拉直 UV 边"), "straighten_uvs", "straighten"),
                              addBtn(this, s.content, QString::fromUtf8("拉直 UV 壳"), "straighten_shell", "straighten_shell"),
                              addBtn(this, s.content, QString::fromUtf8("拉直边界"), "straighten_border", "straighten_border", 0,
                                     QString::fromUtf8("识别选中 UV 壳外边界边环并按主方向拉直，内部点轻微松弛过渡"))}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("映射边界"), "map_border", "map_border", 0,
                                     QString::fromUtf8("将选中 UV 壳外边界环按弧长比例映射到 [0,1] 方形边界并松弛内部点")),
                              addBtn(this, s.content, QString::fromUtf8("对称 UV"), "symmetrize_uvs", "symmetrize_uvs", 0,
                                     QString::fromUtf8("基于中心 U 轴将选中 UV（单侧或双侧）镜像对称化"))}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("一键摆正"), "orient_auto", "orient", 3),
                              addBtn(this, s.content, QString::fromUtf8("摆正水平"), "orient_u", "orient_u"),
                              addBtn(this, s.content, QString::fromUtf8("摆正垂直"), "orient_v", "orient_v")}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("按边摆正"), "orient_to_edge", "orient_to_edge", 3,
                                     QString::fromUtf8("在边模式下按选中边刚体旋转孤岛至最近轴（水平 U / 垂直 V）")),
                              addBtn(this, s.content, QString::fromUtf8("单面归一化"), "unitize", "unitize", 0,
                                     QString::fromUtf8("将选中各面归一化到 [0,1] (Unitize)")),
                              addBtn(this, s.content, QString::fromUtf8("循环 UV"), "cycle_uvs", "cycle_uvs", 0,
                                     QString::fromUtf8("面模式下将选中多边形面的 UV 顶点索引整体轮转一格"))}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("钉住"), "pin_uvs", "pin"),
                              addBtn(this, s.content, QString::fromUtf8("反转固定"), "invert_pin", "invert_pin", 0,
                                     QString::fromUtf8("反转当前选区 UV（无选区时对全部 UV）的固定/钉住状态")),
                              addBtn(this, s.content, QString::fromUtf8("取消钉住"), "unpin_uvs", "unpin"),
                              addBtn(this, s.content, QString::fromUtf8("全部清除"), "unpin_all", "unpin_all")}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("水平约束 H"), "constrain_edge_h", "constrain_h", 0,
                                     QString::fromUtf8("对选中 UV 边施加水平约束（青色高亮），自动展开与优化松弛时保持水平对齐"), 13),
                              addBtn(this, s.content, QString::fromUtf8("垂直约束 V"), "constrain_edge_v", "constrain_v", 0,
                                     QString::fromUtf8("对选中 UV 边施加垂直约束（蓝色高亮），自动展开与优化松弛时保持垂直对齐"), 13),
                              addBtn(this, s.content, QString::fromUtf8("取消约束"), "clear_edge_constraints", "clear_constraints", 0,
                                     QString::fromUtf8("清除选中边的 H/V 约束；未选约束边时清除全部边约束"), 13)}));
    }

    // 3. 对齐与吸附（次级工具 · 默认收起）
    {
        Section s = addSection(this, mainLay, QString::fromUtf8("对齐与吸附"), false, "#D1AC47");
        registerSection(s);
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("左"), "align_min_u", "align_left"),
                              addBtn(this, s.content, QString::fromUtf8("水平中"), "align_center_u", "align_cu"),
                              addBtn(this, s.content, QString::fromUtf8("右"), "align_max_u", "align_right")}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("顶"), "align_max_v", "align_top"),
                              addBtn(this, s.content, QString::fromUtf8("垂直中"), "align_center_v", "align_cv"),
                              addBtn(this, s.content, QString::fromUtf8("底"), "align_min_v", "align_bottom")}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("拉直线"), "linear_align", "linear_align"),
                              addBtn(this, s.content, QString::fromUtf8("水平分布"), "distribute_u", "distribute_u"),
                              addBtn(this, s.content, QString::fromUtf8("垂直分布"), "distribute_v", "distribute_v")}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("壳对齐壳"), "align_shells_to_shell", "match_shell", 3),
                              addBtn(this, s.content, QString::fromUtf8("壳紧贴排"), "snap_shells_adjacent", "snap_shells"),
                              addBtn(this, s.content, QString::fromUtf8("匹配 UV"), "match_uvs", "match_uvs", 0,
                                     QString::fromUtf8("将选中区域内距离接近的 UV 顶点成对对齐到同一平均坐标或参考点"))}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("吸附网格"), "snap_grid", "grid_snap"),
                              addBtn(this, s.content, QString::fromUtf8("吸附像素"), "snap_pixel", "pixel_snap")}));
        snapChk_ = new QCheckBox(QString::fromUtf8("拖拽吸附"), s.content);
        snapChk_->setChecked(false);
        snapChk_->setToolTip(QString::fromUtf8("开启后拖拽操纵器按所选吸附目标自动吸附；按住 Ctrl 临时反转"));
        QObject::connect(snapChk_, &QCheckBox::toggled, this, [this](bool on) {
            if (!updatingSnap_) {
                emit snapEnabledChanged(on);
            }
        });
        s.lay->addWidget(snapChk_);

        auto* snapGroup = new QFrame(s.content);
        snapGroup->setObjectName(QStringLiteral("uvSnapGroup"));
        auto* snapGroupLay = new QVBoxLayout(snapGroup);
        snapGroupLay->setContentsMargins(3, 3, 3, 3);
        snapGroupLay->setSpacing(3);

        auto makeSnapTargetBtn = [&](const char* utf8Text, const char* iconName, const char* utf8Tip, bool checked) {
            auto* tb = new QToolButton(snapGroup);
            tb->setObjectName(QStringLiteral("uvSnapTargetBtn"));
            tb->setCheckable(true);
            tb->setChecked(checked);
            tb->setToolButtonStyle(Qt::ToolButtonTextBesideIcon);
            if (iconName && *iconName) {
                tb->setIcon(uvIcon(QString::fromLatin1(iconName), 14));
                tb->setIconSize(QSize(14, 14));
            }
            tb->setText(QString::fromUtf8(utf8Text));
            tb->setToolTip(QString::fromUtf8(utf8Tip));
            tb->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
            tb->setMinimumWidth(0);
            tb->setFixedHeight(26);
            tb->setCursor(Qt::PointingHandCursor);
            QObject::connect(tb, &QToolButton::toggled, this, [this](bool) {
                if (!updatingSnapTargets_) {
                    emit snapTargetsChanged(snapTargets());
                }
            });
            return tb;
        };
        snapVertexChk_ = makeSnapTargetBtn("吸附点", "snap_vert", "拖拽时吸附到其他非拖拽 UV 顶点", false);
        snapEdgeChk_ = makeSnapTargetBtn("吸附边", "snap_edge", "拖拽时吸附到其他非拖拽 UV 边", false);
        snapFaceChk_ = makeSnapTargetBtn("吸附面", "snap_face", "拖拽时吸附到其他非拖拽 UV 面中心", false);
        snapGridChk_ = makeSnapTargetBtn("吸附网格", "grid_snap", "拖拽时吸附到当前背景网格/步长", true);
        snapPixelChk_ = makeSnapTargetBtn("吸附像素", "pixel_snap", "拖拽时吸附到贴图像素边界（1 / 分辨率）", false);
        snapGroupLay->addLayout(row({snapVertexChk_, snapEdgeChk_, snapFaceChk_}, 3));
        snapGroupLay->addLayout(row({snapGridChk_, snapPixelChk_}, 3));
        s.lay->addWidget(snapGroup);

        addSubHeader(s.lay, s.content, QString::fromUtf8("边线对齐"));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("拾取目标"), "edge_align_pick_target", "pick_target", 3),
                              addBtn(this, s.content, QString::fromUtf8("上下对齐"), "edge_align_top_bottom", "edge_align_tb"),
                              addBtn(this, s.content, QString::fromUtf8("四边对齐"), "edge_align_four", "edge_align_four")}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("对齐设置..."), "edge_align_dialog", "settings"),
                              addBtn(this, s.content, QString::fromUtf8("参考线"), "edge_align_toggle_overlay", "guide_overlay")}));
    }

    // 4. 变换与像素密度（次级工具 · 默认收起）
    {
        Section s = addSection(this, mainLay, QString::fromUtf8("变换与像素密度"), false, "#62B374");
        registerSection(s);
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("逆时针 -90°"), "rot90_ccw", "rot_ccw"),
                              addBtn(this, s.content, QString::fromUtf8("顺时针 +90°"), "rot90", "rot_cw")}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("水平翻转"), "flip_u", "flip_u"),
                              addBtn(this, s.content, QString::fromUtf8("垂直翻转"), "flip_v", "flip_v")}));
        rotateSpin_ = new QDoubleSpinBox(s.content);
        rotateSpin_->setRange(-360.0, 360.0);
        rotateSpin_->setSuffix(QString::fromUtf8("°"));
        rotateSpin_->setValue(45.0);
        rotateSpin_->setFixedWidth(78);
        s.lay->addLayout(row({makeLabel(s.content, QString::fromUtf8("角度:"), 34), rotateSpin_,
                              addBtn(this, s.content, QString::fromUtf8("旋转"), "rot_custom", "rotate")}));
        s.lay->addLayout(row({makeLabel(s.content, QStringLiteral("UDIM:"), 36),
                              addBtn(this, s.content, QStringLiteral("-U"), "udim_left", "udim_left", 0, QString(), 12),
                              addBtn(this, s.content, QStringLiteral("+U"), "udim_right", "udim_right", 0, QString(), 12),
                              addBtn(this, s.content, QStringLiteral("+V"), "udim_up", "udim_up", 0, QString(), 12),
                              addBtn(this, s.content, QStringLiteral("-V"), "udim_down", "udim_down", 0, QString(), 12)}));

        addSubHeader(s.lay, s.content, QString::fromUtf8("像素密度 (px/单位)"));
        densitySpin_ = new QDoubleSpinBox(s.content);
        densitySpin_->setRange(0.01, 10000.0);
        densitySpin_->setDecimals(2);
        densitySpin_->setValue(10.24);
        texSizeCombo_ = new QComboBox(s.content);
        for (int sz : {128, 256, 512, 1024, 2048, 4096}) {
            texSizeCombo_->addItem(QStringLiteral("%1 px").arg(sz));
        }
        texSizeCombo_->setCurrentIndex(4);
        s.lay->addLayout(row({densitySpin_, texSizeCombo_}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("获取密度"), "get_density", "td_get", 0,
                                     QString::fromUtf8("采样当前选区的像素密度 (Get)")),
                              addBtn(this, s.content, QString::fromUtf8("应用密度"), "set_density", "td_set", 0,
                                     QString::fromUtf8("按目标密度缩放当前选区 (Set)"))}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("TD 偏差着色"), "toggle_td_heatmap", "td_heatmap", 3,
                                     QString::fromUtf8("纹素密度偏差热力图：以上方目标密度与分辨率为参考，"
                                                       "蓝 = 偏糊需放大 / 绿 = 达标 / 红 = 偏密需缩小")),
                              addBtn(this, s.content, QString::fromUtf8("测量像素距离"), "measure_pixel_distance", "measure_pixel_distance", 0,
                                     QString::fromUtf8("点模式选中 2 点或边模式选中 1 边，按当前贴图/TD 分辨率测量像素距离"))}));
        QObject::connect(densitySpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
                         [this](double) { emit densityParamsChanged(); });
        QObject::connect(texSizeCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
                         [this](int) { emit densityParamsChanged(); });
    }

    // 5. 排列与打包（核心工作流 · 默认展开）
    {
        Section s = addSection(this, mainLay, QString::fromUtf8("排列与打包"), true, "#8E77D6");
        registerSection(s);
        padSpin_ = new QSpinBox(s.content);
        padSpin_->setRange(0, 128);
        padSpin_->setSuffix(QStringLiteral(" px"));
        padSpin_->setValue(8);
        padSpin_->setMinimumWidth(66);
        padSpin_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        padSpin_->setToolTip(QString::fromUtf8("打包时各 UV 孤岛之间的最小间距（像素，按参考分辨率换算）"));
        QObject::connect(padSpin_, QOverload<int>::of(&QSpinBox::valueChanged),
                         this, &UVToolkit::layoutPaddingChanged);

        marginSpin_ = new QSpinBox(s.content);
        marginSpin_->setRange(0, 128);
        marginSpin_->setSuffix(QStringLiteral(" px"));
        marginSpin_->setValue(2);
        marginSpin_->setMinimumWidth(66);
        marginSpin_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Fixed);
        marginSpin_->setToolTip(QString::fromUtf8("打包时 [0,1] 贴图四条边界（U=0/1、V=0/1）的留白边距（像素）"));
        QObject::connect(marginSpin_, QOverload<int>::of(&QSpinBox::valueChanged),
                         this, &UVToolkit::layoutMarginChanged);

        s.lay->addLayout(row({makeLabel(s.content, QString::fromUtf8("间距:"), 34), padSpin_,
                              makeLabel(s.content, QString::fromUtf8("边距:"), 34), marginSpin_}));

        layoutRotateChk_ = new QCheckBox(QString::fromUtf8("允许旋转 90°"), s.content);
        layoutRotateChk_->setChecked(true);
        s.lay->addWidget(layoutRotateChk_);

        layoutUniformChk_ = new QCheckBox(QString::fromUtf8("统一纹素密度"), s.content);
        layoutUniformChk_->setChecked(true);
        layoutUniformChk_->setToolTip(QString::fromUtf8("打包前把平面 UV 孤岛按 3D 形状矫正为等距，再统一各孤岛纹素密度，使贴图棋盘格等大且不变形"));
        layoutRegularChk_ = new QCheckBox(QString::fromUtf8("规整成组排布"), s.content);
        layoutRegularChk_->setChecked(true);
        layoutRegularChk_->setToolTip(QString::fromUtf8("开启：同尺寸 UV 壳归组排成整齐网格块后紧凑装箱；关闭：单壳自由旋转并嵌入大壳空腔，追求更高贴图覆盖率"));
        QObject::connect(layoutRegularChk_, &QCheckBox::toggled, this, &UVToolkit::layoutRegularChanged);
        s.lay->addLayout(row({layoutUniformChk_, layoutRegularChk_}));

        s.lay->addWidget(addBtn(this, s.content, QString::fromUtf8("自动打包排版"), "pack", "layout", 1,
                                QString::fromUtf8("自动打包排版到 [0,1] 贴图空间 (Pack / Layout)")));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("堆叠壳"), "stack", "stack_shells"),
                              addBtn(this, s.content, QString::fromUtf8("堆叠定向"), "stack_orient_shells", "stack_orient_shells", 0,
                                     QString::fromUtf8("先对选中壳自动摆正朝向，再堆叠对齐中心与边界（单条撤销）")),
                              addBtn(this, s.content, QString::fromUtf8("取消堆叠"), "unstack_shells", "unstack_shells", 0,
                                     QString::fromUtf8("将中心重叠或包围盒高度重合的选中 UV 壳按小间距摊开"))}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("聚集壳"), "gather_shells", "gather_shells", 0,
                                     QString::fromUtf8("将多个分散 UV 壳纯平移靠拢到整体中心附近（保留旋转与比例）")),
                              addBtn(this, s.content, QString::fromUtf8("堆叠相似壳"), "stack_similar_shells", "stack_similar_shells", 0,
                                     QString::fromUtf8("按拓扑相似度与 3D 面积/长宽比分组，将相似 UV 壳刚体对齐叠放")),
                              addBtn(this, s.content, QString::fromUtf8("随机化壳"), "randomize_shells", "randomize_shells", 0,
                                     QString::fromUtf8("对选中 UV 壳施加小幅度可复现平移偏移与微旋转"))}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("归一化 0-1"), "normalize", "normalize"),
                              addBtn(this, s.content, QString::fromUtf8("分发 UDIM"), "distribute_udim", "distribute_udim")}));
    }

    // 6. 选择与软选择（默认收起）
    {
        Section s = addSection(this, mainLay, QString::fromUtf8("选择与软选择"), false, "#6E8EAE");
        registerSection(s);
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("扩大"), "grow", "sel_grow"),
                              addBtn(this, s.content, QString::fromUtf8("缩小"), "shrink", "sel_shrink"),
                              addBtn(this, s.content, QString::fromUtf8("反选"), "invert", "sel_invert")}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("边界边"), "select_boundary", "borders"),
                              addBtn(this, s.content, QString::fromUtf8("翻转面"), "select_flipped", "flipped_face"),
                              addBtn(this, s.content, QString::fromUtf8("重叠面"), "select_overlap", "overlap_face", 0,
                                     QString::fromUtf8("选择重叠面：检测全模型并选中所有存在 2D 重叠的 UV 面"))}));
        similarTolSpin_ = new QSpinBox(s.content);
        similarTolSpin_->setRange(1, 50);
        similarTolSpin_->setSuffix(QStringLiteral("%"));
        similarTolSpin_->setValue(10);
        similarTolSpin_->setFixedWidth(64);
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("选择相似面"), "similar_faces", "similar_faces"),
                              makeLabel(s.content, QString::fromUtf8("容差:"), 34), similarTolSpin_}));
        softSelChk_ = new QCheckBox(QString::fromUtf8("软选择"), s.content);
        softRadiusSpin_ = new QDoubleSpinBox(s.content);
        softRadiusSpin_->setRange(0.01, 2.0);
        softRadiusSpin_->setSingleStep(0.05);
        softRadiusSpin_->setValue(0.15);
        softRadiusSpin_->setFixedWidth(74);
        s.lay->addLayout(row({softSelChk_, makeLabel(s.content, QString::fromUtf8("半径:"), 34), softRadiusSpin_}));
        auto emitSoft = [this]() { emit softSelectionChanged(softSelectionEnabled(), softRadius()); };
        QObject::connect(softSelChk_, &QCheckBox::toggled, this, emitSoft);
        QObject::connect(softRadiusSpin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this, emitSoft);
    }

    // 7. 创建投影（默认收起）
    {
        Section s = addSection(this, mainLay, QString::fromUtf8("创建投影"), false, "#58A3A2");
        registerSection(s);
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("平面 (自动)"), "proj_planar_auto", "planar", 0,
                                     QString::fromUtf8("平面投影（按最佳轴向自动平面投影，Shift+A）")),
                              addBtn(this, s.content, QString::fromUtf8("自动 6 向"), "proj_box", "auto_proj", 0,
                                     QString::fromUtf8("自动 6 向投影"))}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("平面 X"), "proj_planar_x", "planar_x"),
                              addBtn(this, s.content, QString::fromUtf8("平面 Y"), "proj_planar_y", "planar_y"),
                              addBtn(this, s.content, QString::fromUtf8("平面 Z"), "proj_planar_z", "planar_z")}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("柱面投影"), "proj_cyl_auto", "cylindrical"),
                              addBtn(this, s.content, QString::fromUtf8("球面投影"), "proj_sphere", "spherical")}));
    }

    // 8. 通道与 3ds Max 同步（默认收起）
    {
        Section s = addSection(this, mainLay, QString::fromUtf8("通道与 Max 同步"), false, "#888888");
        registerSection(s);
        channelCombo_ = new QComboBox(s.content);
        channelCombo_->addItem(QStringLiteral("Channel 1"), 1);
        QObject::connect(channelCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
                         [this](int index) {
                             if (updatingChannel_ || index < 0) {
                                 return;
                             }
                             emit channelChanged(channelCombo_->itemData(index).toInt());
                         });
        s.lay->addLayout(row({makeLabel(s.content, QString::fromUtf8("当前通道:"), 58), channelCombo_}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("新建通道"), "channel_new", "channel_new"),
                              addBtn(this, s.content, QString::fromUtf8("复制通道"), "channel_copy", "channel_copy"),
                              addBtn(this, s.content, QString::fromUtf8("删除/清空"), "channel_clear", "channel_clear", 0,
                                     QString::fromUtf8("删除或清空指定 UV 通道（执行前弹窗确认）"))}));
        s.lay->addLayout(row({addBtn(this, s.content, QString::fromUtf8("从 Max 读取"), "pull_from_max", "pull_max"),
                              addBtn(this, s.content, QString::fromUtf8("写回 Max"), "push_to_max", "sync")}));
        s.lay->addWidget(addBtn(this, s.content, QString::fromUtf8("还原初始 UV"), "revert_all_edits", "revert_uv"));
        s.lay->addWidget(addBtn(this, s.content, QString::fromUtf8("打开 Max 原生 Edit UVWs"), "open_native_max", "external_window"));
    }
    mainLay->addStretch(1);

    QObject::connect(expandAllBtn, &QPushButton::clicked, this, [this]() { setAllSectionsExpanded(true); });
    QObject::connect(collapseAllBtn, &QPushButton::clicked, this, [this]() { setAllSectionsExpanded(false); });

    // 防止滚轮滚动工具箱时意外修改输入框 / 下拉框
    auto* wheelFilter = new WheelIgnoreFilter(this);
    for (auto* w : findChildren<QAbstractSpinBox*>()) {
        w->setFocusPolicy(Qt::StrongFocus);
        w->installEventFilter(wheelFilter);
    }
    for (auto* w : findChildren<QComboBox*>()) {
        w->setFocusPolicy(Qt::StrongFocus);
        w->installEventFilter(wheelFilter);
    }
}

void UVToolkit::registerActionButton(const std::string& actionId, QPushButton* button)
{
    if (button) {
        actionButtons_.emplace_back(actionId, button);
    }
}

void UVToolkit::setMergedMode(bool merged)
{
    for (auto& item : actionButtons_) {
        if (item.first != "channel_new" && item.first != "channel_copy"
            && item.first != "channel_clear" && item.first != "open_native_max") {
            continue;
        }
        if (!item.second) {
            continue;
        }
        // 批次 46：合并模式下三个动作均保持可用（通道对全部选中对象生效；原生窗口打开首个对象），
        // 仅更新 tooltip 说明合并语义。
        item.second->setEnabled(true);
        if (!merged) {
            item.second->setToolTip(QString());
        } else if (item.first == "open_native_max") {
            item.second->setToolTip(QString::fromUtf8("多物体合并模式：原生 Edit UVWs 为单对象窗口，仅打开首个选中对象"));
        } else {
            item.second->setToolTip(QString::fromUtf8("多物体合并模式：对全部选中对象执行（共用一条撤销记录）"));
        }
    }
}

void UVToolkit::trigger(const std::string& actionId)
{
    if (handler_) {
        handler_(actionId);
    }
}

void UVToolkit::setChannels(const std::vector<int>& channels, int currentChannel)
{
    if (!channelCombo_) {
        return;
    }
    std::vector<int> list = channels;
    if (list.empty()) {
        list.push_back(currentChannel > 0 ? currentChannel : 1);
    } else if (std::find(list.begin(), list.end(), currentChannel) == list.end()) {
        list.push_back(currentChannel);
        std::sort(list.begin(), list.end());
    }
    updatingChannel_ = true;
    channelCombo_->blockSignals(true);
    channelCombo_->clear();
    int currentIndex = -1;
    for (const int ch : list) {
        channelCombo_->addItem(QStringLiteral("Channel %1").arg(ch), ch);
        if (ch == currentChannel) {
            currentIndex = channelCombo_->count() - 1;
        }
    }
    channelCombo_->setCurrentIndex(currentIndex >= 0 ? currentIndex : 0);
    channelCombo_->blockSignals(false);
    updatingChannel_ = false;
}

void UVToolkit::setActiveSelMode(int mode)
{
    for (int i = 0; i < 4; ++i) {
        if (modeButtons_[i]) {
            modeButtons_[i]->blockSignals(true);
            modeButtons_[i]->setChecked(i == mode);
            modeButtons_[i]->blockSignals(false);
        }
    }
}

void UVToolkit::setAllSectionsExpanded(bool expanded)
{
    for (const auto& fn : sectionTogglers_) {
        if (fn) {
            fn(expanded);
        }
    }
}

void UVToolkit::scrollToRatio(double ratio)
{
    if (!scrollArea_ || !scrollArea_->verticalScrollBar()) {
        return;
    }
    auto* sb = scrollArea_->verticalScrollBar();
    const double clamped = std::max(0.0, std::min(1.0, ratio));
    const int val = sb->minimum() + static_cast<int>(std::lround(clamped * static_cast<double>(sb->maximum() - sb->minimum())));
    sb->setValue(val);
}

float UVToolkit::seamAngle() const { return seamAngleSpin_ ? static_cast<float>(seamAngleSpin_->value()) : 45.0f; }
bool UVToolkit::autoUnfold() const { return autoUnfoldChk_ && autoUnfoldChk_->isChecked(); }
float UVToolkit::densityTarget() const { return densitySpin_ ? static_cast<float>(densitySpin_->value()) : 10.24f; }
float UVToolkit::rotateAngle() const { return rotateSpin_ ? static_cast<float>(rotateSpin_->value()) : 45.0f; }
int UVToolkit::layoutPadding() const { return padSpin_ ? padSpin_->value() : 8; }
void UVToolkit::setLayoutPadding(int px)
{
    if (padSpin_ && padSpin_->value() != px) {
        QSignalBlocker blocker(padSpin_);
        padSpin_->setValue(px);
    }
}
int UVToolkit::layoutMargin() const { return marginSpin_ ? marginSpin_->value() : 2; }
void UVToolkit::setLayoutMargin(int px)
{
    if (marginSpin_ && marginSpin_->value() != px) {
        QSignalBlocker blocker(marginSpin_);
        marginSpin_->setValue(px);
    }
}
bool UVToolkit::layoutRotate() const { return !layoutRotateChk_ || layoutRotateChk_->isChecked(); }
bool UVToolkit::layoutUniformDensity() const { return !layoutUniformChk_ || layoutUniformChk_->isChecked(); }
bool UVToolkit::layoutRegular() const { return !layoutRegularChk_ || layoutRegularChk_->isChecked(); }
void UVToolkit::setLayoutRegular(bool on)
{
    if (layoutRegularChk_ && layoutRegularChk_->isChecked() != on) {
        QSignalBlocker blocker(layoutRegularChk_);
        layoutRegularChk_->setChecked(on);
    }
}
int UVToolkit::relaxStrength() const { return relaxStrength_; }
void UVToolkit::setRelaxStrength(int level)
{
    relaxStrength_ = std::min(2, std::max(0, level));
    updateOptimizeTooltip();
}

void UVToolkit::updateOptimizeTooltip()
{
    if (!optimizeBtn_) {
        return;
    }
    const char* kLevelDesc[3] = {
        "轻（保留手调形状）",
        "中（均衡）",
        "强（一次到位，默认）"
    };
    const int idx = std::min(2, std::max(0, relaxStrength_));
    optimizeBtn_->setToolTip(
        QString::fromUtf8("按 3D 比例松弛优化 UV · 当前强度：%1｜右键切换强度")
            .arg(QString::fromUtf8(kLevelDesc[idx])));
}
float UVToolkit::densitySpinValue() const { return densitySpin_ ? static_cast<float>(densitySpin_->value()) : 10.24f; }
void UVToolkit::setDensitySpin(float value) { if (densitySpin_) { densitySpin_->setValue(value); } }
float UVToolkit::similarTolerance() const { return similarTolSpin_ ? static_cast<float>(similarTolSpin_->value()) / 100.0f : 0.10f; }
bool UVToolkit::softSelectionEnabled() const { return softSelChk_ && softSelChk_->isChecked(); }
float UVToolkit::softRadius() const { return softRadiusSpin_ ? static_cast<float>(softRadiusSpin_->value()) : 0.15f; }

void UVToolkit::setSnapEnabled(bool on)
{
    if (!snapChk_ || snapChk_->isChecked() == on) {
        return;
    }
    updatingSnap_ = true;
    snapChk_->setChecked(on);
    updatingSnap_ = false;
}

bool UVToolkit::snapEnabled() const
{
    return snapChk_ && snapChk_->isChecked();
}

void UVToolkit::setSnapTargets(std::uint32_t mask)
{
    updatingSnapTargets_ = true;
    if (snapGridChk_) snapGridChk_->setChecked((mask & (1u << 0)) != 0);
    if (snapPixelChk_) snapPixelChk_->setChecked((mask & (1u << 1)) != 0);
    if (snapVertexChk_) snapVertexChk_->setChecked((mask & (1u << 2)) != 0);
    if (snapEdgeChk_) snapEdgeChk_->setChecked((mask & (1u << 3)) != 0);
    if (snapFaceChk_) snapFaceChk_->setChecked((mask & (1u << 4)) != 0);
    updatingSnapTargets_ = false;
}

std::uint32_t UVToolkit::snapTargets() const
{
    std::uint32_t mask = 0;
    if (snapGridChk_ && snapGridChk_->isChecked()) mask |= (1u << 0);
    if (snapPixelChk_ && snapPixelChk_->isChecked()) mask |= (1u << 1);
    if (snapVertexChk_ && snapVertexChk_->isChecked()) mask |= (1u << 2);
    if (snapEdgeChk_ && snapEdgeChk_->isChecked()) mask |= (1u << 3);
    if (snapFaceChk_ && snapFaceChk_->isChecked()) mask |= (1u << 4);
    return mask;
}

int UVToolkit::texSize() const
{
    if (!texSizeCombo_) {
        return 2048;
    }
    static const int sizes[] = {128, 256, 512, 1024, 2048, 4096};
    const int idx = texSizeCombo_->currentIndex();
    return (idx >= 0 && idx < 6) ? sizes[idx] : 2048;
}
