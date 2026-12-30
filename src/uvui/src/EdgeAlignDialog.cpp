#include "EdgeAlignDialog.h"

#include <QCheckBox>
#include <QComboBox>
#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QPushButton>
#include <QSignalBlocker>
#include <QSpinBox>
#include <QVBoxLayout>

namespace {

const char* const kMethodNames[] = {
    "边界范围对齐 (Bounds)",
    "逐点贴合曲线 (Curve Match)",
};

const char* const kModeNames[] = {
    "上下全对齐（上对上 + 下对下）",
    "四边全对齐（铺满目标四边）",
    "顶对顶",
    "底对底",
    "源顶接目标底（首尾衔接）",
    "源底接目标顶（首尾衔接）",
    "左右全对齐（左对左 + 右对右）",
    "左对左",
    "右对右",
    "源左接目标右（首尾衔接）",
    "源右接目标左（首尾衔接）",
};

const char* const kCurveByNames[] = {
    "按源壳 U/V 归一化比例",
    "按绝对 U / V 坐标采样",
    "按 3D 空间最近边界点",
};

const char* const kRelaxAxisNames[] = {
    "仅 U 松弛（锁定全部 V）",
    "全向 UV 松弛",
};

} // namespace

EdgeAlignDialog::EdgeAlignDialog(QWidget* parent)
    : QDialog(parent)
{
    setWindowTitle(QString::fromUtf8("边线对齐与松弛"));
    setMinimumWidth(380);

    auto* root = new QVBoxLayout(this);
    root->setContentsMargins(10, 10, 10, 10);
    root->setSpacing(8);

    // ---- 目标分组 ----
    auto* targetBox = new QGroupBox(QString::fromUtf8("对齐目标（参考轮廓）"), this);
    auto* targetLay = new QVBoxLayout(targetBox);
    targetLabel_ = new QLabel(QString::fromUtf8("未设置对齐目标"), targetBox);
    targetLabel_->setWordWrap(true);
    targetLay->addWidget(targetLabel_);
    auto* targetBtns = new QHBoxLayout();
    auto* pickBtn = new QPushButton(QString::fromUtf8("拾取当前为目标"), targetBox);
    pickBtn->setToolTip(QString::fromUtf8("有选区时取所选 UV 壳的边界轮廓；无选区时取整个模型的边界轮廓"));
    clearTargetBtn_ = new QPushButton(QString::fromUtf8("清除目标"), targetBox);
    targetBtns->addWidget(pickBtn);
    targetBtns->addWidget(clearTargetBtn_);
    targetLay->addLayout(targetBtns);
    overlayChk_ = new QCheckBox(QString::fromUtf8("在 UV 视口显示对齐参考线"), targetBox);
    overlayChk_->setChecked(true);
    targetLay->addWidget(overlayChk_);
    root->addWidget(targetBox);

    // ---- 对齐方式 ----
    auto* alignBox = new QGroupBox(QString::fromUtf8("对齐方式"), this);
    auto* alignForm = new QFormLayout(alignBox);
    methodCombo_ = new QComboBox(alignBox);
    for (const char* name : kMethodNames) {
        methodCombo_->addItem(QString::fromUtf8(name));
    }
    modeCombo_ = new QComboBox(alignBox);
    for (const char* name : kModeNames) {
        modeCombo_->addItem(QString::fromUtf8(name));
    }
    curveByCombo_ = new QComboBox(alignBox);
    for (const char* name : kCurveByNames) {
        curveByCombo_->addItem(QString::fromUtf8(name));
    }
    alignForm->addRow(QString::fromUtf8("对齐方式:"), methodCombo_);
    alignForm->addRow(QString::fromUtf8("对齐模式:"), modeCombo_);
    alignForm->addRow(QString::fromUtf8("曲线匹配:"), curveByCombo_);
    flattenChk_ = new QCheckBox(QString::fromUtf8("拉平对齐的边线（严格贴到目标 V / U）"), alignBox);
    flattenChk_->setChecked(true);
    keepPinsChk_ = new QCheckBox(QString::fromUtf8("完成后钉住对齐边线"), alignBox);
    keepPinsChk_->setChecked(false);
    alignForm->addRow(flattenChk_);
    alignForm->addRow(keepPinsChk_);
    root->addWidget(alignBox);

    // ---- 松弛 ----
    auto* relaxBox = new QGroupBox(QString::fromUtf8("对齐后松弛（按 3D 真实比例）"), this);
    auto* relaxLay = new QVBoxLayout(relaxBox);
    relaxChk_ = new QCheckBox(QString::fromUtf8("锁定对齐边线并松弛（保持边线位置）"), relaxBox);
    relaxChk_->setChecked(true);
    relaxLay->addWidget(relaxChk_);
    auto* relaxForm = new QFormLayout();
    relaxAxisCombo_ = new QComboBox(relaxBox);
    for (const char* name : kRelaxAxisNames) {
        relaxAxisCombo_->addItem(QString::fromUtf8(name));
    }
    iterationsSpin_ = new QSpinBox(relaxBox);
    iterationsSpin_->setRange(5, 100);
    iterationsSpin_->setValue(25);
    relaxForm->addRow(QString::fromUtf8("松弛方式:"), relaxAxisCombo_);
    relaxForm->addRow(QString::fromUtf8("迭代次数:"), iterationsSpin_);
    relaxLay->addLayout(relaxForm);
    root->addWidget(relaxBox);

    // ---- 执行按钮 ----
    auto* btnRow = new QHBoxLayout();
    execBtn_ = new QPushButton(QString::fromUtf8("执行对齐"), this);
    execBtn_->setDefault(true);
    execFourBtn_ = new QPushButton(QString::fromUtf8("一键四边对齐"), this);
    auto* closeBtn = new QPushButton(QString::fromUtf8("关闭"), this);
    btnRow->addWidget(execBtn_);
    btnRow->addWidget(execFourBtn_);
    btnRow->addStretch(1);
    btnRow->addWidget(closeBtn);
    root->addLayout(btnRow);

    connect(pickBtn, &QPushButton::clicked, this, &EdgeAlignDialog::pickTargetRequested);
    connect(clearTargetBtn_, &QPushButton::clicked, this, &EdgeAlignDialog::clearTargetRequested);
    connect(overlayChk_, &QCheckBox::toggled, this, &EdgeAlignDialog::overlayToggled);
    connect(execBtn_, &QPushButton::clicked, this, [this]() { emit alignRequested(options()); });
    connect(execFourBtn_, &QPushButton::clicked, this, [this]() { emit alignFourRequested(options()); });
    connect(closeBtn, &QPushButton::clicked, this, &QDialog::hide);
    connect(methodCombo_, QOverload<int>::of(&QComboBox::currentIndexChanged), this,
            [this](int) { updateEnabledState(); });
    connect(relaxChk_, &QCheckBox::toggled, this, [this](bool) { updateEnabledState(); });

    updateEnabledState();
}

muv::EdgeAlignOptions EdgeAlignDialog::options() const
{
    muv::EdgeAlignOptions opt;
    opt.method = methodCombo_->currentIndex() == 1 ? muv::EdgeAlignMethod::CurveMatch
                                                   : muv::EdgeAlignMethod::Bounds;
    opt.mode = static_cast<muv::EdgeAlignMode>(qBound(0, modeCombo_->currentIndex(), 10));
    opt.curveMatchBy = static_cast<muv::CurveMatchBy>(qBound(0, curveByCombo_->currentIndex(), 2));
    opt.flattenAlignedEdges = flattenChk_->isChecked();
    opt.keepPins = keepPinsChk_->isChecked();
    opt.relaxSides = relaxChk_->isChecked();
    opt.relaxAxis = relaxAxisCombo_->currentIndex() == 1 ? muv::RelaxAxis::UV : muv::RelaxAxis::UOnly;
    opt.relaxIterations = iterationsSpin_->value();
    return opt;
}

void EdgeAlignDialog::setOptions(const muv::EdgeAlignOptions& opt)
{
    const QSignalBlocker bMethod(methodCombo_);
    const QSignalBlocker bMode(modeCombo_);
    const QSignalBlocker bCurve(curveByCombo_);
    const QSignalBlocker bFlat(flattenChk_);
    const QSignalBlocker bPins(keepPinsChk_);
    const QSignalBlocker bRelax(relaxChk_);
    const QSignalBlocker bAxis(relaxAxisCombo_);
    const QSignalBlocker bIter(iterationsSpin_);
    methodCombo_->setCurrentIndex(opt.method == muv::EdgeAlignMethod::CurveMatch ? 1 : 0);
    modeCombo_->setCurrentIndex(qBound(0, static_cast<int>(opt.mode), 10));
    curveByCombo_->setCurrentIndex(qBound(0, static_cast<int>(opt.curveMatchBy), 2));
    flattenChk_->setChecked(opt.flattenAlignedEdges);
    keepPinsChk_->setChecked(opt.keepPins);
    relaxChk_->setChecked(opt.relaxSides);
    relaxAxisCombo_->setCurrentIndex(opt.relaxAxis == muv::RelaxAxis::UV ? 1 : 0);
    iterationsSpin_->setValue(qBound(5, opt.relaxIterations, 100));
    updateEnabledState();
}

void EdgeAlignDialog::setTargetState(bool hasTarget, const QString& summary)
{
    hasTarget_ = hasTarget;
    targetLabel_->setText(summary.isEmpty() ? QString::fromUtf8("未设置对齐目标") : summary);
    updateEnabledState();
}

void EdgeAlignDialog::setOverlayVisible(bool on)
{
    const QSignalBlocker blocker(overlayChk_);
    overlayChk_->setChecked(on);
}

bool EdgeAlignDialog::overlayVisible() const
{
    return overlayChk_->isChecked();
}

void EdgeAlignDialog::updateEnabledState()
{
    const bool curve = methodCombo_->currentIndex() == 1;
    curveByCombo_->setEnabled(curve);
    flattenChk_->setEnabled(!curve);
    const bool relax = relaxChk_->isChecked();
    relaxAxisCombo_->setEnabled(relax);
    iterationsSpin_->setEnabled(relax);
    clearTargetBtn_->setEnabled(hasTarget_);
    execBtn_->setEnabled(hasTarget_);
    execFourBtn_->setEnabled(hasTarget_);
}
