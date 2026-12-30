#pragma once

#include <QDialog>

#include "muv/EdgeAlign.h"

class QCheckBox;
class QComboBox;
class QLabel;
class QPushButton;
class QSpinBox;

/// 边线对齐与松弛对话框（非模态，对齐参考项目 EdgeAlignRelaxDialog）：
/// 目标拾取 / 清除 / 参考线开关 + 对齐方式 / 11 种模式 / 曲线匹配方式 + 拉平 / 钉住 +
/// 松弛（锁定上下或左右、仅 U / 全向 UV、迭代次数）+ 执行上下对齐 / 一键四边对齐。
/// 对话框不直接访问网格：所有操作以信号交给 UVEditorPanel 执行。
class EdgeAlignDialog : public QDialog {
    Q_OBJECT

public:
    explicit EdgeAlignDialog(QWidget* parent = nullptr);

    /// 当前界面选项（强度保持核心默认 0.65）。
    muv::EdgeAlignOptions options() const;
    void setOptions(const muv::EdgeAlignOptions& opt);
    /// 同步目标状态：summary 显示在目标分组中，无目标时禁用执行 / 清除按钮。
    void setTargetState(bool hasTarget, const QString& summary);
    void setOverlayVisible(bool on);
    bool overlayVisible() const;

signals:
    void pickTargetRequested();
    void clearTargetRequested();
    void overlayToggled(bool on);
    void alignRequested(const muv::EdgeAlignOptions& options);
    void alignFourRequested(const muv::EdgeAlignOptions& options);

private:
    void updateEnabledState();

    QComboBox* methodCombo_ = nullptr;
    QComboBox* modeCombo_ = nullptr;
    QComboBox* curveByCombo_ = nullptr;
    QCheckBox* flattenChk_ = nullptr;
    QCheckBox* keepPinsChk_ = nullptr;
    QCheckBox* relaxChk_ = nullptr;
    QComboBox* relaxAxisCombo_ = nullptr;
    QSpinBox* iterationsSpin_ = nullptr;
    QCheckBox* overlayChk_ = nullptr;
    QLabel* targetLabel_ = nullptr;
    QPushButton* clearTargetBtn_ = nullptr;
    QPushButton* execBtn_ = nullptr;
    QPushButton* execFourBtn_ = nullptr;
    bool hasTarget_ = false;
};
