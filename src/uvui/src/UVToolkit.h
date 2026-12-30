#pragma once

#include <QWidget>

#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <vector>

class QCheckBox;
class QComboBox;
class QDoubleSpinBox;
class QPushButton;
class QScrollArea;
class QSpinBox;
class QToolButton;

/// 右侧 UV Toolkit（还原参考 MaxUVEditor 的 8 分组折叠布局 / 配色 / 图标 / 控件排布）。
class UVToolkit : public QWidget {
    Q_OBJECT

public:
    using ActionHandler = std::function<void(const std::string& actionId)>;

    explicit UVToolkit(QWidget* parent = nullptr);

    void setActionHandler(ActionHandler handler) { handler_ = std::move(handler); }
    void trigger(const std::string& actionId);
    /// 同步顶部固定子层级快捷条（0 顶点 / 1 边 / 2 面 / 3 壳）。
    void setActiveSelMode(int mode);
    /// 一键展开或收起全部工具箱分组。
    void setAllSectionsExpanded(bool expanded);
    /// 按比例（0.0..1.0）滚动工具箱垂直滚动条。
    void scrollToRatio(double ratio);
    /// 更新“当前通道”下拉：可用通道列表与当前通道（不触发 channelChanged）。
    void setChannels(const std::vector<int>& channels, int currentChannel);
    /// 登记动作按钮（addBtn 内部调用），供按动作批量禁用/提示。
    void registerActionButton(const std::string& actionId, QPushButton* button);
    /// 批次 46：多物体合并模式更新通道操作 / 原生 Edit UVWs 按钮提示（按钮保持可用：通道对全部选中对象生效，
    /// 原生窗口打开首个选中对象）。
    void setMergedMode(bool merged);

    float seamAngle() const;
    bool autoUnfold() const;
    float densityTarget() const;
    float rotateAngle() const;
    int layoutPadding() const;
    void setLayoutPadding(int px);
    int layoutMargin() const;
    void setLayoutMargin(int px);
    bool layoutRotate() const;
    bool layoutUniformDensity() const;
    bool layoutRegular() const;
    void setLayoutRegular(bool on);
    /// 优化松弛强度档位（0=轻，1=中，2=强，默认 2=强）。
    int relaxStrength() const;
    void setRelaxStrength(int level);
    /// 供测试与外部校验：返回当前「优化松弛」按钮指针。
    QPushButton* optimizeButton() const { return optimizeBtn_; }
    int texSize() const;
    float densitySpinValue() const;
    void setDensitySpin(float value);
    /// 相似面容差（0-1）；软选择开关与半径（UV 世界单位）。
    float similarTolerance() const;
    bool softSelectionEnabled() const;
    float softRadius() const;
    /// 拖拽吸附开关（与顶部工具栏“吸附”按钮 / 视口状态双向同步，默认关闭）。
    void setSnapEnabled(bool on);
    bool snapEnabled() const;
    /// 拖拽吸附目标位掩码（muv::SnapTarget：网格/像素/点/边/面，可独立勾选）。
    void setSnapTargets(std::uint32_t mask);
    std::uint32_t snapTargets() const;

signals:
    void softSelectionChanged(bool on, float radius);
    /// 用户在下拉框中切换 UV 通道。
    void channelChanged(int channel);
    /// 用户勾选 / 取消“拖拽吸附”复选框。
    void snapEnabledChanged(bool on);
    /// 用户勾选 / 取消吸附目标（网格/像素/点/边/面）。
    void snapTargetsChanged(std::uint32_t mask);
    /// 用户调整“间距”或“边距”数值框。
    void layoutPaddingChanged(int px);
    void layoutMarginChanged(int px);
    /// 用户切换“规整成组排布”复选框。
    void layoutRegularChanged(bool on);
    /// 用户切换优化松弛强度（0=轻，1=中，2=强）。
    void relaxStrengthChanged(int level);
    /// 用户调整“像素密度”数值框或“贴图分辨率”下拉（TD 偏差着色需随之刷新参考密度）。
    void densityParamsChanged();

private:
    void updateOptimizeTooltip();

    ActionHandler handler_;
    QToolButton* modeButtons_[4] = {nullptr, nullptr, nullptr, nullptr};
    QPushButton* optimizeBtn_ = nullptr;
    int relaxStrength_ = 2;
    QDoubleSpinBox* seamAngleSpin_ = nullptr;
    QCheckBox* autoUnfoldChk_ = nullptr;
    QDoubleSpinBox* rotateSpin_ = nullptr;
    QDoubleSpinBox* densitySpin_ = nullptr;
    QComboBox* texSizeCombo_ = nullptr;
    QSpinBox* padSpin_ = nullptr;
    QSpinBox* marginSpin_ = nullptr;
    QCheckBox* layoutRotateChk_ = nullptr;
    QCheckBox* layoutUniformChk_ = nullptr;
    QCheckBox* layoutRegularChk_ = nullptr;
    QSpinBox* similarTolSpin_ = nullptr;
    QDoubleSpinBox* softRadiusSpin_ = nullptr;
    QCheckBox* softSelChk_ = nullptr;
    QComboBox* channelCombo_ = nullptr;
    QCheckBox* snapChk_ = nullptr;
    QToolButton* snapGridChk_ = nullptr;
    QToolButton* snapPixelChk_ = nullptr;
    QToolButton* snapVertexChk_ = nullptr;
    QToolButton* snapEdgeChk_ = nullptr;
    QToolButton* snapFaceChk_ = nullptr;
    QScrollArea* scrollArea_ = nullptr;
    std::vector<std::function<void(bool)>> sectionTogglers_;
    std::vector<std::pair<std::string, QPushButton*>> actionButtons_;
    bool updatingChannel_ = false;
    bool updatingSnap_ = false;
    bool updatingSnapTargets_ = false;
};
